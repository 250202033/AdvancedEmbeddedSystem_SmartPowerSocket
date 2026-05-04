#include "soc/gpio_reg.h"
#include <MycilaPZEM.h>
#include <WiFi.h>
#include <time.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include <strings.h>
#include <stdio.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>

// --- RTC LIBRARIES ---
#include <ThreeWire.h>
#include <RtcDS1302.h>

// --- LOVYANGFX SETUP ---
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// --- NEW NON-BLOCKING MQTT LIBRARY ---
#include "ESP32MQTTClient.h"

// --- DISPLAY PINS ---
const int DISPLAY_SCL = 18;
const int DISPLAY_SDA = 23;
const int DISPLAY_RST = 4;
const int DISPLAY_DC = 2;
const int DISPLAY_CS = 5;

class LGFX : public lgfx::LGFX_Device
{
	lgfx::Panel_ST7789 _panel_instance;
	lgfx::Bus_SPI _bus_instance;

public:
	LGFX(void)
	{
		{
			auto cfg = _bus_instance.config();
			cfg.spi_host = VSPI_HOST;
			cfg.spi_mode = 3;
			cfg.freq_write = 10000000;
			cfg.freq_read = 10000000;
			cfg.spi_3wire = true;
			cfg.use_lock = true;
			cfg.dma_channel = SPI_DMA_CH_AUTO;
			cfg.pin_sclk = DISPLAY_SCL;
			cfg.pin_mosi = DISPLAY_SDA;
			cfg.pin_miso = -1;
			cfg.pin_dc = DISPLAY_DC;
			_bus_instance.config(cfg);
			_panel_instance.setBus(&_bus_instance);
		}
		{
			auto cfg = _panel_instance.config();
			cfg.pin_cs = DISPLAY_CS;
			cfg.pin_rst = DISPLAY_RST;
			cfg.pin_busy = -1;
			cfg.panel_width = 240;
			cfg.panel_height = 320;
			cfg.offset_x = 0;
			cfg.offset_y = 0;
			cfg.offset_rotation = 0;
			cfg.dummy_read_pixel = 8;
			cfg.dummy_read_bits = 1;
			cfg.readable = true;
			cfg.invert = true;
			cfg.rgb_order = false;
			cfg.dlen_16bit = false;
			cfg.bus_shared = false;
			_panel_instance.config(cfg);
		}
		setPanel(&_panel_instance);
	}
};

LGFX display;

// --- HARDWARE BUTTON PINS ---
const int BTN_DISPLAY_PIN = 26;
const int BTN_RELAY_PIN = 25;
const int BTN_RESET_PIN = 27;

// --- PINS DEFINITIONS ---
const int RX2_PIN = 16;
const int TX2_PIN = 17;
const uint8_t RELAY_PIN = 33;
const int ADC_PIN = 34;
const int BEEPER_PIN = 32;

// --- MICROSD PINS ---
const int SD_CS = 21;
const int SD_SCK = 14;
const int SD_MOSI = 13;
const int SD_MISO = 19;
SPIClass hspi(HSPI);

// --- RTC DS1302 SETUP ---
const int RTC_DAT = 22;
const int RTC_CLK = 15;
const int RTC_RST = 12;

ThreeWire myWire(RTC_DAT, RTC_CLK, RTC_RST);
RtcDS1302<ThreeWire> Rtc(myWire);

// --- SENSOR OBJECTS ---
Mycila::PZEM pzem;

// --- GLOBAL VARIABLES FOR PZEM DATA ---
float pzemFrequency = 0.0;
float pzemVoltage = 0.0;
float pzemCurrent = 0.0;
float pzemActivePower = 0.0;
float pzemPowerFactor = 0.0;
float pzemApparentPower = 0.0;
float pzemReactivePower = 0.0;
uint32_t pzemActiveEnergy = 0;
bool pzemValid = false;

// --- TIGHTLY PACKED HISTORY STRUCTS (unchanged) ---
struct __attribute__((packed)) PzemRecord
{
	uint32_t timestamp;
	float voltage;
	float current;
	float activePower;
	float apparentPower;
	float reactivePower;
	float powerFactor;
	float frequency;
	uint32_t activeEnergy;
}; // 36 Bytes

struct __attribute__((packed)) StateRecord
{
	uint32_t timestamp;
	uint8_t relayState;
	uint8_t faultDetected;
	uint8_t timerActive;
}; // 7 Bytes

// --- HISTORY UPLOAD STATES ---
bool isUploadingPzem = false;
bool isUploadingStates = false;
size_t pzemUploadOffset = 0;
size_t statesUploadOffset = 0;
const int CHUNK_SIZE = 3; // Kept small to fit within 512 byte MQTT buffer

// --- NEW OFFLINE UPLOAD DELAY VARIABLES ---
unsigned long lastUploadTime = 0;
const unsigned long UPLOAD_DELAY_MS = 500; // 500 milliseconds between chunks

// --- FAULT DETECTION CONSTANTS & CONFIGURATIONS (unchanged) ---
const int DC_BIAS_CENTER = 2048;
const int FAULT_AMPLITUDE_THRESHOLD = 900;
const unsigned long INRUSH_SAFE_DURATION_MS = 200;

float limitOverCurrent = 15.0;
float limitUnderVoltage = 190.0;
int limitExpectedFreq = 50;

unsigned long faultStartTime = 0;
bool isFaultDetected = false;
bool relayState = false;

enum FaultReason
{
	FAULT_NONE,
	FAULT_HW_OVERCURRENT,
	FAULT_SW_OVERCURRENT,
	FAULT_UNDER_VOLTAGE,
	FAULT_FREQ_ERROR,
	FAULT_BLACK_OUT
};
FaultReason currentFault = FAULT_NONE;

// --- IMPROVED BLACKOUT & SOFT FAULT CONFIRMATION (purely PZEM) ---
unsigned long underVoltageConfirmStart = 0;
unsigned long freqErrorConfirmStart = 0;

const unsigned long SOFT_FAULT_CONFIRM_MS = 1500; // must stay bad for 1.5 s
const unsigned long PZEM_COMM_TIMEOUT_MS = 1200;  // blackout if no update for 1.2 s

// --- DISPLAY & BUTTON STATE VARIABLES (unchanged) ---
static bool forceRedraw = true;
bool displayIsAwake = true;
unsigned long lastInteractionTime = 0;
const unsigned long DISPLAY_TIMEOUT_MS = 60000;
unsigned long lastDisplayUpdateTime = 0;
const unsigned long DISPLAY_UPDATE_INTERVAL = 500;
// --- DISPLAY PAGES & BUTTON LOGIC ---
uint8_t currentPage = 0; // 0 = Live Stats, 1 = Device Info
const uint8_t MAX_PAGES = 2;

unsigned long btnDispPressTime = 0;
bool btnDispLongPressHandled = false;
const unsigned long LONG_PRESS_MS = 1000; // 1 second hold to change page

unsigned long dbTimeDisp = 0;
unsigned long dbTimeRelay = 0;
unsigned long dbTimeReset = 0;
const unsigned long DEBOUNCE_DELAY = 80;

bool lastReadingBtnDisp = HIGH;
bool lastReadingBtnRelay = HIGH;
bool lastReadingBtnReset = HIGH;

bool debouncedStateBtnDisp = HIGH;
bool debouncedStateBtnRelay = HIGH;
bool debouncedStateBtnReset = HIGH;

// --- TIMER VARIABLES (unchanged) ---
bool timerActive = false;
time_t timerOnTime = 0;
time_t timerOffTime = 0;

// Timing Variables
unsigned long lastStateTelemetryTime = 0;
unsigned long lastTelemetryTime = 0;
unsigned long lastHeapReportTime = 0;
unsigned long lastPzemUpdate = 0;

const unsigned long STATE_TELEMETRY_INTERVAL = 5000;
const unsigned long TELEMETRY_INTERVAL = 2000;
const unsigned long HEAP_REPORT_INTERVAL = 60000;

const char *ntpServer1 = "pool.ntp.org";
const char *ntpServer2 = "time.google.com";
const char *ntpServer3 = "time.cloudflare.com";
const char *time_zone = "ICT-7";

// --- CONFIGURATION VARIABLES ---
const char *configFileName = "/config.cfg";
const char *pzemFileName = "/pzem.bin";
const char *statesFileName = "/states.bin";

char *ssid = nullptr;
char *password = nullptr;
char *serverHostName = nullptr;

char *ca_cert = nullptr;
char *client_cert = nullptr;
char *client_key = nullptr;
char hostname[20];
char serverIP[16] = "0.0.0.0";

char topicTelemetry[64];
char topicStateRelay[64];
char topicStateFault[64];
char topicStateTimer[64];
char topicCmd[64];

// NEW TOPICS for history upload
char topicHistoryPzem[64];
char topicHistoryState[64];

// --- MQTT CLIENT OBJECT (replaces PubSubClient) ---
ESP32MQTTClient mqttClient;
bool mqttInitialized = false; // set to true after first successful start

// --- FORWARD DECLARATIONS ---
void fastDigitalWrite(uint8_t pin, uint8_t value);
void forceTimeSync();
void checkLocalTime();
void syncSystemTimeFromRTC();
void resolveHostToBuffer(const char *hostname, char *buffer, size_t len);
void maintainConnections();
void processSerialCommands();
void publishTelemetry();
void publishRelayState();
void publishFaultState();
void publishTimerState();
void setRelayState(bool state, const char *source);
void mqttCallback(const std::string &topicStr, const std::string &message);
void checkSoftwareFaults();
void handleTimerLogic();
void wakeDisplay();
void handleButtons();
void updateDisplayUI();
void systemReset();
void processOfflineUploads();
void saveCombinedStateOffline();
void updateConfigLimitsInFile(float oc, float uv, int freq);
void updateConfigTimerInFile(bool active, time_t onT, time_t offT);

// ================================================================
//   FREE FUNCTION REQUIRED BY ESP32MQTTClient (IDF 5.x)
//   This bridge is called by the ESP‑IDF MQTT client event loop
//   and forwards to our object's event handler.
// ================================================================
void handleMQTT(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
	ESP32MQTTClient *client = static_cast<ESP32MQTTClient *>(handler_args);
	if (client)
	{
		client->onEventCallback((esp_mqtt_event_handle_t)event_data);
	}
}

// ================================================================
//   CALLBACK WHEN MQTT CONNECTION IS ESTABLISHED
//   Subscribe to command topics and publish retained states.
// ================================================================
void onMqttConnect(esp_mqtt_client_handle_t client)
{
	// Subscribe to all command topics for this device
	mqttClient.subscribe(topicCmd, mqttCallback, 0);

	// Publish initial states (with retain flag)
	publishRelayState();
	publishFaultState();
	publishTimerState();

	// Trigger offline history upload if files exist
	if (SD.exists(pzemFileName))
	{
		isUploadingPzem = true;
		pzemUploadOffset = 0;
	}
	if (SD.exists(statesFileName))
	{
		isUploadingStates = true;
		statesUploadOffset = 0;
	}
}

// ================================================================
//   IRAM FAST DIGITAL WRITE (unchanged)
// ================================================================
void IRAM_ATTR fastDigitalWrite(uint8_t pin, uint8_t value)
{
	if (pin < 32)
	{
		if (value)
			REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << pin);
		else
			REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << pin);
	}
	else
	{
		if (value)
			REG_WRITE(GPIO_OUT1_W1TS_REG, 1UL << (pin - 32));
		else
			REG_WRITE(GPIO_OUT1_W1TC_REG, 1UL << (pin - 32));
	}
}

// ================================================================
//   CONFIGURATION FILE HANDLING (unchanged)
// ================================================================
void createDefaultConfig()
{
	File file = SD.open(configFileName, FILE_WRITE);
	if (!file)
		return;

	uint8_t mac[6];
	WiFi.macAddress(mac);
	char socketId[20];
	snprintf(socketId, sizeof(socketId), "Socket-%02X%02X%02X", mac[3], mac[4], mac[5]);

	file.println("# --- SOCKET CONFIGURATION ---");
	file.printf("SOCKET_ID=%s\n", socketId);
	file.println("WIFI_SSID=YOUR_WIFI_NAME");
	file.println("WIFI_PASS=YOUR_WIFI_PASSWORD");
	file.println("SERVER_HOST=raspberrypi");
	file.println("");
	file.println("# --- HARDWARE LIMITS ---");
	file.println("LIMIT_OC=15.0");
	file.println("LIMIT_UV=190.0");
	file.println("LIMIT_FREQ=50");
	file.println("");
	file.println("# --- TIMER DATA ---");
	file.println("TIMER_ACTIVE=false");
	file.println("TIMER_ON=0");
	file.println("TIMER_OFF=0");
	file.println("");
	file.println("# Paste your certificates precisely between the bracket tags below");
	file.println("[CA_CERT]");
	file.println("-----BEGIN CERTIFICATE-----");
	file.println("-----END CERTIFICATE-----");
	file.println("[/CA_CERT]");
	file.println("");
	file.println("[CLIENT_CERT]");
	file.println("-----BEGIN CERTIFICATE-----");
	file.println("-----END CERTIFICATE-----");
	file.println("[/CLIENT_CERT]");
	file.println("");
	file.println("[CLIENT_KEY]");
	file.println("-----BEGIN RSA PRIVATE KEY-----");
	file.println("-----END RSA PRIVATE KEY-----");
	file.println("[/CLIENT_KEY]");

	file.close();
}

bool loadConfig()
{
	if (!SD.exists(configFileName))
	{
		createDefaultConfig();
		return false;
	}
	File file = SD.open(configFileName, FILE_READ);
	if (!file)
		return false;

	String currentTag = "";
	String certBuffer = "";
	certBuffer.reserve(2048);
	String tempSSID = "", tempPASS = "", tempHOST = "";

	while (file.available())
	{
		String line = file.readStringUntil('\n');
		line.trim();

		if (line.length() == 0 || line.startsWith("#"))
			continue;

		if (line == "[CA_CERT]")
		{
			currentTag = "CA";
			certBuffer = "";
			continue;
		}
		if (line == "[/CA_CERT]")
		{
			ca_cert = strdup(certBuffer.c_str());
			currentTag = "";
			continue;
		}

		if (line == "[CLIENT_CERT]")
		{
			currentTag = "CERT";
			certBuffer = "";
			continue;
		}
		if (line == "[/CLIENT_CERT]")
		{
			client_cert = strdup(certBuffer.c_str());
			currentTag = "";
			continue;
		}

		if (line == "[CLIENT_KEY]")
		{
			currentTag = "KEY";
			certBuffer = "";
			continue;
		}
		if (line == "[/CLIENT_KEY]")
		{
			client_key = strdup(certBuffer.c_str());
			currentTag = "";
			continue;
		}

		if (currentTag != "")
		{
			certBuffer += line + "\n";
			continue;
		}

		int splitIndex = line.indexOf('=');
		if (splitIndex > 0)
		{
			String key = line.substring(0, splitIndex);
			String value = line.substring(splitIndex + 1);
			key.trim();
			value.trim();

			if (key == "WIFI_SSID")
				tempSSID = value;
			else if (key == "WIFI_PASS")
				tempPASS = value;
			else if (key == "SERVER_HOST")
				tempHOST = value;
			else if (key == "LIMIT_OC")
				limitOverCurrent = value.toFloat();
			else if (key == "LIMIT_UV")
				limitUnderVoltage = value.toFloat();
			else if (key == "LIMIT_FREQ")
				limitExpectedFreq = value.toInt();
			else if (key == "TIMER_ACTIVE")
				timerActive = (value == "true" || value == "1");
			else if (key == "TIMER_ON")
				timerOnTime = value.toInt();
			else if (key == "TIMER_OFF")
				timerOffTime = value.toInt();
		}
	}
	file.close();

	ssid = strdup(tempSSID.c_str());
	password = strdup(tempPASS.c_str());
	serverHostName = strdup(tempHOST.c_str());

	return true;
}

// ================================================================
//   SETUP
// ================================================================
void setup()
{
	Serial.begin(115200);
	WiFi.mode(WIFI_STA);

	Rtc.Begin();
	if (!Rtc.GetIsRunning())
		Rtc.SetIsRunning(true);
	if (Rtc.GetIsWriteProtected())
		Rtc.SetIsWriteProtected(false);
	syncSystemTimeFromRTC(); // Setup internal clock for offline ops early

	pinMode(BTN_DISPLAY_PIN, INPUT_PULLUP);
	pinMode(BTN_RELAY_PIN, INPUT_PULLUP);
	pinMode(BTN_RESET_PIN, INPUT_PULLUP);

	display.begin();
	display.setRotation(1);
	display.fillScreen(TFT_BLACK);
	display.setTextColor(TFT_WHITE, TFT_BLACK);
	display.setTextSize(2);
	display.println("Booting System...");
	lastInteractionTime = millis();

	pinMode(RELAY_PIN, OUTPUT);
	fastDigitalWrite(RELAY_PIN, 0);
	pinMode(BEEPER_PIN, OUTPUT);
	fastDigitalWrite(BEEPER_PIN, 0);
	relayState = false;

	analogReadResolution(12);

	hspi.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
	if (!SD.begin(SD_CS, hspi, 1000000))
	{
		display.println("Card Mount Failed!");
	}
	else
	{
		display.println("Card Mount Success!");

		// --- LOAD CONFIGURATION ---
		if (!loadConfig())
		{
			display.fillScreen(TFT_MAROON);
			display.setTextColor(TFT_WHITE);
			display.setTextDatum(middle_center);
			display.drawString("NO CONFIG FOUND", 160, 100, &fonts::Font2);
			display.drawString("Default config.cfg created.", 160, 140, &fonts::Font2);
			display.drawString("Please remove SD card,", 160, 160, &fonts::Font2);
			display.drawString("edit file on computer,", 160, 180, &fonts::Font2);
			display.drawString("and restart device.", 160, 200, &fonts::Font2);

			Serial.println("System halted: Waiting for user to configure config.cfg");
			while (true)
			{
				delay(1000);
			} // Halt system
		}
		else
		{
			display.println("Load configs success from SD card!");
			display.printf("WIFI ssid: %s.\n", ssid);
			display.printf("Srv hostname: %s\n", serverHostName);
			display.printf("Limits: OC: %.1f A UV: %.0f V Freq: %d Hz\n", limitOverCurrent, limitUnderVoltage, limitExpectedFreq);
			if (timerActive)
				display.println("Timer data loaded!");
		}
	}

	pzem.begin(Serial2, RX2_PIN, TX2_PIN, 0x01, true);
	pzem.setCallback([](const Mycila::PZEM::EventType evt, const Mycila::PZEM::Data &data)
					 {
        if (evt == Mycila::PZEM::EventType::EVT_READ) {
            pzemFrequency = data.frequency;
            pzemVoltage = data.voltage;
            pzemCurrent = data.current;
            pzemActivePower = data.activePower;
            pzemPowerFactor = data.powerFactor;
            pzemApparentPower = data.apparentPower;
            pzemReactivePower = data.reactivePower;
            pzemActiveEnergy = data.activeEnergy;
            pzemValid = true;
            lastPzemUpdate = millis();
        } });

	uint8_t mac[6];
	WiFi.macAddress(mac);
	snprintf(hostname, sizeof(hostname), "Socket-%02X%02X%02X", mac[3], mac[4], mac[5]);

	snprintf(topicTelemetry, sizeof(topicTelemetry), "telemetry/%s/pzem", hostname);
	snprintf(topicStateRelay, sizeof(topicStateRelay), "state/%s/relay", hostname);
	snprintf(topicStateFault, sizeof(topicStateFault), "state/%s/fault", hostname);
	snprintf(topicStateTimer, sizeof(topicStateTimer), "state/%s/timer", hostname);
	snprintf(topicCmd, sizeof(topicCmd), "cmd/%s/#", hostname);

	// History Topics
	snprintf(topicHistoryPzem, sizeof(topicHistoryPzem), "history/%s/pzem", hostname);
	snprintf(topicHistoryState, sizeof(topicHistoryState), "history/%s/state", hostname);

	// START WIFI NON-BLOCKING
	WiFi.setHostname(hostname);
	WiFi.setAutoReconnect(true);
	WiFi.persistent(true);
	WiFi.begin(ssid, password);

	// MQTT client certificates and settings will be applied later,
	// once WiFi is connected and the server IP is resolved.
	// (see maintainConnections())

	// Set a temporary callback for MQTT messages (will be overridden later)
	mqttClient.setOnMessageCallback(mqttCallback);

	display.fillScreen(TFT_BLACK);
}

// ================================================================
//   MAIN LOOP
// ================================================================
void loop()
{
	int rawAdc = analogRead(ADC_PIN);
	int amplitude = abs(rawAdc - DC_BIAS_CENTER);

	// Hardware over‑current detection
	if (amplitude > FAULT_AMPLITUDE_THRESHOLD)
	{
		if (faultStartTime == 0)
			faultStartTime = millis();
		else if ((millis() - faultStartTime) > INRUSH_SAFE_DURATION_MS)
		{
			if (!isFaultDetected)
			{
				relayState = false;
				fastDigitalWrite(RELAY_PIN, 0);
				isFaultDetected = true;
				currentFault = FAULT_HW_OVERCURRENT;
				publishFaultState();
				publishRelayState();
				wakeDisplay();
			}
		}
	}
	else
	{
		faultStartTime = 0;
	}

	if (isFaultDetected)
		fastDigitalWrite(BEEPER_PIN, 1);
	else
		fastDigitalWrite(BEEPER_PIN, 0);

	handleButtons();
	processSerialCommands();
	maintainConnections();

	// MQTT upload loop is handled internally by the library.
	// We still process offline history uploads when online.
	processOfflineUploads();

	unsigned long currentMillis = millis();
	if (currentMillis - lastTelemetryTime > TELEMETRY_INTERVAL)
	{
		lastTelemetryTime = currentMillis;
		if (pzemValid)
		{
			publishTelemetry();
			checkSoftwareFaults();
		}
	}

	if (currentMillis - lastStateTelemetryTime > STATE_TELEMETRY_INTERVAL)
	{
		lastStateTelemetryTime = currentMillis;
		publishRelayState();
		publishFaultState();
		publishTimerState();
	}

	handleTimerLogic();

	if (currentMillis - lastHeapReportTime > HEAP_REPORT_INTERVAL)
	{
		lastHeapReportTime = currentMillis;
		Serial.printf("System Health - Free Heap: %d bytes, Max Block: %d bytes\n", ESP.getFreeHeap(), ESP.getMaxAllocHeap());
	}

	if (displayIsAwake && (currentMillis - lastDisplayUpdateTime > DISPLAY_UPDATE_INTERVAL))
	{
		lastDisplayUpdateTime = currentMillis;
		updateDisplayUI();
	}

	if (displayIsAwake && !isFaultDetected && (currentMillis - lastInteractionTime > DISPLAY_TIMEOUT_MS))
	{
		displayIsAwake = false;
		display.sleep();
	}
}

// ================================================================
//   RTC SYNCHRONIZATION
// ================================================================
void syncSystemTimeFromRTC()
{
	if (!Rtc.GetIsRunning())
		return;
	RtcDateTime dt = Rtc.GetDateTime();

	if (dt.IsValid() && dt.Year() > 2020)
	{
		setenv("TZ", time_zone, 1);
		tzset();

		struct tm t = {0};
		t.tm_year = dt.Year() - 1900;
		t.tm_mon = dt.Month() - 1;
		t.tm_mday = dt.Day();
		t.tm_hour = dt.Hour();
		t.tm_min = dt.Minute();
		t.tm_sec = dt.Second();

		time_t timeSinceEpoch = mktime(&t);

		struct timeval tv;
		tv.tv_sec = timeSinceEpoch;
		tv.tv_usec = 0;
		settimeofday(&tv, NULL);
	}
}

// ================================================================
//   DISPLAY WAKE HANDLER
// ================================================================
void wakeDisplay()
{
	lastInteractionTime = millis();
	if (!displayIsAwake)
	{
		displayIsAwake = true;
		forceRedraw = true;
		display.wakeup();
		display.begin();
		updateDisplayUI();
	}
}

// ================================================================
//   BUTTON HANDLING
// ================================================================
void handleButtons()
{
	unsigned long currentMillis = millis();

	// --- DISPLAY BUTTON (SHORT/LONG PRESS) ---
	bool readingDisp = digitalRead(BTN_DISPLAY_PIN);
	if (readingDisp != lastReadingBtnDisp)
		dbTimeDisp = currentMillis;

	if ((currentMillis - dbTimeDisp) > DEBOUNCE_DELAY)
	{
		if (readingDisp != debouncedStateBtnDisp)
		{
			debouncedStateBtnDisp = readingDisp;

			if (debouncedStateBtnDisp == LOW)
			{
				btnDispPressTime = currentMillis;
				btnDispLongPressHandled = false;
			}
			else
			{
				if (!btnDispLongPressHandled)
				{
					if (displayIsAwake)
					{
						if (isFaultDetected)
							return;
						displayIsAwake = false;
						display.sleep();
					}
					else
					{
						wakeDisplay();
					}
				}
			}
		}
	}

	if (debouncedStateBtnDisp == LOW && !btnDispLongPressHandled)
	{
		if (currentMillis - btnDispPressTime >= LONG_PRESS_MS)
		{
			if (isFaultDetected)
				return;
			btnDispLongPressHandled = true;
			wakeDisplay();
			currentPage = (currentPage + 1) % MAX_PAGES;
			forceRedraw = true;
			updateDisplayUI();
		}
	}
	lastReadingBtnDisp = readingDisp;

	// --- RELAY BUTTON ---
	bool readingRelay = digitalRead(BTN_RELAY_PIN);
	if (readingRelay != lastReadingBtnRelay)
		dbTimeRelay = currentMillis;
	if ((currentMillis - dbTimeRelay) > DEBOUNCE_DELAY)
	{
		if (readingRelay != debouncedStateBtnRelay)
		{
			debouncedStateBtnRelay = readingRelay;
			if (debouncedStateBtnRelay == LOW)
			{
				setRelayState(!relayState, "HW_Button");
				wakeDisplay();
			}
		}
	}
	lastReadingBtnRelay = readingRelay;

	// --- RESET BUTTON ---
	bool readingReset = digitalRead(BTN_RESET_PIN);
	if (readingReset != lastReadingBtnReset)
		dbTimeReset = currentMillis;
	if ((currentMillis - dbTimeReset) > DEBOUNCE_DELAY)
	{
		if (readingReset != debouncedStateBtnReset)
		{
			debouncedStateBtnReset = readingReset;
			if (debouncedStateBtnReset == LOW)
			{
				systemReset();
				wakeDisplay();
			}
		}
	}
	lastReadingBtnReset = readingReset;
}

// ================================================================
//   DISPLAY UI UPDATE (unchanged)
// ================================================================
void updateDisplayUI()
{
	static bool lastFaultState = !isFaultDetected;
	if (isFaultDetected != lastFaultState)
	{
		forceRedraw = true;
		lastFaultState = isFaultDetected;
	}

	uint16_t bg_color = display.color565(15, 20, 30);
	uint16_t panel_color = display.color565(35, 45, 65);
	uint16_t header_color = display.color565(20, 30, 45);
	uint16_t border_color = display.color565(60, 75, 100);

	display.startWrite();

	if (isFaultDetected)
	{
		if (forceRedraw)
		{
			display.fillScreen(TFT_RED);
			display.fillRoundRect(20, 40, 280, 160, 10, TFT_MAROON);
			display.drawRoundRect(20, 40, 280, 160, 10, TFT_WHITE);
			display.setTextColor(TFT_WHITE);
			display.setTextDatum(middle_center);
			display.drawString("SYSTEM HALT", 160, 65, &fonts::Font4);
			display.drawString("Press Reset Button", 160, 170, &fonts::Font2);
			forceRedraw = false;
		}

		const char *reasonStr = "UNKNOWN";
		switch (currentFault)
		{
		case FAULT_HW_OVERCURRENT:
			reasonStr = "HW OVERCURRENT";
			break;
		case FAULT_SW_OVERCURRENT:
			reasonStr = "SW OVERCURRENT";
			break;
		case FAULT_UNDER_VOLTAGE:
			reasonStr = "UNDER VOLTAGE";
			break;
		case FAULT_FREQ_ERROR:
			reasonStr = "FREQ ERROR";
			break;
		case FAULT_BLACK_OUT:
			reasonStr = "BLACK OUT";
			break;
		default:
			break;
		}

		display.setTextColor(TFT_YELLOW, TFT_MAROON);
		display.setTextDatum(middle_center);
		display.setTextPadding(260);
		display.drawString("FAULT DETECTED!", 160, 105, &fonts::Font2);
		display.drawString(reasonStr, 160, 135, &fonts::Font4);
		display.setTextPadding(0);
	}
	else
	{
		if (forceRedraw)
		{
			display.fillScreen(bg_color);
			display.fillRect(0, 0, 320, 26, header_color);
			display.drawFastHLine(0, 26, 320, border_color);

			if (currentPage == 0)
			{
				// Page 1: Static Grid UI
				display.fillRoundRect(5, 32, 310, 42, 5, panel_color);
				display.drawRoundRect(5, 32, 310, 42, 5, border_color);
				display.fillRoundRect(5, 80, 150, 75, 5, panel_color);
				display.drawRoundRect(5, 80, 150, 75, 5, border_color);
				display.setTextSize(1.5f);
				display.setTextColor(TFT_CYAN);
				display.setTextDatum(middle_left);
				display.drawString("Grid Status", 12, 90, &fonts::Font2);
				display.fillRoundRect(165, 80, 150, 75, 5, panel_color);
				display.drawRoundRect(165, 80, 150, 75, 5, border_color);
				display.drawString("Load Current", 172, 90, &fonts::Font2);
				display.fillRoundRect(5, 160, 150, 75, 5, panel_color);
				display.drawRoundRect(5, 160, 150, 75, 5, border_color);
				display.drawString("Active Power", 12, 170, &fonts::Font2);
				display.fillRoundRect(165, 160, 150, 75, 5, panel_color);
				display.drawRoundRect(165, 160, 150, 75, 5, border_color);
				display.drawString("Total Energy", 172, 170, &fonts::Font2);
			}
			else if (currentPage == 1)
			{
				// Page 2: Static Device Info UI
				display.fillRoundRect(5, 32, 310, 200, 5, panel_color);
				display.drawRoundRect(5, 32, 310, 200, 5, border_color);
				display.setTextSize(1.5f);
				display.setTextColor(TFT_CYAN);
				display.setTextDatum(middle_center);
				display.drawString("--- Device Information ---", 160, 45, &fonts::Font2);
			}
			forceRedraw = false;
		}

		// Shared header
		display.setTextDatum(middle_left);
		display.setTextPadding(80);
		display.setTextColor(WiFi.status() == WL_CONNECTED ? TFT_GREEN : TFT_RED, header_color);
		display.setTextSize(1.8f);
		if (!timerActive)
		{
			display.drawString(WiFi.status() == WL_CONNECTED ? "WiFi: OK          " : "WiFi: ERR          ", 5, 13, &fonts::Font2);
		}
		else
		{
			display.drawString(WiFi.status() == WL_CONNECTED ? "WiFi: OK Timer ON" : "WiFi: ERR Timer ON", 5, 13, &fonts::Font2);
		}

		display.setTextDatum(middle_right);
		display.setTextColor(mqttClient.isConnected() ? TFT_GREEN : TFT_RED, header_color);
		display.setTextPadding(120);
		display.setTextSize(1.8f);
		display.drawString(mqttClient.isConnected() ? "MQTT: OK" : "MQTT: ERR", 315, 13, &fonts::Font2);

		// Dynamic page content
		char buf[64];
		if (currentPage == 0)
		{
			display.setTextDatum(middle_center);
			display.setTextColor(relayState ? TFT_GREEN : TFT_SILVER, panel_color);
			display.setTextPadding(280);
			display.setTextSize(1.5f);
			display.drawString(relayState ? "RELAY: ON" : "RELAY: OFF", 160, 58, &fonts::Font4);

			display.setTextDatum(middle_center);
			display.setTextPadding(140);

			display.setTextColor(TFT_YELLOW, panel_color);
			snprintf(buf, sizeof(buf), "%.1f V", pzemVoltage);
			display.drawString(buf, 80, 120, &fonts::Font4);

			display.setTextColor(TFT_WHITE, panel_color);
			snprintf(buf, sizeof(buf), "%.1f Hz", pzemFrequency);
			display.drawString(buf, 80, 142, &fonts::Font2);

			display.setTextColor(TFT_CYAN, panel_color);
			snprintf(buf, sizeof(buf), "%.2f A", pzemCurrent);
			display.drawString(buf, 240, 128, &fonts::Font4);

			display.setTextColor(TFT_ORANGE, panel_color);
			if (pzemActivePower >= 1000)
			{
				snprintf(buf, sizeof(buf), "%.3f kW", pzemActivePower / 1000.0);
				display.drawString(buf, 80, 200, &fonts::Font4);
			}
			else
			{
				snprintf(buf, sizeof(buf), "%.1f W", pzemActivePower);
				display.drawString(buf, 80, 200, &fonts::Font4);
			}

			display.setTextColor(TFT_WHITE, panel_color);
			snprintf(buf, sizeof(buf), "PF: %.2f", pzemPowerFactor);
			display.drawString(buf, 80, 222, &fonts::Font2);

			display.setTextColor(TFT_GREENYELLOW, panel_color);
			if (pzemActiveEnergy >= 1000)
			{
				snprintf(buf, sizeof(buf), "%.2f kWh", pzemActiveEnergy / 1000.0);
				display.drawString(buf, 240, 200, &fonts::Font4);
				snprintf(buf, sizeof(buf), "%lu Wh", pzemActiveEnergy);
				display.setTextColor(TFT_DARKGREY, panel_color);
				display.drawString(buf, 240, 222, &fonts::Font2);
			}
			else
			{
				snprintf(buf, sizeof(buf), "%lu Wh", pzemActiveEnergy);
				display.drawString(buf, 240, 208, &fonts::Font4);
			}
			display.setTextPadding(0);
		}
		else if (currentPage == 1)
		{
			display.setTextDatum(middle_left);
			display.setTextPadding(280);
			display.setTextSize(1.5f);

			struct tm timeinfo;
			if (getLocalTime(&timeinfo, 0))
			{
				strftime(buf, sizeof(buf), "Time: %Y-%m-%d %H:%M:%S", &timeinfo);
			}
			else
			{
				snprintf(buf, sizeof(buf), "Time: Syncing...");
			}
			display.setTextColor(TFT_WHITE, panel_color);
			display.drawString(buf, 15, 75, &fonts::Font2);

			snprintf(buf, sizeof(buf), "IP: %s", WiFi.localIP().toString().c_str());
			display.drawString(buf, 15, 105, &fonts::Font2);

			snprintf(buf, sizeof(buf), "ID: %s", hostname);
			display.drawString(buf, 15, 135, &fonts::Font2);

			uint32_t sdUsed = SD.usedBytes() / (1024 * 1024);
			uint32_t sdTotal = SD.totalBytes() / (1024 * 1024);
			snprintf(buf, sizeof(buf), "SD Space: %lu MB / %lu MB", sdUsed, sdTotal);
			display.drawString(buf, 15, 165, &fonts::Font2);

			uint32_t uptime = millis() / 1000;
			uint32_t upD = uptime / 86400;
			uint32_t upH = (uptime % 86400) / 3600;
			uint32_t upM = (uptime % 3600) / 60;
			snprintf(buf, sizeof(buf), "Uptime: %lud %luh %lum", upD, upH, upM);
			display.drawString(buf, 15, 195, &fonts::Font2);

			display.setTextPadding(0);
		}
	}
	display.endWrite();
}

// ================================================================
//   SYSTEM RESET
// ================================================================
void systemReset()
{
	setRelayState(false, "HW_Reset");
	pzem.resetEnergy();
	isFaultDetected = false;
	currentFault = FAULT_NONE;
	faultStartTime = 0;
	timerActive = false;
	publishFaultState();
	publishRelayState();
	publishTimerState();
	updateDisplayUI();
}

// ================================================================
//   RELAY CONTROL
// ================================================================
void setRelayState(bool state, const char *source)
{
	if (isFaultDetected && state == true)
		return;
	if (relayState != state)
	{
		relayState = state;
		fastDigitalWrite(RELAY_PIN, relayState);
		if (displayIsAwake)
			updateDisplayUI();
		publishRelayState();

		// If timer was running but something else changed relay, cancel timer
		if (timerActive && (strcmp(source, "Timer") != 0))
		{
			timerActive = false;
			timerOnTime = 0;
			timerOffTime = 0;
			publishTimerState();
			updateConfigTimerInFile(false, 0, 0);
		}
	}
}

// ================================================================
//   TIMER LOGIC
// ================================================================
void handleTimerLogic()
{
	if (!timerActive)
		return;
	time_t now;
	time(&now);
	if (now >= timerOnTime && now < timerOffTime)
	{
		if (!relayState)
			setRelayState(true, "Timer");
	}
	else if (now >= timerOffTime)
	{
		if (relayState)
			setRelayState(false, "Timer");
		timerActive = false;
		timerOnTime = 0;
		timerOffTime = 0;
		publishTimerState();
		updateConfigTimerInFile(false, 0, 0);
	}
}

// ================================================================
//   SOFTWARE FAULT DETECTION (unchanged)
// ================================================================
void checkSoftwareFaults()
{
	if (isFaultDetected)
		return;

	bool faultTripped = false;

	if (pzemCurrent > limitOverCurrent)
	{
		currentFault = FAULT_SW_OVERCURRENT;
		faultTripped = true;
	}
	else if (millis() - lastPzemUpdate > PZEM_COMM_TIMEOUT_MS)
	{
		currentFault = FAULT_BLACK_OUT;
		faultTripped = true;
		underVoltageConfirmStart = 0;
		freqErrorConfirmStart = 0;
	}
	else if (pzemVoltage == 0.0f)
	{
		currentFault = FAULT_BLACK_OUT;
		faultTripped = true;
		underVoltageConfirmStart = 0;
		freqErrorConfirmStart = 0;
	}
	else
	{
		bool underCondition = (pzemVoltage > 0.0f && pzemVoltage < limitUnderVoltage);
		bool freqCondition = (pzemFrequency > 0.0f && fabs(pzemFrequency - (float)limitExpectedFreq) > 2.0f);

		if (underCondition)
		{
			if (underVoltageConfirmStart == 0)
			{
				underVoltageConfirmStart = millis();
			}
			else if (millis() - underVoltageConfirmStart >= SOFT_FAULT_CONFIRM_MS)
			{
				currentFault = FAULT_UNDER_VOLTAGE;
				faultTripped = true;
				freqErrorConfirmStart = 0;
			}
		}
		else
		{
			underVoltageConfirmStart = 0;
		}

		if (!faultTripped && freqCondition)
		{
			if (freqErrorConfirmStart == 0)
			{
				freqErrorConfirmStart = millis();
			}
			else if (millis() - freqErrorConfirmStart >= SOFT_FAULT_CONFIRM_MS)
			{
				currentFault = FAULT_FREQ_ERROR;
				faultTripped = true;
			}
		}
		else
		{
			freqErrorConfirmStart = 0;
		}
	}

	if (faultTripped)
	{
		isFaultDetected = true;
		setRelayState(false, "Software Protection");
		publishFaultState();
		wakeDisplay();
	}
}

// ================================================================
//   OFFLINE DATA SAVE
// ================================================================
void saveCombinedStateOffline()
{
	File f = SD.open(statesFileName, FILE_APPEND);
	if (f)
	{
		StateRecord rec;
		rec.timestamp = (uint32_t)time(NULL);
		rec.relayState = relayState ? 1 : 0;
		rec.faultDetected = isFaultDetected ? 1 : 0;
		rec.timerActive = timerActive ? 1 : 0;
		f.write((uint8_t *)&rec, sizeof(StateRecord));
		f.close();
	}
}

// ================================================================
//   MQTT PUBLISH FUNCTIONS (adapted to ESP32MQTTClient)
// ================================================================
void publishTelemetry()
{
	if (!mqttClient.isConnected())
	{
		// Offline: save tightly packed struct to SD
		File f = SD.open(pzemFileName, FILE_APPEND);
		if (f)
		{
			PzemRecord rec;
			rec.timestamp = (uint32_t)time(NULL);
			rec.voltage = pzemVoltage;
			rec.current = pzemCurrent;
			rec.activePower = pzemActivePower;
			rec.apparentPower = pzemApparentPower;
			rec.reactivePower = isnan(pzemReactivePower) ? 0.0 : pzemReactivePower;
			rec.powerFactor = pzemPowerFactor;
			rec.frequency = pzemFrequency;
			rec.activeEnergy = pzemActiveEnergy;
			f.write((uint8_t *)&rec, sizeof(PzemRecord));
			f.close();
		}
		return;
	}

	char payload[256];
	float safeReactivePower = isnan(pzemReactivePower) ? 0.0 : pzemReactivePower;
	snprintf(payload, sizeof(payload),
			 "{\"voltage\":%.2f,\"current\":%.2f,\"activePower\":%.2f,\"apparentPower\":%.2f,\"reactivePower\":%.2f,\"powerFactor\":%.2f,\"frequency\":%.1f,\"energy\":%lu}",
			 pzemVoltage, pzemCurrent, pzemActivePower, pzemApparentPower, safeReactivePower, pzemPowerFactor, pzemFrequency, pzemActiveEnergy);
	mqttClient.publish(topicTelemetry, payload, 0, false);
}

void publishRelayState()
{
	if (!mqttClient.isConnected())
	{
		saveCombinedStateOffline();
		return;
	}
	char payload[32];
	snprintf(payload, sizeof(payload), "{\"state\":\"%s\"}", relayState ? "ON" : "OFF");
	mqttClient.publish(topicStateRelay, payload, 0, true);
}

void publishFaultState()
{
	if (!mqttClient.isConnected())
	{
		saveCombinedStateOffline();
		return;
	}
	char payload[128];
	const char *reasonStr = "NONE";
	switch (currentFault)
	{
	case FAULT_HW_OVERCURRENT:
		reasonStr = "HW_OVERCURRENT";
		break;
	case FAULT_SW_OVERCURRENT:
		reasonStr = "SW_OVERCURRENT";
		break;
	case FAULT_UNDER_VOLTAGE:
		reasonStr = "UNDER_VOLTAGE";
		break;
	case FAULT_FREQ_ERROR:
		reasonStr = "FREQ_ERROR";
		break;
	case FAULT_BLACK_OUT:
		reasonStr = "BLACK_OUT";
		break;
	default:
		break;
	}
	snprintf(payload, sizeof(payload), "{\"fault\":%s,\"reason\":\"%s\"}", isFaultDetected ? "true" : "false", reasonStr);
	mqttClient.publish(topicStateFault, payload, 0, true);
}

void publishTimerState()
{
	if (!mqttClient.isConnected())
	{
		saveCombinedStateOffline();
		return;
	}
	char payload[128];
	snprintf(payload, sizeof(payload), "{\"active\":%s,\"onTime\":%ld,\"offTime\":%ld}", timerActive ? "true" : "false", (long)timerOnTime, (long)timerOffTime);
	mqttClient.publish(topicStateTimer, payload, 0, true);
}

// ================================================================
//   OFFLINE HISTORY UPLOAD (unchanged, uses isConnected())
// ================================================================
void processOfflineUploads()
{
	if (!mqttClient.isConnected())
		return;

	if (millis() - lastUploadTime < UPLOAD_DELAY_MS)
		return;

	// Process PZEM history
	if (isUploadingPzem)
	{
		File f = SD.open(pzemFileName, FILE_READ);
		if (!f)
		{
			isUploadingPzem = false;
			return;
		}

		f.seek(pzemUploadOffset);
		PzemRecord chunk[CHUNK_SIZE];
		size_t bytesRead = f.read((uint8_t *)chunk, sizeof(chunk));

		if (bytesRead > 0)
		{
			int records = bytesRead / sizeof(PzemRecord);
			char payload[512] = "[";
			for (int i = 0; i < records; i++)
			{
				char temp[150];
				snprintf(temp, sizeof(temp), "{\"ts\":%u,\"v\":%.2f,\"c\":%.2f,\"aP\":%.2f,\"apP\":%.2f,\"rP\":%.2f,\"pF\":%.2f,\"f\":%.1f,\"e\":%u}%s",
						 chunk[i].timestamp, chunk[i].voltage, chunk[i].current, chunk[i].activePower,
						 chunk[i].apparentPower, chunk[i].reactivePower, chunk[i].powerFactor,
						 chunk[i].frequency, chunk[i].activeEnergy, (i == records - 1) ? "" : ",");
				strcat(payload, temp);
			}
			strcat(payload, "]");
			mqttClient.publish(topicHistoryPzem, payload, 0, false);
			pzemUploadOffset += bytesRead;
			lastUploadTime = millis();
		}
		else
		{
			f.close();
			SD.remove(pzemFileName);
			isUploadingPzem = false;
			pzemUploadOffset = 0;
			Serial.println("PZEM History sync complete.");
		}
	}

	// Process states history
	else if (isUploadingStates)
	{
		File f = SD.open(statesFileName, FILE_READ);
		if (!f)
		{
			isUploadingStates = false;
			return;
		}

		f.seek(statesUploadOffset);
		StateRecord chunk[CHUNK_SIZE];
		size_t bytesRead = f.read((uint8_t *)chunk, sizeof(chunk));

		if (bytesRead > 0)
		{
			int records = bytesRead / sizeof(StateRecord);
			char payload[512] = "[";
			for (int i = 0; i < records; i++)
			{
				char temp[100];
				snprintf(temp, sizeof(temp), "{\"ts\":%u,\"relay\":%u,\"fault\":%u,\"timer\":%u}%s",
						 chunk[i].timestamp, chunk[i].relayState, chunk[i].faultDetected, chunk[i].timerActive,
						 (i == records - 1) ? "" : ",");
				strcat(payload, temp);
			}
			strcat(payload, "]");
			mqttClient.publish(topicHistoryState, payload, 0, false);
			statesUploadOffset += bytesRead;
			lastUploadTime = millis();
		}
		else
		{
			f.close();
			SD.remove(statesFileName);
			isUploadingStates = false;
			statesUploadOffset = 0;
			Serial.println("States History sync complete.");
		}
	}
}

// ================================================================
//   CONFIG FILE UPDATE FUNCTIONS (unchanged)
// ================================================================
void updateConfigLimitsInFile(float oc, float uv, int freq)
{
	if (!SD.exists(configFileName))
		return;

	File file = SD.open(configFileName, FILE_READ);
	File tempFile = SD.open("/config_tmp.cfg", FILE_WRITE);
	if (!file || !tempFile)
		return;

	while (file.available())
	{
		String line = file.readStringUntil('\n');
		if (line.endsWith("\r"))
			line.remove(line.length() - 1);
		String trimmedLine = line;
		trimmedLine.trim();

		if (trimmedLine.startsWith("LIMIT_OC="))
			tempFile.printf("LIMIT_OC=%.1f\n", oc);
		else if (trimmedLine.startsWith("LIMIT_UV="))
			tempFile.printf("LIMIT_UV=%.1f\n", uv);
		else if (trimmedLine.startsWith("LIMIT_FREQ="))
			tempFile.printf("LIMIT_FREQ=%d\n", freq);
		else
			tempFile.println(line);
	}
	file.close();
	tempFile.close();
	SD.remove(configFileName);
	SD.rename("/config_tmp.cfg", configFileName);
}

void updateConfigTimerInFile(bool active, time_t onT, time_t offT)
{
	if (!SD.exists(configFileName))
		return;

	File file = SD.open(configFileName, FILE_READ);
	File tempFile = SD.open("/config_tmp.cfg", FILE_WRITE);
	if (!file || !tempFile)
		return;

	while (file.available())
	{
		String line = file.readStringUntil('\n');
		if (line.endsWith("\r"))
			line.remove(line.length() - 1);
		String trimmedLine = line;
		trimmedLine.trim();

		if (trimmedLine.startsWith("TIMER_ACTIVE="))
			tempFile.printf("TIMER_ACTIVE=%s\n", active ? "true" : "false");
		else if (trimmedLine.startsWith("TIMER_ON="))
			tempFile.printf("TIMER_ON=%ld\n", (long)onT);
		else if (trimmedLine.startsWith("TIMER_OFF="))
			tempFile.printf("TIMER_OFF=%ld\n", (long)offT);
		else
			tempFile.println(line);
	}
	file.close();
	tempFile.close();
	SD.remove(configFileName);
	SD.rename("/config_tmp.cfg", configFileName);
}

// ================================================================
//   MQTT MESSAGE CALLBACK (adapted to std::string)
// ================================================================
void mqttCallback(const std::string &topicStr, const std::string &message)
{
	// Topic string is already a std::string, extract the subtopic part
	size_t pos = topicStr.rfind('/');
	if (pos == std::string::npos)
		return;
	std::string subTopic = topicStr.substr(pos + 1);

	// The original logic used strcasecmp, we can compare strings
	if (subTopic == "relay")
	{
		if (message == "ON" || message == "1")
			setRelayState(true, "MQTT");
		else if (message == "OFF" || message == "0")
			setRelayState(false, "MQTT");
	}
	else if (subTopic == "reset")
	{
		if (message == "1" || message == "true")
		{
			wakeDisplay();
			systemReset();
		}
	}
	else if (subTopic == "timer")
	{
		if (message == "OFF")
		{
			timerActive = false;
			timerOnTime = 0;
			timerOffTime = 0;
			publishTimerState();
			updateConfigTimerInFile(false, 0, 0);
		}
		else
		{
			long onT, offT;
			if (sscanf(message.c_str(), "%ld,%ld", &onT, &offT) == 2)
			{
				time_t now;
				time(&now);
				if (onT > now && offT > onT)
				{
					timerOnTime = onT;
					timerOffTime = offT;
					timerActive = true;
					publishTimerState();
					updateConfigTimerInFile(true, onT, offT);
				}
			}
		}
	}
	else if (subTopic == "config")
	{
		float oc, uv;
		int freq;
		if (sscanf(message.c_str(), "%f,%f,%d", &oc, &uv, &freq) == 3)
		{
			limitOverCurrent = oc;
			limitUnderVoltage = uv;
			limitExpectedFreq = freq;
			updateConfigLimitsInFile(oc, uv, freq);
		}
	}
}

// ================================================================
//   NTP & CONNECTION MAINTENANCE (simplified for new MQTT lib)
// ================================================================
void checkLocalTime()
{
	struct tm timeinfo;
	getLocalTime(&timeinfo);
}

void timeAvailable(struct timeval *t)
{
	checkLocalTime();
	struct tm timeinfo;
	if (getLocalTime(&timeinfo))
	{
		RtcDateTime rtcTime(timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday, timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
		Rtc.SetDateTime(rtcTime);
	}
}

void forceTimeSync()
{
	sntp_set_sync_interval(3600000);
	sntp_set_time_sync_notification_cb(timeAvailable);
	configTzTime(time_zone, ntpServer1, ntpServer2, ntpServer3);
}

void resolveHostToBuffer(const char *hostname, char *buffer, size_t len)
{
	IPAddress remote_ip;
	if (WiFi.hostByName(hostname, remote_ip))
	{
		snprintf(buffer, len, "%d.%d.%d.%d", remote_ip[0], remote_ip[1], remote_ip[2], remote_ip[3]);
	}
	else
	{
		strncpy(buffer, "0.0.0.0", len);
	}
}

// ================================================================
//   MAINTAIN WIFI CONNECTION AND INIT MQTT ON FIRST CONNECT
// ================================================================
void maintainConnections()
{
	static unsigned long lastWifiAttempt = 0;
	unsigned long now = millis();

	// --- WiFi handling (unchanged) ---
	if (WiFi.status() != WL_CONNECTED)
	{
		if (now - lastWifiAttempt > 20000)
		{
			lastWifiAttempt = now;
			WiFi.disconnect();
			WiFi.begin(ssid, password);
		}
		return;
	}

	// --- First time WiFi connected: resolve IP and start MQTT ---
	if (!mqttInitialized)
	{
		if (serverIP[0] == '0' || strcmp(serverIP, "0.0.0.0") == 0)
		{
			resolveHostToBuffer(serverHostName, serverIP, sizeof(serverIP));
		}

		// Configure the MQTT client
		mqttClient.setURL(serverIP, 8883);		// mqtts://IP:8883
		mqttClient.setMqttClientName(hostname); // Client ID
		mqttClient.setKeepAlive(10);			// 10 seconds
		mqttClient.setMaxPacketSize(512);		// Match our chunk size

		// Set certificates if provided (mTLS)
		if (ca_cert != nullptr)
			mqttClient.setCaCert(ca_cert);
		if (client_cert != nullptr)
			mqttClient.setClientCert(client_cert);
		if (client_key != nullptr)
			mqttClient.setKey(client_key);

		// The callback is already set, but re-set to be safe
		mqttClient.setOnMessageCallback(mqttCallback);

		// Start the MQTT client (non‑blocking)
		mqttClient.loopStart();

		mqttInitialized = true;
		forceTimeSync(); // Sync NTP now that we have connectivity
	}

	// The library handles auto‑reconnect, no manual reconnection needed.
}

// ================================================================
//   SERIAL COMMAND PROCESSING (unchanged)
// ================================================================
void processSerialCommands()
{
	static char cmdBuffer[64];
	static size_t bufferIdx = 0;
	while (Serial.available() > 0)
	{
		char c = Serial.read();
		if (c == '\n' || c == '\r')
		{
			if (bufferIdx > 0)
			{
				cmdBuffer[bufferIdx] = '\0';
				if (strcasecmp(cmdBuffer, "relay") == 0)
					setRelayState(!relayState, "Serial");
				else if (strcasecmp(cmdBuffer, "reset") == 0)
				{
					wakeDisplay();
					systemReset();
				}
				else if (strcasecmp(cmdBuffer, "restart") == 0 || strcasecmp(cmdBuffer, "reboot") == 0)
					ESP.restart();
				bufferIdx = 0;
			}
		}
		else
		{
			if (bufferIdx < sizeof(cmdBuffer) - 1)
				cmdBuffer[bufferIdx++] = c;
		}
	}
}