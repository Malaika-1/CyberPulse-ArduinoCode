#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <time.h>
#include <esp_system.h>

#include <Preferences.h>
#include <ArduinoJson.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#include <Firebase_ESP_Client.h>

// PN532
#include <PN532_I2C.h>
#include <PN532.h>

// IRremoteESP8266
#include <IRrecv.h>
#include <IRsend.h>
#include <IRac.h>
#include <IRtext.h>
#include <IRutils.h>

// CC1101 & RMT (Sub-GHz RF)
#include <ELECHOUSE_CC1101_SRC_DRV.h>
#include "esp32-hal-rmt.h"

// OLED Display Libraries
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

#define DEFAULT_WIFI_SSID     "Malaikass iPhone"
#define DEFAULT_WIFI_PASSWORD "malaika122"

#define BLE_DEVICE_NAME  "CyberPulse"
#define SERVICE_UUID     "12345678-1234-1234-1234-1234567890ab"
#define CREDENTIALS_UUID "12345678-1234-1234-1234-1234567890ac"
#define STATUS_UUID      "12345678-1234-1234-1234-1234567890ad"

Preferences preferences;
BLEServer* bleServer = nullptr;
BLECharacteristic* credentialsCharacteristic = nullptr;
BLECharacteristic* statusCharacteristic = nullptr;

volatile bool bleDeviceConnected = false;
volatile bool bleCredentialsReceived = false;

String activeWifiSSID = "";
String activeWifiPassword = "";
String pendingBleSSID = "";
String pendingBlePassword = "";

bool wifiConnecting = false;
unsigned long wifiConnectStartTime = 0;
const unsigned long WIFI_CONNECT_TIMEOUT = 20000;
bool firebaseInitialized = false;

// FIREBASE
#define API_KEY "AIzaSyAyIROU6fInl6Gy_Gpjv9uU6vAz28cnPgY"
#define DATABASE_URL "https://cyberpulse-540e0-default-rtdb.firebaseio.com/"
#define USER_EMAIL "cyberpulsesp@gmail.com"
#define USER_PASSWORD "esp@1234"

// DEVICE
#define DEVICE_ID        "esp32_CP_DEVICE"
#define FIRMWARE_VERSION "CyberPulse"

// PN532 PINS
#define PN532_SDA 21
#define PN532_SCL 22


String anomalyUserId = "";
String activeUserUid = ""; // Set by the app at /devices/<deviceId>/activeUid before any operation.
unsigned long lastActiveUidRefresh = 0;
const unsigned long ACTIVE_UID_REFRESH_INTERVAL = 1000;

PN532_I2C pn532i2c(Wire);
PN532 nfc(pn532i2c);

// IR PINS
const uint16_t IR_RECV_PIN = 14;
const uint16_t IR_SEND_PIN = 4;

// CC1101 RF PINS
#define RF_SCK   18
#define RF_MISO  19
#define RF_MOSI  23
#define RF_CS     5
#define RF_GDO0  27
// =====================================================
// OLED DISPLAY & LOCAL BUTTON PINS
// =====================================================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDR 0x3C

#define BTN_UP_PIN     32
#define BTN_DOWN_PIN   33
#define BTN_SELECT_PIN 25
String activeIRUid = "";

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Preferences localPrefs;
bool oledReady = false;

// =====================================================
// LOCAL SIGNAL STORAGE CONFIG (NVS)
// =====================================================
#define MAX_LOCAL_SLOTS 10

struct LocalSignalSlot {
  bool used;
  uint8_t id;          // 1..10
  String protocol;     // "IR", "RF", "RFID"
  String subType;      // IR: "simple"/"raw", RF: "decoded"/"raw", RFID: "ISO14443A"
  String protoName;    // e.g. "NEC", "EV1527", "PT2262", "RAW"
  String label;        // Display name on OLED
  String payload;      // Hex value, tri-state, UID, or comma-separated raw timings
  uint16_t bits;       // Bit length (IR / RF)
  uint32_t freqHz;     // Carrier frequency in Hz (38000 for IR, 433920000/315000000 for RF)
  uint16_t te;         // RF pulse width element (us)
};

LocalSignalSlot localSlots[MAX_LOCAL_SLOTS];

// =====================================================
// MENU & LOCAL CAPTURE STATE MACHINE
// =====================================================
enum LocalMenuState {
  MENU_MAIN,
  MENU_CAPTURE_TYPE,
  MENU_WAITING_CAPTURE,
  MENU_SAVED_LIST,
  MENU_CONFIRM_CLEAR,
  MENU_STATUS_MSG
};

LocalMenuState menuState = MENU_MAIN;
int cursorIdx = 0;
int captureProtocolIdx = 0; // 0 = IR, 1 = RF, 2 = RFID
String statusLine1 = "";
String statusLine2 = "";
unsigned long statusShowUntil = 0;
unsigned long lastOledRender = 0;

bool localCaptureActive = false;
unsigned long localCaptureStart = 0;
const unsigned long LOCAL_CAPTURE_TIMEOUT_MS = 15000;

// MODULE STATE ENUMS (Must appear before any function definition for Arduino auto-prototyping)
enum PN532Mode { PN532_IDLE, PN532_SCANNING, PN532_EMULATING };
PN532Mode pn532Mode = PN532_IDLE;

enum IRMode { IR_IDLE, IR_CAPTURING, IR_REPLAYING };
IRMode irMode = IR_IDLE;

enum RFMode { RF_IDLE, RF_CAPTURING, RF_TRANSMITTING };
RFMode rfMode = RF_IDLE;


#define MAX_SYMBOLS          256
#define MAX_PULSES           (MAX_SYMBOLS * 2)

struct Pulse {
  uint8_t level;
  uint16_t duration;
};

struct FrameRecord {
  Pulse pulses[MAX_PULSES];
  size_t pulseCount;
  uint32_t totalDuration;
  uint16_t minPulse;
  uint16_t maxPulse;
  float rssi;
  float freqMhz;
  uint32_t freqHz;
  bool hasValidSync;
};

struct VerifiedButton {
  bool valid = false;
  bool captureComplete = false;
  String captureQuality = "incomplete";

  String captureType = "raw";
  String protocol = "UNVERIFIED";
  float frequencyMhz = 315.00;
  uint32_t frequencyHz = 315000000UL;
  String preset = "AM650";

  uint16_t bitLength = 0;
  String encodedValue = "";
  uint16_t repeat = 8;
  uint16_t te = 0;

  float avgRssi = -120.0;
  float peakRssi = -120.0;
  size_t consensusCount = 0;

  int32_t rawTimings[MAX_PULSES];
  uint16_t rawLength = 0;
};
// =====================================================
// BUTTON DEBOUNCE & LONG-PRESS HANDLER
// =====================================================
enum ButtonEvent { BTN_NONE, BTN_SHORT, BTN_LONG };

struct ButtonState {
  uint8_t pin;
  bool lastReading;
  bool stableState;
  unsigned long lastDebounceTime;
  unsigned long pressStartTime;
  unsigned long lastEventTime;
  bool longHandled;
  volatile bool irqTriggered;
};

ButtonState btnUp     = { BTN_UP_PIN,     HIGH, HIGH, 0, 0, 0, false, false };
ButtonState btnDown   = { BTN_DOWN_PIN,   HIGH, HIGH, 0, 0, 0, false, false };
ButtonState btnSelect = { BTN_SELECT_PIN, HIGH, HIGH, 0, 0, 0, false, false };

const unsigned long DEBOUNCE_MS = 25;
const unsigned long LONG_PRESS_MS = 650;
const unsigned long CLICK_COOLDOWN_MS = 110;
unsigned long lastButtonActivityMs = 0;

void IRAM_ATTR isrBtnUp()     { btnUp.irqTriggered = true; }
void IRAM_ATTR isrBtnDown()   { btnDown.irqTriggered = true; }
void IRAM_ATTR isrBtnSelect() { btnSelect.irqTriggered = true; }

ButtonEvent pollButton(ButtonState &b) {
  unsigned long now = millis();
  bool reading = digitalRead(b.pin);
  ButtonEvent ev = BTN_NONE;

  if (b.irqTriggered) {
    b.irqTriggered = false;
    b.lastDebounceTime = now;
  }

  if (reading != b.lastReading) {
    b.lastDebounceTime = now;
  }
  b.lastReading = reading;

  if ((now - b.lastDebounceTime) > DEBOUNCE_MS) {
    if (reading != b.stableState) {
      b.stableState = reading;
      if (b.stableState == LOW) {
        b.pressStartTime = now;
        b.longHandled = false;
        lastButtonActivityMs = now;
      } else {
        if (!b.longHandled && (now - b.lastEventTime) > CLICK_COOLDOWN_MS) {
          ev = BTN_SHORT;
          b.lastEventTime = now;
          lastButtonActivityMs = now;
        }
      }
    }
    if (b.stableState == LOW && !b.longHandled && (now - b.pressStartTime >= LONG_PRESS_MS)) {
      b.longHandled = true;
      ev = BTN_LONG;
      b.lastEventTime = now;
      lastButtonActivityMs = now;
    }
  }
  return ev;
}

// IR BUFFER
const uint16_t IR_CAPTURE_BUFFER_SIZE = 1024;
const uint8_t IR_CAPTURE_TIMEOUT_MS = 50;

// IR REQUEST DUPLICATE PROTECTION
String lastProcessedIRRequestId = "";

IRrecv irrecv(IR_RECV_PIN, IR_CAPTURE_BUFFER_SIZE, IR_CAPTURE_TIMEOUT_MS, true);
IRsend irsend(IR_SEND_PIN);
decode_results irResults;

String activeIRButtonName = "";

// FIREBASE OBJECTS
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// TIMERS
unsigned long lastCommandCheck = 0;
unsigned long lastHeartbeat = 0;
unsigned long lastWifiCheck = 0;
unsigned long lastIRStatusUpdate = 0;

const unsigned long COMMAND_INTERVAL = 1000;
const unsigned long HEARTBEAT_INTERVAL = 10000;
const unsigned long WIFI_CHECK_INTERVAL = 5000;
const unsigned long IR_STATUS_INTERVAL = 5000;

// RFID ANOMALY
unsigned long lastAnomalyCheck = 0;
const unsigned long ANOMALY_CHECK_INTERVAL = 3000;
const unsigned long ANOMALY_READ_TIMEOUT = 80;
const unsigned long ANOMALY_COOLDOWN = 15000;

String lastAnomalyUid = "";
unsigned long lastAnomalyTime = 0;

// IR ANOMALY
unsigned long lastIRAnomalyTime = 0;
const unsigned long IR_ANOMALY_COOLDOWN = 10000;

// RF ANOMALY
unsigned long lastRFAnomalyCheck = 0;
unsigned long lastRFAnomalyTime = 0;
const unsigned long RF_ANOMALY_CHECK_INTERVAL = 80;   // Sweep channels every 80ms while idle
const unsigned long RF_ANOMALY_COOLDOWN = 15000;
const float RF_ANOMALY_RSSI_THRESHOLD = -55.0;
size_t rfAnomalyChanIdx = 0;
uint8_t rfAnomalyHits = 0;
float rfAnomalyLockedFreq = 0.0f;

// GENERAL STATE
bool firebaseReady = false;
bool pn532Ready = false;
bool cc1101Ready = false;

bool lastScanRequested = false;
String lastControlRequestId = "";


// SCAN STATE
unsigned long scanStartTime = 0;
const unsigned long SCAN_TIMEOUT_MS = 10000;
String activeScanId = "";

// EMULATION STATE
unsigned long emulateStartTime = 0;
const unsigned long EMULATE_TIMEOUT_MS = 15000;
String activeRequestId = "";

String pendingCardId;
String pendingCardName;
String pendingUid;
String pendingCardType;
String pendingModule;
String pendingSource;
int pendingUidLength = 0;


enum CapturedType { CAP_NONE, CAP_SIMPLE, CAP_STATE, CAP_RAW, CAP_DATABASE_PARSED };
CapturedType lastIRType = CAP_NONE;
decode_type_t lastIRProtocol = decode_type_t::UNKNOWN;

uint64_t lastIRSimpleValue = 0;
uint16_t lastIRBits = 0;

uint8_t lastIRState[kStateSizeMax];
uint16_t lastIRStateLength = 0;

uint32_t lastIRRawData[IR_CAPTURE_BUFFER_SIZE];
uint16_t lastIRRawLength = 0;

uint32_t lastIRFrequency = 38;
uint32_t lastIRFrequencyHz = 38000;
uint8_t lastIRDutyCycle = 33;

String lastIRDatabaseProtocol = "";
uint32_t lastIRDatabaseAddress = 0;
uint32_t lastIRDatabaseCommand = 0;
String lastIRDispatchError = "";

unsigned long irCaptureStartTime = 0;
const unsigned long IR_CAPTURE_TIMEOUT = 15000;

String activeIRRequestId = "";
String activeIRApplianceId = "";
String activeIRButtonId = "";
String pendingIRAction = "";
bool irCommandActive = false;

bool isIdentifyingRemote = false;
bool isTestingCandidate = false;
String activeIRTestRequestId = "";



// =====================================================
// SUB-GHZ RF CONFIGURATION & STATE (CC1101 + RMT)
// =====================================================

struct ScanChannel {
  float mhz;
  const char* rangeName;
};

const ScanChannel SCAN_CHANNELS[] = {
 { 315.00, "315MHz_Range" },
  { 433.92, "433MHz_Range" }
};
const size_t NUM_CHANNELS = sizeof(SCAN_CHANNELS) / sizeof(SCAN_CHANNELS[0]);

#define RF_RX_BW             325.0
#define RSSI_LOCK_THRESHOLD  -60.0
#define CHANNEL_DWELL_MS     60

enum ScanMode { SCAN_ALL_RANGES, SCAN_RANGE_315, SCAN_RANGE_433 };
ScanMode currentScanMode = SCAN_ALL_RANGES;

size_t currentChanIdx    = 1;
float currentFreqMhz     = 315.00;
bool frequencyLocked     = false;
bool rfFixedFrequency    = false;
unsigned long lastHopMs  = 0;

#define RMT_TICK_NS          1000
#define RMT_IDLE_US          16000
#define RMT_FILTER_US        100

#define QUEUE_SLOTS          6
#define MAX_FRAMES           24
#define MIN_PULSE_US         100
#define RAW_CHUNK_SIZE       120
#define RF_SILENCE_TIMEOUT   450

struct RFCaptureRequest {
  bool active = false;
  String requestId = "";
  String uid = "user_01";
  String remoteId = "remote_01";
  String buttonId = "button_01";
  String buttonName = "Button";
  uint32_t timeoutMs = 20000;
  uint32_t startedAt = 0;
};

RFCaptureRequest activeRFReq;
String lastProcessedRFCaptureId = "";
String lastProcessedRFTransmitId = "";

rmt_obj_t* rfRmt = nullptr;
portMUX_TYPE rfMux = portMUX_INITIALIZER_UNLOCKED;

struct CallbackSlot {
  uint32_t data[MAX_SYMBOLS];
  size_t length;
};

CallbackSlot rfCallbackQueue[QUEUE_SLOTS];
volatile uint8_t rfQueueHead = 0;
volatile uint8_t rfQueueTail = 0;
volatile uint8_t rfQueueCount = 0;
volatile uint32_t rfDroppedCallbacks = 0;


FrameRecord rfFrames[MAX_FRAMES];
size_t rfFrameCount = 0;
uint32_t rfCaptureNumber = 0;

bool rfLearning = false;
uint32_t rfCaptureStartedAt = 0;
uint32_t rfLastFrameTime = 0;


VerifiedButton savedRFButton;

// =====================================================
// RESET & HEAP DIAGNOSTICS
// =====================================================
void printResetReason() {
  esp_reset_reason_t reason = esp_reset_reason();
  Serial.print("[SYSTEM] Reset reason: ");
  switch (reason) {
    case ESP_RST_POWERON:  Serial.println("POWER ON"); break;
    case ESP_RST_EXT:      Serial.println("EXTERNAL RESET"); break;
    case ESP_RST_SW:       Serial.println("SOFTWARE RESET"); break;
    case ESP_RST_PANIC:    Serial.println("PANIC / CRASH"); break;
    case ESP_RST_INT_WDT:  Serial.println("INTERRUPT WATCHDOG"); break;
    case ESP_RST_TASK_WDT: Serial.println("TASK WATCHDOG"); break;
    case ESP_RST_WDT:      Serial.println("WATCHDOG"); break;
    case ESP_RST_BROWNOUT: Serial.println("BROWNOUT / LOW VOLTAGE"); break;
    default:               Serial.println("UNKNOWN"); break;
  }
  Serial.print("[SYSTEM] Free heap: ");
  Serial.println(ESP.getFreeHeap());
}

void printHeap(const char *where) {
  Serial.print("[HEAP] ");
  Serial.print(where);
  Serial.print(": ");
  Serial.print(ESP.getFreeHeap());
  Serial.println(" bytes");
}

// =====================================================
// FORWARD DECLARATIONS
// =====================================================
void connectWiFi();
void setupFirebase();

void initializePN532();
void initializeIR();
void initializeCC1101();

void setDeviceOnline();
void updateDeviceLastSeen();
void updateIRStatus();

void checkScanCommand();
void startScan();
void clearScanRequest();
void serviceScan();
void uploadScanSuccess(String scanId, uint8_t *uid, uint8_t uidLength);
void uploadScanFailure(String failureStatus);

void checkControlCommand();
void startEmulate();
void serviceEmulate();
void clearEmulateRequest();
bool parseUidString(String uidStr, uint8_t *out);
void uploadControlSuccess(String status);
void uploadControlFailure(String reason);

void checkIRCommand();
void startIRCapture(String requestId, String applianceId, String buttonId, String buttonName);
void uploadIRIdentifyResult(bool success, String reason = "");
String getIRCaptureTypeString();
void startIRTest(String requestId, FirebaseJson &json);
void uploadIRTestResult(String requestId, bool success, String status);
void serviceIRCapture();
void startIRReplay(String requestId, String applianceId, String buttonId);
void serviceIRReplay();
void processIRCapture();
void saveIRCaptureToFirebase();
void loadIRCaptureFromFirebase(String requestId, String applianceId, String buttonId);
bool parseFlipperHex32LE(String hex, uint32_t &value);
bool parseRawTimings(FirebaseJson &json, const String &key, FirebaseJsonData &rawData);
bool sendDatabaseParsedSignal();
bool sendRawTimings32();
void clearIRCapture();
void uploadIRSuccess(String requestId, String applianceId, String buttonId, String status);
void uploadIRFailure(String requestId, String applianceId, String buttonId, String reason);
void printStateHex(uint8_t *state, uint16_t length);

void checkRFIDAnomaly();

void uploadRFIDAnomaly(String uidString, uint8_t uidLength, String cardType);

void checkIRAnomaly();
void uploadIRAnomaly(String protocolName, String captureType, String rawOrValue, uint16_t bits);
void checkRFAnomaly();
void uploadRFAnomaly(float freqMhz, float rssi);

// RF Forward Declarations
void checkRFCommands();
void serviceRFCapture();
void finalizeRFCapture();
void resetRFLearning();
void executeRFTransmit(FirebaseJson &json);
void uploadRFTransmitResult(const String &requestId, bool success, const String &message);
void uploadRFCaptureFailure(const String &requestId, const String &remoteId, const String &buttonId, const String &buttonName, const String &message);

// Local OLED, NVS & Offline Capture/Replay Forward Declarations
void initializeOLED();
void loadAllLocalSlots();
int saveLocalSlot(const LocalSignalSlot &newSlot);
void clearAllLocalSlots();
int countUsedSlots();
void showStatus(const String &line1, const String &line2, unsigned long durationMs = 1500);
void renderOLED();
void serviceLocalUI();
void startLocalHardwareCapture(int protoIdx);
void stopLocalHardwareCapture();
void serviceLocalHardwareCapture();
void replayLocalSlot(const LocalSignalSlot &slot);

void updateBleStatus(String message) {
  Serial.println("[BLE STATUS] " + message);
  if (statusCharacteristic != nullptr) {
    statusCharacteristic->setValue(message.c_str());
    if (bleDeviceConnected) {
      statusCharacteristic->notify();
    }
  }
}

class ProvisioningServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    bleDeviceConnected = true;
    Serial.println("[BLE] Flutter connected!");
    updateBleStatus("BLE connected. Ready for Wi-Fi.");
  }

  void onDisconnect(BLEServer* server) override {
    bleDeviceConnected = false;
    Serial.println("[BLE] Flutter disconnected!");
    BLEDevice::startAdvertising();
  }
};

class ProvisioningCredentialsCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    String payload = characteristic->getValue().c_str();
    StaticJsonDocument<256> doc;
    if (deserializeJson(doc, payload)) {
      updateBleStatus("Invalid Wi-Fi JSON data.");
      return;
    }

    String ssid = doc["ssid"] | "";
    String password = doc["password"] | "";

    if (ssid.isEmpty() || ssid.length() > 32) {
      updateBleStatus("Invalid Wi-Fi name.");
      return;
    }
    if (password.length() > 63) {
      updateBleStatus("Invalid Wi-Fi password length.");
      return;
    }

    pendingBleSSID = ssid;
    pendingBlePassword = password;
    bleCredentialsReceived = true;
    updateBleStatus("Wi-Fi credentials received.");
  }
};

void startBLEProvisioning() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(185);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ProvisioningServerCallbacks());

  BLEService* service = bleServer->createService(SERVICE_UUID);
  credentialsCharacteristic = service->createCharacteristic(
      CREDENTIALS_UUID, BLECharacteristic::PROPERTY_WRITE);
  credentialsCharacteristic->setCallbacks(new ProvisioningCredentialsCallbacks());

  statusCharacteristic = service->createCharacteristic(
      STATUS_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  statusCharacteristic->addDescriptor(new BLE2902());
  statusCharacteristic->setValue("ESP32 ready. Waiting for Flutter.");

  service->start();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] Advertising started as CyberPulse");
}

void beginWiFiConnection(String ssid, String password) {
  activeWifiSSID = ssid;
  activeWifiPassword = password;
  wifiConnecting = true;
  wifiConnectStartTime = millis();

  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), password.c_str());
  updateBleStatus("Connecting to Wi-Fi...");
}

void loadSavedWiFiAndConnect() {
  preferences.begin("cyberpulse", false);
  String savedSsid = preferences.getString("ssid", "");
  String savedPass = preferences.getString("password", "");

  if (savedSsid.isEmpty()) {
    savedSsid = DEFAULT_WIFI_SSID;
    savedPass = DEFAULT_WIFI_PASSWORD;
    Serial.println("[WIFI] Using default Wi-Fi credentials.");
  } else {
    Serial.println("[WIFI] Loaded saved Wi-Fi from NVS: " + savedSsid);
  }
  beginWiFiConnection(savedSsid, savedPass);
}
// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println(" CYBERPULSE ESP32 START");

  printResetReason();
  printHeap("BOOT");

  randomSeed(analogRead(34) + micros());

  // I2C + PN532 FIRST
  Wire.begin(PN532_SDA, PN532_SCL);
  Wire.setClock(100000);
  Serial.println("[I2C] Started at 100 kHz.");
  delay(500);


// Local Buttons, OLED & NVS Storage
  pinMode(BTN_UP_PIN, INPUT_PULLUP);
  pinMode(BTN_DOWN_PIN, INPUT_PULLUP);
  pinMode(BTN_SELECT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BTN_UP_PIN), isrBtnUp, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_DOWN_PIN), isrBtnDown, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_SELECT_PIN), isrBtnSelect, FALLING);

  initializeOLED();
  loadAllLocalSlots();
  renderOLED();


  initializePN532();
   
   if (oledReady) {
  Wire.setClock(400000);
}

  startBLEProvisioning();
  loadSavedWiFiAndConnect();

  // IR
  initializeIR();

  // CC1101 RF
  initializeCC1101();

  // FIREBASE DEVICE STATUS
  if (firebaseReady) {
    setDeviceOnline();
    updateIRStatus();
  }

  printHeap("READY");

  Serial.println();
  Serial.println("          CYBERPULSE READY");
  Serial.println(pn532Ready ? " RFID/NFC : READY" : " RFID/NFC : NOT FOUND");
  Serial.println(" IR       : READY");
  Serial.println(cc1101Ready ? " RF/SubGHz: READY" : " RF/SubGHz: NOT FOUND");
  Serial.println(" Firebase : READY/WAITING");
  Serial.println();
}


// =====================================================
// SINGLE-ACTIVE-USER WORKSPACE ROUTING
// The Flutter app must write the signed-in Firebase Auth UID to
// /devices/<deviceId>/activeUid before sending any command.
// =====================================================
void refreshActiveUserUid() {
  if (!Firebase.ready()) return;
  // Keep the operation owner fixed until the current hardware operation ends.
  if (pn532Mode != PN532_IDLE || irMode != IR_IDLE || rfMode != RF_IDLE) return;
  if (millis() - lastActiveUidRefresh < ACTIVE_UID_REFRESH_INTERVAL) return;
  lastActiveUidRefresh = millis();

  String path = String("/devices/") + DEVICE_ID + "/activeUid";
  String nextUid = "";

  if (Firebase.RTDB.getString(&fbdo, path.c_str())) {
    nextUid = fbdo.stringData();
    nextUid.trim();
  } else {
    String err = fbdo.errorReason();
    if (err == "path not exist") {
      nextUid = "";
    } else {
      Serial.print("[SESSION] activeUid read failed: ");
      Serial.println(err);
      return;
    }
  }

  if (nextUid != activeUserUid) {
    Serial.println("[SESSION] Active app user changed.");
    activeUserUid = nextUid;
    activeIRUid = nextUid;
    anomalyUserId = nextUid;
    Serial.print("[SESSION] activeUserUid: ");
    Serial.println(activeUserUid.length() > 0 ? activeUserUid : "<EMPTY>");
    lastProcessedIRRequestId = "";
    lastProcessedRFCaptureId = "";
    lastProcessedRFTransmitId = "";
    lastControlRequestId = "";
    lastScanRequested = false;
  }
}

String userDevicePath(const String &module, const String &suffix) {
  if (activeUserUid.length() == 0) return "";
  return "/users/" + activeUserUid + "/" + module + "/" DEVICE_ID + "/" + suffix;
}

String userIRPath(const String &suffix) {
  if (activeUserUid.length() == 0) return "";
  return "/users/" + activeUserUid + "/ir/" DEVICE_ID + "/" + suffix;
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  bool uiIdleForBackground = (menuState == MENU_MAIN &&
                              !localCaptureActive &&
                              (millis() - lastButtonActivityMs >= 2500));

  // 1. Handle new Wi-Fi credentials sent from Flutter over BLE
  if (bleCredentialsReceived) {
    bleCredentialsReceived = false;
    preferences.putString("ssid", pendingBleSSID);
    preferences.putString("password", pendingBlePassword);
    Serial.println("[NVS] Saved new Wi-Fi credentials: " + pendingBleSSID);

    firebaseReady = false;
    firebaseInitialized = false;
    beginWiFiConnection(pendingBleSSID, pendingBlePassword);
  }

  // 2. Monitor active Wi-Fi connection attempt
  if (wifiConnecting) {
    if (WiFi.status() == WL_CONNECTED) {
      wifiConnecting = false;
      Serial.println("[WIFI] Connected! IP: " + WiFi.localIP().toString());
      updateBleStatus("Wi-Fi connected: " + WiFi.SSID());

      if (!firebaseInitialized) {
        delay(300);
        BLEDevice::deinit(true);
        Serial.println("[BLE] Provisioning complete, BLE stopped to free heap for Firebase.");

        configTime(5 * 3600, 0, "pool.ntp.org", "time.nist.gov");
        setupFirebase();
        firebaseInitialized = true;
        if (firebaseReady) {
          setDeviceOnline();
          updateIRStatus();
        }
      }
    } else if (millis() - wifiConnectStartTime > WIFI_CONNECT_TIMEOUT) {
      wifiConnecting = false;
      Serial.println("[WIFI] Connection timeout.");
      updateBleStatus("Wi-Fi connection failed. Check credentials.");
    }
  }

  // 3. Reconnect if Wi-Fi drops while UI is idle
  if (!wifiConnecting && WiFi.status() != WL_CONNECTED &&
      uiIdleForBackground &&
      millis() - lastWifiCheck >= WIFI_CHECK_INTERVAL) {
    lastWifiCheck = millis();
    firebaseReady = false;
    beginWiFiConnection(activeWifiSSID, activeWifiPassword);
  }

  // FIREBASE SYNC (only when idle on main menu and not mid-capture)
  firebaseReady = Firebase.ready();
  if (firebaseReady && uiIdleForBackground) {
    refreshActiveUserUid();

    if (millis() - lastHeartbeat >= HEARTBEAT_INTERVAL) {
      lastHeartbeat = millis();
      updateDeviceLastSeen();
    }

    if (millis() - lastIRStatusUpdate >= IR_STATUS_INTERVAL) {
      lastIRStatusUpdate = millis();
      updateIRStatus();
    }

    // Rotate 1 command check per COMMAND_INTERVAL tick so loop() stays responsive
    if (pn532Mode == PN532_IDLE &&
        irMode == IR_IDLE &&
        rfMode == RF_IDLE &&
        millis() - lastCommandCheck >= COMMAND_INTERVAL) {
      lastCommandCheck = millis();
      static uint8_t cmdSlot = 0;

      switch (cmdSlot % 4) {
        case 0: checkScanCommand();    break;
        case 1: checkControlCommand(); break;
        case 2: checkIRCommand();      break;
        case 3: checkRFCommands();     break;
      }
      cmdSlot++;
    }
  }

  // PASSIVE ANOMALY DETECTION (only when UI is idle and all modules are IDLE)
  if (firebaseReady &&
      uiIdleForBackground &&
      pn532Mode == PN532_IDLE &&
      irMode == IR_IDLE &&
      rfMode == RF_IDLE) {
    if (pn532Ready && millis() - lastAnomalyCheck >= ANOMALY_CHECK_INTERVAL) {
      lastAnomalyCheck = millis();
      checkRFIDAnomaly();
    }

    checkIRAnomaly();

    if (cc1101Ready && millis() - lastRFAnomalyCheck >= 250) {
      lastRFAnomalyCheck = millis();
      checkRFAnomaly();
    }
  }

  // RFID STATE MACHINE
  switch (pn532Mode) {
    case PN532_SCANNING:
      serviceScan();
      break;
    case PN532_EMULATING:
      serviceEmulate();
      break;
    case PN532_IDLE:
    default:
      break;
  }

  // IR STATE MACHINE
  switch (irMode) {
    case IR_CAPTURING:
      serviceIRCapture();
      break;
    case IR_REPLAYING:
      serviceIRReplay();
      break;
    case IR_IDLE:
    default:
      break;
  }

  // RF STATE MACHINE
  if (rfMode == RF_CAPTURING) {
    serviceRFCapture();
  }

  // SINGLE LOCAL OLED & BUTTON UI PASS
  if (pn532Mode == PN532_IDLE && irMode == IR_IDLE && rfMode != RF_TRANSMITTING) {
    serviceLocalUI();
  }

  delay(2);
}


String getAnomalyPath(const String &eventId) {
  if (activeUserUid.length() == 0) return "";
  return "/users/" + activeUserUid + "/anomalies/" + eventId;
}


// =====================================================
// PN532 MODE SWITCH & RESET
// =====================================================
bool switchPN532Mode(PN532Mode newMode) {
  Serial.print("[PN532] Mode: ");
  Serial.print((int)pn532Mode);
  Serial.print(" -> ");
  Serial.println((int)newMode);

  if (!pn532Ready) {
    Serial.println("[PN532] Not ready.");
    return false;
  }

  if (pn532Mode == newMode) {
    return true;
  }

  if (newMode == PN532_IDLE || newMode == PN532_SCANNING) {
    Serial.println("[PN532] Configuring normal reader mode...");
    nfc.SAMConfig();
    delay(20);
  }

  if (newMode == PN532_EMULATING) {
    Serial.println("[PN532] Preparing target/emulation mode...");
    delay(20);
  }

  pn532Mode = newMode;

  Serial.print("[PN532] New mode: ");
  if (pn532Mode == PN532_IDLE) {
    Serial.println("IDLE");
  } else if (pn532Mode == PN532_SCANNING) {
    Serial.println("SCANNING");
  } else {
    Serial.println("EMULATING");
  }

  return true;
}

void resetPN532() {
  Serial.println("[PN532] Reinitializing...");
  pn532Ready = false;
  delay(50);
  nfc.begin();
  delay(50);

  uint32_t versiondata = nfc.getFirmwareVersion();
  if (!versiondata) {
    Serial.println("[PN532] Reinitialization failed.");
    pn532Ready = false;
    return;
  }

  Serial.print("[PN532] Firmware: ");
  Serial.print((versiondata >> 24) & 0xFF);
  Serial.print(".");
  Serial.println((versiondata >> 16) & 0xFF);

  nfc.SAMConfig();
  delay(50);
  pn532Ready = true;
  pn532Mode = PN532_IDLE;
  Serial.println("[PN532] Reinitialization successful.");
}


void setupFirebase() {
  Serial.println();
  Serial.println("[FIREBASE] Initializing...");
  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = USER_EMAIL;
  auth.user.password = USER_PASSWORD;

  printHeap("BEFORE FIREBASE.BEGIN");
  fbdo.setResponseSize(16384);
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  unsigned long startTime = millis();
  while (!Firebase.ready() && millis() - startTime < 10000) {
    delay(100);
    if ((millis() - startTime) % 1000 < 120) {
      Serial.print("[FIREBASE] Waiting... ");
      Serial.print((millis() - startTime) / 1000);
      Serial.println(" sec");
    }
  }

  if (Firebase.ready()) {
    firebaseReady = true;
    Serial.println("[FIREBASE] Ready.");
  } else {
    firebaseReady = false;
    Serial.println("[FIREBASE] Not ready at boot.");
    Serial.println("[FIREBASE] Device will continue.");
  }

  printHeap("FIREBASE");
}

// =====================================================
// PN532 & IR INITIALIZATION
// =====================================================
void initializePN532() {
  Serial.println();
  Serial.println("[PN532] Initializing...");
  nfc.begin();
  delay(50);

  uint32_t versiondata = nfc.getFirmwareVersion();
  if (!versiondata) {
    Serial.println("[PN532] PN532 not detected.");
    pn532Ready = false;
    return;
  }

  Serial.println("[PN532] PN532 detected.");
  Serial.print("[PN532] Firmware: ");
  Serial.print((versiondata >> 24) & 0xFF);
  Serial.print(".");
  Serial.println((versiondata >> 16) & 0xFF);

  nfc.SAMConfig();
  delay(50);
  pn532Ready = true;
  pn532Mode = PN532_IDLE;
  Serial.println("[PN532] Ready.");
  printHeap("PN532");
}

void initializeIR() {
  Serial.println();
  Serial.println("[IR] Initializing...");
  irrecv.setUnknownThreshold(12);
  irrecv.enableIRIn();
  delay(10);
  irsend.begin();
  irMode = IR_IDLE;

  Serial.print("[IR] Receiver GPIO: ");
  Serial.println(IR_RECV_PIN);
  Serial.print("[IR] Transmitter GPIO: ");
  Serial.println(IR_SEND_PIN);
  Serial.println("[IR] Ready.");
  printHeap("IR");
}

// =====================================================
// TIME & STATUS HELPERS
// =====================================================
unsigned long getUnixTime() {
  time_t now;
  time(&now);
  if (now < 100000) {
    return millis() / 1000;
  }
  return (unsigned long)now;
}

String getPN532ModeString() {
  if (pn532Mode == PN532_SCANNING) return "scanning";
  if (pn532Mode == PN532_EMULATING) return "emulating";
  return "idle";
}

String getIRModeString() {
  if (irMode == IR_CAPTURING) return "capturing";
  if (irMode == IR_REPLAYING) return "replaying";
  return "idle";
}

String getRFModeString() {
  if (rfMode == RF_CAPTURING) return "capturing";
  if (rfMode == RF_TRANSMITTING) return "transmitting";
  return "idle";
}
void setDeviceOnline() {
  if (!Firebase.ready()) return;

  FirebaseJson json;
  json.set("deviceId", DEVICE_ID);
  json.set("status", "online");
  json.set("deviceType", "ESP32");
  json.set("module", "RFID/NFC + IR + RF");
  json.set("connection", "WiFi");
  json.set("firmware", FIRMWARE_VERSION);
  json.set("lastSeen", getUnixTime());
  json.set("activeUid", activeUserUid);
  json.set("pn532Mode", getPN532ModeString());
  json.set("pn532Ready", pn532Ready);
  json.set("irMode", getIRModeString());
  json.set("irReady", true);
  json.set("irReceiverPin", IR_RECV_PIN);
  json.set("irTransmitterPin", IR_SEND_PIN);
  json.set("rfMode", getRFModeString());
  json.set("rfReady", cc1101Ready);

  String path = String("/devices/") + DEVICE_ID;
  if (Firebase.RTDB.updateNode(&fbdo, path.c_str(), &json)) {
    Serial.println("[DEVICE] ONLINE");
  } else {
    Serial.print("[DEVICE] Status error: ");
    Serial.println(fbdo.errorReason());
  }
}

void updateDeviceLastSeen() {
  if (!Firebase.ready()) return;

  FirebaseJson json;
  json.set("lastSeen", getUnixTime());
  json.set("status", "online");
  json.set("activeUid", activeUserUid);
  json.set("pn532Mode", getPN532ModeString());
  json.set("pn532Ready", pn532Ready);
  json.set("irMode", getIRModeString());
  json.set("irReady", true);
  json.set("rfMode", getRFModeString());
  json.set("rfReady", cc1101Ready);

  String path = String("/devices/") + DEVICE_ID;
  Firebase.RTDB.updateNode(&fbdo, path.c_str(), &json);
}

void updateIRStatus() {
  if (!Firebase.ready()) return;

  FirebaseJson json;
  json.set("deviceId", DEVICE_ID);
  json.set("module", "IR");
  json.set("status", "online");
  json.set("mode", getIRModeString());
  json.set("receiverPin", IR_RECV_PIN);
  json.set("transmitterPin", IR_SEND_PIN);
  json.set("receiverEnabled", irMode == IR_CAPTURING);
  json.set("captureAvailable", lastIRType != CAP_NONE);
  json.set("updatedAt", getUnixTime());

  Firebase.RTDB.setJSON(&fbdo, "/ir/" DEVICE_ID "/status", &json);
}

// =====================================================
// RFID SCAN COMMANDS
// =====================================================
void checkScanCommand() {
  if (activeUserUid.length() == 0) return;
  String commandPath = userDevicePath("rfid", "scanRequested");
  if (commandPath.length() == 0 || !Firebase.RTDB.getBool(&fbdo, commandPath.c_str())) {
    return;
  }

  bool requested = fbdo.boolData();
  if (requested && !lastScanRequested) {
    Serial.println();
    Serial.println("[COMMAND] RFID/NFC scan requested.");
    lastScanRequested = true;
    startScan();
  }

  if (!requested) {
    lastScanRequested = false;
  }
}

void startScan() {
  if (!pn532Ready) {
    Serial.println("[RFID] PN532 unavailable.");
    uploadScanFailure("PN532 not detected");
    clearScanRequest();
    return;
  }

  if (!switchPN532Mode(PN532_SCANNING)) {
    uploadScanFailure("pn532_mode_switch_failed");
    clearScanRequest();
    return;
  }

  activeScanId = "scan_" + String(millis()) + "_" + String(random(1000, 9999));
  scanStartTime = millis();

  Serial.print("[RFID] Scan ID: ");
  Serial.println(activeScanId);
  Serial.println("[RFID] Waiting for RFID/NFC card...");
}

void clearScanRequest() {
  if (!Firebase.ready()) return;
  String path = userDevicePath("rfid", "scanRequested");
  if (path.length()) Firebase.RTDB.setBool(&fbdo, path.c_str(), false);
  lastScanRequested = false;
}

void serviceScan() {
  uint8_t uid[10];
  uint8_t uidLength = 0;

  bool success = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &uidLength, 100);
  if (success) {
    Serial.println("[RFID] CARD DETECTED!");
    uploadScanSuccess(activeScanId, uid, uidLength);
    clearScanRequest();
    switchPN532Mode(PN532_IDLE);
    return;
  }

  if (millis() - scanStartTime >= SCAN_TIMEOUT_MS) {
    Serial.println("[RFID] Scan timeout.");
    uploadScanFailure("timeout");
    clearScanRequest();
    switchPN532Mode(PN532_IDLE);
  }
}

String uidToString(uint8_t *uid, uint8_t uidLength) {
  String uidString = "";
  uidString.reserve(uidLength * 3);
  for (uint8_t i = 0; i < uidLength; i++) {
    if (uid[i] < 0x10) uidString += "0";
    uidString += String(uid[i], HEX);
    if (i < uidLength - 1) uidString += " ";
  }
  uidString.toUpperCase();
  return uidString;
}

String getCardType(uint8_t *uid, uint8_t uidLength) {
  if (uidLength == 4) return "MIFARE Classic / ISO14443A";
  if (uidLength == 7) return "7-byte ISO14443A";
  if (uidLength == 10) return "10-byte ISO14443A";
  return "ISO14443A";
}

void uploadScanSuccess(String scanId, uint8_t *uid, uint8_t uidLength) {
  String uidString = uidToString(uid, uidLength);
  String cardType = getCardType(uid, uidLength);

  FirebaseJson json;
  json.set("success", true);
  json.set("status", "card_detected");
  json.set("scanId", scanId);
  json.set("uid", uidString);
  json.set("uidLength", uidLength);
  json.set("type", cardType);
  json.set("source", "PN532");
  json.set("module", "RFID/NFC");
  json.set("scannedAt", getUnixTime());
  json.set("deviceId", DEVICE_ID);

  if (Firebase.RTDB.setJSON(&fbdo, userDevicePath("rfid", "scanResult").c_str(), &json)) {
    Serial.println("[FIREBASE] Scan result uploaded.");
    Serial.print("[RFID] UID: "); Serial.println(uidString);
    Serial.print("[RFID] Type: "); Serial.println(cardType);
  } else {
    Serial.print("[FIREBASE] Scan upload failed: ");
    Serial.println(fbdo.errorReason());
  }
}

void uploadScanFailure(String failureStatus) {
  String scanId = "scan_" + String(millis()) + "_" + String(random(1000, 9999));

  FirebaseJson json;
  json.set("success", false);
  json.set("status", failureStatus);
  json.set("scanId", scanId);
  json.set("module", "RFID/NFC");
  json.set("source", "PN532");
  json.set("deviceId", DEVICE_ID);
  json.set("scannedAt", getUnixTime());

  if (Firebase.RTDB.setJSON(&fbdo, userDevicePath("rfid", "scanResult").c_str(), &json)) {
    Serial.print("[FIREBASE] Scan failure uploaded: ");
    Serial.println(failureStatus);
  } else {
    Serial.print("[FIREBASE] Failure upload error: ");
    Serial.println(fbdo.errorReason());
  }
}


// =====================================================
// RFID ANOMALY DETECTION
// =====================================================
void checkRFIDAnomaly() {
  if (!pn532Ready) return;

  uint8_t uid[10];
  uint8_t uidLength = 0;

  bool detected = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &uidLength, ANOMALY_READ_TIMEOUT);
  if (!detected) return;

  String currentUid = uidToString(uid, uidLength);
  Serial.println();
  Serial.println("[ANOMALY] Unexpected RFID/NFC activity detected!");
  Serial.print("[ANOMALY] UID: ");
  Serial.println(currentUid);

  bool sameUid = (currentUid == lastAnomalyUid);
  bool cooldownActive = (millis() - lastAnomalyTime < ANOMALY_COOLDOWN);

  if (sameUid && cooldownActive) {
    Serial.println("[ANOMALY] Duplicate ignored - cooldown active.");
    return;
  }

  lastAnomalyUid = currentUid;
  lastAnomalyTime = millis();

  String cardType = getCardType(uid, uidLength);
  uploadRFIDAnomaly(currentUid, uidLength, cardType);
}

void uploadRFIDAnomaly(String uidString, uint8_t uidLength, String cardType) {
  if (!Firebase.ready()) {
    Serial.println("[ANOMALY] Firebase unavailable.");
    return;
  }

  String eventId = "rfid_" + String(getUnixTime()) + "_" + String(random(1000, 9999));

  FirebaseJson json;
  json.set("eventId", eventId);
  json.set("type", "rfid_unexpected_activity");
  json.set("module", "RFID/NFC");
  json.set("deviceId", DEVICE_ID);
  json.set("severity", "medium");
  json.set("description", "Unexpected RFID/NFC tag presence detected while no user-initiated scan was active.");
  json.set("detectionMode", "active_presence_check");
  json.set("uid", uidString);
  json.set("uidLength", uidLength);
  json.set("cardType", cardType);
  json.set("source", "PN532");
  json.set("frequency", "13.56 MHz");
  json.set("timestamp", getUnixTime());
  json.set("acknowledged", false);
  json.set("requiresInvestigation", true);
  json.set("limitation", "PN532 active presence detection cannot by itself confirm an RFID/NFC skimmer or external reader.");

  String path = getAnomalyPath(eventId);
  if (path.length() == 0) return;

  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json)) {
    Serial.println("[ANOMALY] Event uploaded successfully.");
    Serial.print("[ANOMALY] Path: ");
    Serial.println(path);
    Serial.print("[ANOMALY] Event ID: ");
    Serial.println(eventId);
  } else {
    Serial.print("[ANOMALY] Upload failed: ");
    Serial.println(fbdo.errorReason());
  }
}
// =====================================================
// IR PASSIVE ANOMALY DETECTION
// =====================================================
void checkIRAnomaly() {
  if (!irrecv.decode(&irResults)) return;

  bool isKnownProtocol = (irResults.decode_type != decode_type_t::UNKNOWN &&
                          irResults.decode_type != decode_type_t::UNUSED);

  // Ignore repeat frames, EMI glitches, and short RF crosstalk bursts
  if (irResults.repeat || (!isKnownProtocol && irResults.rawlen < 24)) {
    irrecv.resume();
    return;
  }

  String protocolName = typeToString(irResults.decode_type, false);
  String captureType = "raw";
  String payload = "";
  uint16_t bits = irResults.bits;

  if (hasACState(irResults.decode_type)) {
    captureType = "state";
    uint16_t len = min((uint16_t)(irResults.bits / 8), (uint16_t)16);
    for (uint16_t i = 0; i < len; i++) {
      if (irResults.state[i] < 0x10) payload += "0";
      payload += String(irResults.state[i], HEX);
    }
    payload.toUpperCase();
  } else if (isKnownProtocol) {
    captureType = "simple";
    payload = uint64ToHex(irResults.value);
  } else {
    captureType = "raw";
    payload = "raw_len_" + String(irResults.rawlen - 1);
  }

  irrecv.resume();

  if (millis() - lastIRAnomalyTime < IR_ANOMALY_COOLDOWN) {
    return;
  }
  lastIRAnomalyTime = millis();

  Serial.println();
  Serial.println("[ANOMALY] Unexpected IR transmission detected!");
  Serial.print("[ANOMALY] Protocol: "); Serial.println(protocolName);

  uploadIRAnomaly(protocolName, captureType, payload, bits);
}

void uploadIRAnomaly(String protocolName, String captureType, String rawOrValue, uint16_t bits) {
  if (!Firebase.ready()) return;

  String eventId = "ir_" + String(getUnixTime()) + "_" + String(random(1000, 9999));

  FirebaseJson json;
  json.set("eventId", eventId);
  json.set("type", "ir_unexpected_signal");
  json.set("module", "IR");
  json.set("deviceId", DEVICE_ID);
  json.set("severity", "medium");
  json.set("description", "Unexpected infrared remote signal detected while no IR capture or replay was active.");
  json.set("protocol", protocolName);
  json.set("captureType", captureType);
  json.set("value", rawOrValue);
  json.set("bits", bits);
  json.set("source", "IR_RECEIVER");
  json.set("frequency", "38 kHz");
  json.set("timestamp", getUnixTime());
  json.set("acknowledged", false);
  json.set("requiresInvestigation", true);

  String path = getAnomalyPath(eventId);
  if (path.length() == 0) return;

  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json)) {
    Serial.print("[ANOMALY] IR event uploaded: ");
    Serial.println(eventId);
  }
}

// =====================================================
// RFID EMULATION COMMANDS
// =====================================================
void checkControlCommand() {
  if (activeUserUid.length() == 0) return;
  String commandPath = userDevicePath("rfid", "emulateRequested");
  if (commandPath.length() == 0 || !Firebase.RTDB.getJSON(&fbdo, commandPath.c_str())) {
    return;
  }

  FirebaseJson &json = fbdo.jsonObject();
  FirebaseJsonData requestedData, requestIdData, cardIdData, cardNameData;
  FirebaseJsonData uidData, uidLengthData, typeData, moduleData, sourceData;

  json.get(requestedData, "requested");
  json.get(requestIdData, "requestId");
  json.get(cardIdData, "cardId");
  json.get(cardNameData, "cardName");
  json.get(uidData, "uid");
  json.get(uidLengthData, "uidLength");
  json.get(typeData, "type");
  json.get(moduleData, "module");
  json.get(sourceData, "source");

  bool requested = requestedData.success && requestedData.boolValue;
  if (!requested) return;

  String requestId = requestIdData.success ? requestIdData.stringValue : "";
  if (requestId.length() == 0) {
    Serial.println("[CONTROL] Missing requestId.");
    String path = userDevicePath("rfid", "emulateRequested/requested");
    if (path.length()) Firebase.RTDB.setBool(&fbdo, path.c_str(), false);
    return;
  }

  if (requestId == lastControlRequestId) return;
  lastControlRequestId = requestId;

  pendingCardId = cardIdData.success ? cardIdData.stringValue : "";
  pendingCardName = cardNameData.success ? cardNameData.stringValue : "Saved RFID/NFC card";
  pendingUid = uidData.success ? uidData.stringValue : "";
  pendingUidLength = uidLengthData.success ? uidLengthData.intValue : 0;
  pendingCardType = typeData.success ? typeData.stringValue : "Unknown";
  pendingModule = moduleData.success ? moduleData.stringValue : "RFID/NFC";
  pendingSource = sourceData.success ? sourceData.stringValue : "PN532";
  activeRequestId = requestId;

  Serial.println();
  Serial.println("[CONTROL] RFID/NFC emulation requested.");
  Serial.print("[CONTROL] Request ID: "); Serial.println(activeRequestId);
  Serial.print("[CONTROL] UID: "); Serial.println(pendingUid);

  startEmulate();
}

void startEmulate() {
  if (!pn532Ready) {
    Serial.println("[EMULATE] PN532 unavailable.");
    uploadControlFailure("PN532 not detected");
    clearEmulateRequest();
    return;
  }

  if (pendingUidLength < 4 || pendingUid.length() == 0) {
    Serial.println("[EMULATE] Invalid UID.");
    uploadControlFailure("invalid_uid");
    clearEmulateRequest();
    return;
  }

  if (pendingUidLength != 4) {
    Serial.println("[EMULATE] This UID-level demo currently supports 4-byte UIDs.");
    uploadControlFailure("only_4_byte_uid_supported");
    clearEmulateRequest();
    return;
  }

  if (!switchPN532Mode(PN532_EMULATING)) {
    uploadControlFailure("pn532_mode_switch_failed");
    clearEmulateRequest();
    return;
  }

  emulateStartTime = millis();
  Serial.print("[EMULATE] Target UID: "); Serial.println(pendingUid);
  Serial.println("[EMULATE] Waiting for reader interrogation...");
}

void serviceEmulate() {
  uint8_t targetUid[4] = { 0, 0, 0, 0 };
  if (!parseUidString(pendingUid, targetUid)) {
    uploadControlFailure("uid_parse_failed");
    clearEmulateRequest();
    switchPN532Mode(PN532_IDLE);
    return;
  }

  uint8_t command[] = {
    0x8C,
    0x04, 0x00, 0x08, 0x00,
    targetUid[0], targetUid[1], targetUid[2],
    0x60,
    0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00
  };

  int32_t result = nfc.tgInitAsTarget(command, sizeof(command), 200);
  if (result >= 0) {
    Serial.println("[EMULATE] Reader interrogation received.");
    uploadControlSuccess("emulated_uid_presented");
    clearEmulateRequest();
    switchPN532Mode(PN532_IDLE);
    return;
  }

  if (millis() - emulateStartTime >= EMULATE_TIMEOUT_MS) {
    Serial.println("[EMULATE] Timeout - no reader interrogation.");
    uploadControlFailure("timeout_no_reader");
    clearEmulateRequest();
    switchPN532Mode(PN532_IDLE);
  }
}

void clearEmulateRequest() {
  if (!Firebase.ready()) return;
  String path = userDevicePath("rfid", "emulateRequested/requested");
  if (path.length()) Firebase.RTDB.setBool(&fbdo, path.c_str(), false);
}

bool parseUidString(String uidStr, uint8_t *out) {
  uidStr.trim();
  String compactUid = "";
  compactUid.reserve(uidStr.length());

  for (unsigned int i = 0; i < uidStr.length(); i++) {
    char c = uidStr[i];
    if (c != ' ' && c != ':' && c != '-') {
      compactUid += c;
    }
  }
  compactUid.toUpperCase();
  if (compactUid.length() != 8) return false;

  for (int i = 0; i < 4; i++) {
    String byteStr = compactUid.substring(i * 2, i * 2 + 2);
    char *endPtr;
    long value = strtol(byteStr.c_str(), &endPtr, 16);
    if (*endPtr != '\0' || value < 0 || value > 255) return false;
    out[i] = (uint8_t)value;
  }
  return true;
}

void uploadControlSuccess(String status) {
  if (!Firebase.ready()) return;

  FirebaseJson result;
  result.set("success", true);
  result.set("status", status);
  result.set("message", "RFID/NFC UID-level emulation completed. Encrypted sector data was not replicated.");
  result.set("requestId", activeRequestId);
  result.set("cardId", pendingCardId);
  result.set("cardName", pendingCardName);
  result.set("uid", pendingUid);
  result.set("uidLength", pendingUidLength);
  result.set("type", pendingCardType);
  result.set("module", pendingModule);
  result.set("source", pendingSource);
  result.set("deviceId", DEVICE_ID);
  result.set("completedAt", getUnixTime());

  if (Firebase.RTDB.setJSON(&fbdo, userDevicePath("rfid", "controlResult").c_str(), &result)) {
    Serial.println("[CONTROL] Success result uploaded.");
  } else {
    Serial.print("[CONTROL] Result upload failed: ");
    Serial.println(fbdo.errorReason());
  }
}

void uploadControlFailure(String reason) {
  if (!Firebase.ready()) return;

  FirebaseJson result;
  result.set("success", false);
  result.set("status", reason);
  result.set("requestId", activeRequestId);
  result.set("cardId", pendingCardId);
  result.set("cardName", pendingCardName);
  result.set("uid", pendingUid);
  result.set("uidLength", pendingUidLength);
  result.set("module", pendingModule);
  result.set("source", pendingSource);
  result.set("deviceId", DEVICE_ID);
  result.set("completedAt", getUnixTime());

  Firebase.RTDB.setJSON(&fbdo, userDevicePath("rfid", "controlResult").c_str(), &result);
  Serial.print("[CONTROL] Failure: ");
  Serial.println(reason);
}

// =====================================================
// IR COMMANDS, CAPTURE, REPLAY, TEST & IDENTIFY
// Merged from working IR logic + current workspace paths
// =====================================================

void disableIRReceiver() {
  irrecv.resume();
  Serial.println("[IR] Receiver capture buffer reset.");
}

String userIRCaptureResultPath(const String &requestId) {
  if (activeUserUid.length() == 0 || requestId.length() == 0) return "";
  return "/users/" + activeUserUid + "/ir/" DEVICE_ID + "/captureResults/" + requestId;
}

bool consumeIRCommand(const String &pathToDelete = "") {
  String targetPath = pathToDelete.length() > 0 ? pathToDelete : userIRPath("commands/capture");
  if (!Firebase.ready() || targetPath.length() == 0) return false;

  if (Firebase.RTDB.deleteNode(&fbdo, targetPath.c_str())) {
    Serial.print("[IR] Command consumed and cleared: ");
    Serial.println(targetPath);
    return true;
  }
  Serial.print("[IR] WARNING: Could not clear command: ");
  Serial.println(fbdo.errorReason());
  return false;
}

void checkIRCommand() {
  if (activeUserUid.length() == 0) {
    static unsigned long lastEmptyUidLog = 0;
    if (millis() - lastEmptyUidLog >= 5000) {
      lastEmptyUidLog = millis();
      Serial.println("[IR] Skipped poll: activeUserUid is empty.");
    }
    return;
  }

  String capCmdPath = userIRPath("commands/capture");
  if (capCmdPath.length() > 0 && Firebase.RTDB.getJSON(&fbdo, capCmdPath.c_str())) {
    FirebaseJson &capJson = fbdo.jsonObject();
    FirebaseJsonData reqIdData, appIdData, btnIdData, btnNameData;
    capJson.get(reqIdData, "requestId");
    capJson.get(appIdData, "applianceId");
    capJson.get(btnIdData, "buttonId");
    capJson.get(btnNameData, "buttonName");

    String reqId = reqIdData.success ? reqIdData.stringValue : "";
    reqId.trim();
    if (reqId.length() > 0) {
      String appId = appIdData.success ? appIdData.stringValue : "unknown";
      String btnId = btnIdData.success ? btnIdData.stringValue : "unknown";
      String btnName = btnNameData.success ? btnNameData.stringValue : btnId;
      appId.trim();
      btnId.trim();
      btnName.trim();
      if (appId.length() == 0) appId = "unknown";
      if (btnId.length() == 0) btnId = "unknown";
      if (btnName.length() == 0) btnName = btnId;

      Serial.println();
      Serial.println("[IR] Isolated capture command received.");
      Serial.print("[IR] Request ID: "); Serial.println(reqId);

      consumeIRCommand();

      if (reqId == lastProcessedIRRequestId) {
        Serial.println("[IR] Duplicate capture request ignored.");
        return;
      }

      if (pn532Mode != PN532_IDLE || irMode != IR_IDLE || rfMode != RF_IDLE) {
        Serial.println("[IR] Device busy.");
        lastProcessedIRRequestId = reqId;
        activeIRRequestId = reqId;
        activeIRApplianceId = appId;
        activeIRButtonId = btnId;
        uploadIRFailure(reqId, appId, btnId, "device_busy");
        activeIRRequestId = "";
        activeIRApplianceId = "";
        activeIRButtonId = "";
        return;
      }

      lastProcessedIRRequestId = reqId;
      activeIRUid = activeUserUid;
      isIdentifyingRemote = false;
      isTestingCandidate = false;
      startIRCapture(reqId, appId, btnId, btnName);
      return;
    }
  }

  String commandPath = userIRPath("command");
  if (commandPath.length() == 0) return;

  if (!Firebase.RTDB.getJSON(&fbdo, commandPath.c_str())) {
    String err = fbdo.errorReason();
    if (err.length() > 0 && err != "path not exist") {
      Serial.print("[IR] Command read error: ");
      Serial.println(err);
    }
    return;
  }

  FirebaseJson &json = fbdo.jsonObject();
  FirebaseJsonData actionData, requestIdData, applianceData, buttonData, buttonNameData;

  json.get(actionData, "action");
  json.get(requestIdData, "requestId");
  json.get(applianceData, "applianceId");
  json.get(buttonData, "buttonId");
  json.get(buttonNameData, "buttonName");

  if (!actionData.success || !requestIdData.success) {
    Serial.println("[IR] Invalid command: missing action or requestId.");
    consumeIRCommand(commandPath);
    return;
  }

  String action = actionData.stringValue;
  String requestId = requestIdData.stringValue;
  action.trim();
  action.toLowerCase();
  requestId.trim();

  if (action.length() == 0 || requestId.length() == 0) {
    Serial.println("[IR] Invalid command: empty action or requestId.");
    consumeIRCommand(commandPath);
    return;
  }

  String applianceId = applianceData.success ? applianceData.stringValue : "unknown";
  String buttonId = buttonData.success ? buttonData.stringValue : "unknown";
  String buttonName = buttonNameData.success ? buttonNameData.stringValue : buttonId;
  activeIRUid = activeUserUid;

  applianceId.trim();
  buttonId.trim();
  buttonName.trim();
  activeIRUid.trim();

  if (applianceId.length() == 0) applianceId = "unknown";
  if (buttonId.length() == 0) buttonId = "unknown";
  if (buttonName.length() == 0) buttonName = buttonId;

  Serial.println();
  Serial.println("[IR] Command received.");
  Serial.print("[IR] Action: "); Serial.println(action);
  Serial.print("[IR] Request ID: "); Serial.println(requestId);

  if (requestId == lastProcessedIRRequestId) {
    Serial.println("[IR] Duplicate request ignored.");
    consumeIRCommand(commandPath);
    return;
  }

  if (pn532Mode != PN532_IDLE || irMode != IR_IDLE || rfMode != RF_IDLE) {
    Serial.println("[IR] Device busy.");
    consumeIRCommand(commandPath);

    if (action == "identify") {
      activeIRRequestId = requestId;
      uploadIRIdentifyResult(false, "device_busy");
      activeIRRequestId = "";
    } else if (action == "test") {
      uploadIRTestResult(requestId, false, "device_busy");
    } else {
      uploadIRFailure(requestId, applianceId, buttonId, "device_busy");
    }

    lastProcessedIRRequestId = requestId;
    return;
  }

  lastProcessedIRRequestId = requestId;

  if (action == "identify") {
    Serial.println("[IR] Temporary remote identification accepted.");
    consumeIRCommand(commandPath);
    isIdentifyingRemote = true;
    isTestingCandidate = false;
    startIRCapture(requestId, "identify", "identify", "Identify Button");
    return;
  }

  if (action == "test") {
    Serial.println("[IR] Candidate button test accepted.");
    String rawJsonStr;
    json.toString(rawJsonStr);
    consumeIRCommand(commandPath);
    FirebaseJson testCmdJson;
    testCmdJson.setJsonData(rawJsonStr);
    startIRTest(requestId, testCmdJson);
    return;
  }

  if (action == "capture") {
    Serial.println("[IR] Capture command accepted.");
    consumeIRCommand(commandPath);
    isIdentifyingRemote = false;
    isTestingCandidate = false;
    startIRCapture(requestId, applianceId, buttonId, buttonName);
    return;
  }

  if (action == "replay") {
    Serial.println("[IR] Replay command accepted.");
    consumeIRCommand(commandPath);
    isIdentifyingRemote = false;
    isTestingCandidate = false;
    startIRReplay(requestId, applianceId, buttonId);
    return;
  }

  if (action == "clear") {
    Serial.println("[IR] Clear command accepted.");
    consumeIRCommand(commandPath);
    clearIRCapture();
    return;
  }

  Serial.print("[IR] Unknown action: ");
  Serial.println(action);
  consumeIRCommand(commandPath);
  uploadIRFailure(requestId, applianceId, buttonId, "unknown_action");
}

void startIRCapture(String requestId, String applianceId, String buttonId, String buttonName) {
  activeIRRequestId = requestId;
  activeIRApplianceId = applianceId;
  activeIRButtonId = buttonId;
  activeIRButtonName = buttonName;

  irMode = IR_CAPTURING;
  irCaptureStartTime = millis();
  irrecv.resume();

  Serial.println("[IR] CAPTURE STARTED");
  Serial.print("[IR] Appliance: "); Serial.println(activeIRApplianceId);
  Serial.print("[IR] Button ID: "); Serial.println(activeIRButtonId);
  Serial.print("[IR] Button Name: "); Serial.println(activeIRButtonName);
}

void serviceIRCapture() {
  if (irMode != IR_CAPTURING) return;

  if (irrecv.decode(&irResults)) {
    Serial.println("[IR] Signal captured.");
    processIRCapture();
    disableIRReceiver();
    irMode = IR_IDLE;
    updateIRStatus();

    activeIRRequestId = "";
    activeIRApplianceId = "";
    activeIRButtonId = "";
    activeIRButtonName = "";
    isIdentifyingRemote = false;
    Serial.println("[IR] Capture finished.");
    return;
  }

  if (millis() - irCaptureStartTime >= IR_CAPTURE_TIMEOUT) {
    Serial.println("[IR] Capture timeout.");
    if (isIdentifyingRemote) {
      uploadIRIdentifyResult(false, "identify_timeout");
    } else {
      uploadIRFailure(activeIRRequestId, activeIRApplianceId, activeIRButtonId, "IR capture timeout");
    }

    disableIRReceiver();
    irMode = IR_IDLE;
    updateIRStatus();

    activeIRRequestId = "";
    activeIRApplianceId = "";
    activeIRButtonId = "";
    activeIRButtonName = "";
    isIdentifyingRemote = false;
    Serial.println("[IR] Capture stopped.");
  }
}

String uint64ToHex(uint64_t value) {
  char buffer[17];
  snprintf(buffer, sizeof(buffer), "%016llX", (unsigned long long)value);
  return String(buffer);
}

uint64_t hexToUint64(String hex) {
  hex.trim();
  if (hex.startsWith("0x") || hex.startsWith("0X")) {
    hex = hex.substring(2);
  }

  uint64_t value = 0;
  for (unsigned int i = 0; i < hex.length(); i++) {
    char c = hex[i];
    uint8_t digit;
    if (c >= '0' && c <= '9') digit = c - '0';
    else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
    else if (c >= 'a' && c <= 'f') digit = c - 'a' + 10;
    else return 0;
    value = (value << 4) | digit;
  }
  return value;
}

void processIRCapture() {
  String protocolName = typeToString(irResults.decode_type, irResults.repeat);
  Serial.print("[IR] Protocol: "); Serial.println(protocolName);
  Serial.print("[IR] Raw length: "); Serial.println(irResults.rawlen - 1);

  bool isState = hasACState(irResults.decode_type);
  bool isKnownSimple = irResults.decode_type != decode_type_t::UNKNOWN &&
                       irResults.decode_type != decode_type_t::UNUSED &&
                       !isState;

  if (isState) {
    lastIRType = CAP_STATE;
    lastIRProtocol = irResults.decode_type;
    lastIRStateLength = irResults.bits / 8;
    if (lastIRStateLength > kStateSizeMax) lastIRStateLength = kStateSizeMax;
    memcpy(lastIRState, irResults.state, lastIRStateLength);

    Serial.println("[IR] Category: AC / STATE");
    Serial.print("[IR] State length: "); Serial.println(lastIRStateLength);
    printStateHex(lastIRState, lastIRStateLength);

    stdAc::state_t acState;
    stdAc::state_t prevState;
    if (IRAcUtils::decodeToState(&irResults, &acState, &prevState)) {
      Serial.print("[IR] Power: "); Serial.println(acState.power ? "ON" : "OFF");
      Serial.print("[IR] Mode: "); Serial.println((int)acState.mode);
      Serial.print("[IR] Temp: "); Serial.println(acState.degrees);
      Serial.print("[IR] Fan: "); Serial.println((int)acState.fanspeed);
    }
  } else if (isKnownSimple) {
    lastIRType = CAP_SIMPLE;
    lastIRProtocol = irResults.decode_type;
    lastIRSimpleValue = irResults.value;
    lastIRBits = irResults.bits;

    Serial.println("[IR] Category: SIMPLE PROTOCOL");
    Serial.print("[IR] Value: 0x"); Serial.println(uint64ToString(irResults.value, 16));
    Serial.print("[IR] Bits: "); Serial.println(irResults.bits);
} else {
    if (irResults.rawlen <= 2) {
      Serial.println("[IR] Ignoring empty/noise raw capture (rawlen <= 2).");
      return;
    }
    lastIRType = CAP_RAW;
    lastIRRawLength = irResults.rawlen - 1;
    if (lastIRRawLength > IR_CAPTURE_BUFFER_SIZE) {
      lastIRRawLength = IR_CAPTURE_BUFFER_SIZE;
    } 
    for (uint16_t i = 0; i < lastIRRawLength; i++) {
      lastIRRawData[i] = (uint32_t)irResults.rawbuf[i + 1] * (uint32_t)kRawTick;
    }

    lastIRFrequency = 38;
    lastIRFrequencyHz = 38000;
    lastIRDutyCycle = 33;

    Serial.println("[IR] Category: RAW");
    Serial.print("[IR] Raw entries stored: ");
    Serial.println(lastIRRawLength);
  }

  if (isIdentifyingRemote) {
    Serial.println("[IR] Temporary identification signal captured.");
    uploadIRIdentifyResult(true, "");
  } else {
    saveIRCaptureToFirebase();
  }
}

void uploadIRIdentifyResult(bool success, String reason) {
  if (!Firebase.ready()) {
    Serial.println("[IR] Firebase unavailable for identify result.");
    return;
  }
  String path = userIRPath("identifyResult");
  if (path.length() == 0) return;

  FirebaseJson result;
  result.set("success", success);
  result.set("requestId", activeIRRequestId);
  result.set("deviceId", DEVICE_ID);
  result.set("completedAt", getUnixTime());

  if (!success) {
    result.set("status", reason);
  } else {
    result.set("status", "identify_completed");
    result.set("captureType", getIRCaptureTypeString());
    result.set("protocol", typeToString(lastIRProtocol));
    result.set("bits", lastIRBits);

    if (lastIRType == CAP_SIMPLE) {
      result.set("value", uint64ToHex(lastIRSimpleValue));
      result.set("address", String(irResults.address, HEX));
      result.set("command", String(irResults.command, HEX));
    }

    if (lastIRType == CAP_STATE) {
      result.set("stateLength", lastIRStateLength);
      String stateHex = "";
      stateHex.reserve(lastIRStateLength * 3);
      for (uint16_t i = 0; i < lastIRStateLength; i++) {
        if (lastIRState[i] < 0x10) stateHex += "0";
        stateHex += String(lastIRState[i], HEX);
        if (i < lastIRStateLength - 1) stateHex += " ";
      }
      stateHex.toUpperCase();
      result.set("state", stateHex);
    }

    if (lastIRType == CAP_RAW) {
      result.set("rawLength", lastIRRawLength);
      result.set("frequency", lastIRFrequency);
      result.set("frequencyHz", lastIRFrequencyHz);

      String rawString = "";
      rawString.reserve((lastIRRawLength * 7) + 1);
      for (uint16_t i = 0; i < lastIRRawLength; i++) {
        if (i > 0) rawString += ",";
        rawString += String(lastIRRawData[i]);
      }
      result.set("raw", rawString);
      result.set("timingLength", lastIRRawLength);
    }
  }

  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &result)) {
    Serial.println("[IR] Identify result uploaded.");
  } else {
    Serial.print("[IR] Identify result upload failed: ");
    Serial.println(fbdo.errorReason());
  }
}

bool parseFlipperHex32LE(String hex, uint32_t &value) {
  hex.trim();
  hex.replace("0x", "");
  hex.replace("0X", "");
  hex.replace(" ", "");
  hex.replace(":", "");
  hex.replace("-", "");

  if (hex.length() == 0 || hex.length() > 8 || (hex.length() % 2) != 0) return false;

  value = 0;
  uint8_t byteIndex = 0;
  for (int i = 0; i < (int)hex.length(); i += 2) {
    String pair = hex.substring(i, i + 2);
    char *endPtr = nullptr;
    long parsed = strtol(pair.c_str(), &endPtr, 16);
    if (endPtr == nullptr || *endPtr != '\0' || parsed < 0 || parsed > 255 || byteIndex >= 4) {
      value = 0;
      return false;
    }
    value |= ((uint32_t)parsed << (8 * byteIndex));
    byteIndex++;
  }
  return byteIndex > 0;
}

bool parseRawTimings(FirebaseJson &json, const String &key, FirebaseJsonData &rawData) {
  (void)json;
  (void)key;
  lastIRRawLength = 0;

  FirebaseJsonArray rawArray;
  if (rawData.success && rawData.typeNum == FirebaseJson::JSON_ARRAY &&
      rawData.getArray(rawArray) && rawArray.size() > 0) {
    if (rawArray.size() > IR_CAPTURE_BUFFER_SIZE) {
      lastIRDispatchError = "raw_timing_count_exceeds_buffer";
      return false;
    }

    for (size_t i = 0; i < rawArray.size(); i++) {
      FirebaseJsonData item;
      rawArray.get(item, i);

      uint32_t timing = 0;
      if (item.typeNum == FirebaseJson::JSON_INT ||
          item.typeNum == FirebaseJson::JSON_FLOAT ||
          item.typeNum == FirebaseJson::JSON_DOUBLE) {
        if (item.doubleValue <= 0 || item.doubleValue > UINT32_MAX) {
          lastIRDispatchError = "invalid_raw_timing";
          return false;
        }
        timing = (uint32_t)item.doubleValue;
      } else {
        String token = item.stringValue;
        token.trim();
        char *endPtr = nullptr;
        unsigned long long parsed = strtoull(token.c_str(), &endPtr, 10);
        if (endPtr == nullptr || *endPtr != '\0' || parsed == 0 || parsed > UINT32_MAX) {
          lastIRDispatchError = "invalid_raw_timing";
          return false;
        }
        timing = (uint32_t)parsed;
      }
      lastIRRawData[lastIRRawLength++] = timing;
    }
    return lastIRRawLength > 0;
  }

  if (!rawData.success) {
    lastIRDispatchError = "raw_data_missing";
    return false;
  }

  String rawString = rawData.stringValue;
  rawString.replace("[", "");
  rawString.replace("]", "");
  rawString.replace("\"", "");
  rawString.trim();

  int position = 0;
  while (position < rawString.length()) {
    if (lastIRRawLength >= IR_CAPTURE_BUFFER_SIZE) {
      lastIRDispatchError = "raw_timing_count_exceeds_buffer";
      return false;
    }

    int comma = rawString.indexOf(',', position);
    String token = (comma < 0) ? rawString.substring(position) : rawString.substring(position, comma);
    token.trim();

    if (token.length() > 0) {
      char *endPtr = nullptr;
      unsigned long long parsed = strtoull(token.c_str(), &endPtr, 10);
      if (endPtr == nullptr || *endPtr != '\0' || parsed == 0 || parsed > UINT32_MAX) {
        lastIRDispatchError = "invalid_raw_timing";
        return false;
      }
      lastIRRawData[lastIRRawLength++] = (uint32_t)parsed;
    }

    if (comma < 0) break;
    position = comma + 1;
  }

  if (lastIRRawLength == 0) {
    lastIRDispatchError = "raw_data_empty";
    return false;
  }
  return true;
}

bool sendRawTimings32() {
  if (lastIRRawLength == 0 || lastIRFrequencyHz < 10000 || lastIRFrequencyHz > 100000) {
    lastIRDispatchError = "invalid_raw_frequency_or_length";
    return false;
  }

  for (uint16_t i = 0; i < lastIRRawLength; i += 2) {
    if (lastIRRawData[i] > 65535UL) {
      lastIRDispatchError = "raw_mark_exceeds_irsend_mark_limit";
      return false;
    }
  }

  irsend.enableIROut(lastIRFrequencyHz, lastIRDutyCycle);
  for (uint16_t i = 0; i < lastIRRawLength; i++) {
    if ((i & 1U) == 0) irsend.mark((uint16_t)lastIRRawData[i]);
    else irsend.space(lastIRRawData[i]);
  }
  irsend.space(10000);
  irrecv.enableIRIn();
  return true;
}

bool sendDatabaseParsedSignal() {
  String protocol = lastIRDatabaseProtocol;
  protocol.trim();
  protocol.toUpperCase();
  lastIRDispatchError = "";

  const uint32_t address = lastIRDatabaseAddress;
  const uint32_t command = lastIRDatabaseCommand;

  Serial.print("[IR] Encoding parsed protocol: ");
  Serial.print(protocol);
  Serial.print(" addr=0x");
  Serial.print(address, HEX);
  Serial.print(" cmd=0x");
  Serial.println(command, HEX);

  if (protocol == "NEC") {
    if (address > 0xFF || command > 0xFF) {
      lastIRDispatchError = "invalid_nec_address_or_command";
      return false;
    }
    uint32_t frame = irsend.encodeNEC((uint16_t)address, (uint16_t)command);
    irsend.sendNEC(frame, 32);
    return true;
  }

  if (protocol == "NECEXT") {
    if (address > 0xFFFF || command > 0xFFFF) {
      lastIRDispatchError = "invalid_necext_address_or_command";
      return false;
    }
    uint32_t frame = (uint32_t)(address & 0xFFFFUL) | ((uint32_t)(command & 0xFFFFUL) << 16);
    irsend.sendNEC(frame, 32);
    return true;
  }

  if (protocol == "NEC42") {
    if (address > 0x1FFF || command > 0xFF) {
      lastIRDispatchError = "invalid_nec42_address_or_command";
      return false;
    }
    uint32_t low = address & 0x1FFFUL;
    low |= ((~address) & 0x1FFFUL) << 13;
    low |= (command & 0x3FUL) << 26;
    uint32_t high = ((command & 0xC0UL) >> 6) | (((~command) & 0xFFUL) << 2);
    uint64_t frame = (uint64_t)low | ((uint64_t)high << 32);
    irsend.sendGeneric(9000, 4500, 560, 1690, 560, 560, 560, 110000, frame, 42, 38000, false, 0, 33);
    return true;
  }

  if (protocol == "KASEIKYO") {
    if (address > 0x03FFFFFFUL || command > 0x3FF) {
      lastIRDispatchError = "invalid_kaseikyo_address_or_command";
      return false;
    }
    uint8_t id = (address >> 24) & 0x03;
    uint16_t vendorId = (address >> 8) & 0xFFFF;
    uint8_t genre1 = (address >> 4) & 0x0F;
    uint8_t genre2 = address & 0x0F;

    uint8_t data[6];
    data[0] = vendorId & 0xFF;
    data[1] = vendorId >> 8;
    uint8_t vendorParity = data[0] ^ data[1];
    vendorParity = (vendorParity & 0x0F) ^ (vendorParity >> 4);
    data[2] = (vendorParity & 0x0F) | (genre1 << 4);
    data[3] = (genre2 & 0x0F) | ((command & 0x0F) << 4);
    data[4] = (id << 6) | ((command >> 4) & 0x3F);
    data[5] = data[2] ^ data[3] ^ data[4];

    uint64_t frame = 0;
    for (uint8_t i = 0; i < 6; i++) {
      frame |= ((uint64_t)data[i] << (8 * i));
    }
    irsend.sendGeneric(3456, 1728, 432, 1296, 432, 432, 432, 130000, frame, 48, 38000, false, 0, 33);
    return true;
  }

  if (protocol == "RCA") {
    if (address > 0x0F || command > 0xFF) {
      lastIRDispatchError = "invalid_rca_address_or_command";
      return false;
    }
    uint32_t frame = (address & 0x0FUL) | ((command & 0xFFUL) << 4) |
                     (((~address) & 0x0FUL) << 12) | (((~command) & 0xFFUL) << 16);
    irsend.sendGeneric(4000, 4000, 500, 2000, 500, 1000, 500, 8000, frame, 24, 38000, false, 0, 33);
    return true;
  }

  if (protocol == "SAMSUNG32") {
    if (address > 0xFF || command > 0xFF) {
      lastIRDispatchError = "invalid_samsung32_address_or_command";
      return false;
    }
    uint32_t frame = irsend.encodeSAMSUNG((uint8_t)address, (uint8_t)command);
    irsend.sendSAMSUNG(frame, 32);
    return true;
  }

  if (protocol == "SIRC" || protocol == "SIRC15" || protocol == "SIRC20") {
    uint16_t bits = (protocol == "SIRC") ? 12 : (protocol == "SIRC15") ? 15 : 20;
    if (command > 0x7F) {
      lastIRDispatchError = "invalid_sony_command";
      return false;
    }
    uint16_t sonyAddress = 0;
    uint16_t sonyExtended = 0;
    if (bits == 12) {
      if (address > 0x1F) { lastIRDispatchError = "invalid_sirc_address"; return false; }
      sonyAddress = (uint16_t)address;
    } else if (bits == 15) {
      if (address > 0xFF) { lastIRDispatchError = "invalid_sirc15_address"; return false; }
      sonyAddress = (uint16_t)address;
    } else {
      if (address > 0x1FFF) { lastIRDispatchError = "invalid_sirc20_address"; return false; }
      sonyAddress = (uint16_t)(address & 0x1F);
      sonyExtended = (uint16_t)(address >> 5);
    }
    uint32_t frame = irsend.encodeSony(bits, (uint16_t)command, sonyAddress, sonyExtended);
    irsend.sendSony(frame, bits, 2);
    return true;
  }

  if (protocol == "RC5" || protocol == "RC5X") {
    if (address > 0x1F || command > (protocol == "RC5" ? 0x3F : 0x7F)) {
      lastIRDispatchError = "invalid_rc5_address_or_command";
      return false;
    }
    uint16_t frame = (protocol == "RC5")
      ? irsend.encodeRC5((uint8_t)address, (uint8_t)command)
      : irsend.encodeRC5X((uint8_t)address, (uint8_t)command);
    irsend.sendRC5(frame, 14);
    return true;
  }

  if (protocol == "RC6") {
    if (address > 0xFF || command > 0xFF) {
      lastIRDispatchError = "invalid_rc6_address_or_command";
      return false;
    }
    uint64_t frame = irsend.encodeRC6(address, (uint8_t)command);
    irsend.sendRC6(frame, 20);
    return true;
  }

  if (protocol == "PIONEER") {
    if (address > 0xFFFF || command > 0xFFFF) {
      lastIRDispatchError = "invalid_pioneer_address_or_command";
      return false;
    }
    uint64_t frame = irsend.encodePioneer((uint16_t)address, (uint16_t)command);
    irsend.sendPioneer(frame, 32);
    return true;
  }

  lastIRDispatchError = "parsed_protocol_encoder_not_available:" + protocol;
  return false;
}

void startIRTest(String requestId, FirebaseJson &json) {
  if (pn532Mode != PN532_IDLE || irMode != IR_IDLE || rfMode != RF_IDLE) {
    uploadIRTestResult(requestId, false, "device_busy");
    return;
  }

  FirebaseJsonData typeData, protocolData, valueData, bitsData;
  FirebaseJsonData stateData, rawData, frequencyData, frequencyHzData, frequencyKHzData;
  FirebaseJsonData addressData, commandData, dutyData, dutyCycleData;

  json.get(typeData, "captureType");
  if (!typeData.success) json.get(typeData, "type");
  json.get(protocolData, "protocol");
  if (!protocolData.success) json.get(protocolData, "protocolName");
  json.get(valueData, "value");
  json.get(bitsData, "bits");
  json.get(stateData, "state");
  json.get(rawData, "raw");
  if (!rawData.success) json.get(rawData, "rawData");
  if (!rawData.success) json.get(rawData, "data");
  json.get(frequencyData, "frequency");
  json.get(frequencyHzData, "frequencyHz");
  json.get(frequencyKHzData, "frequencyKHz");
  json.get(addressData, "address");
  json.get(commandData, "command");
  json.get(dutyData, "duty_cycle");
  if (!dutyData.success) json.get(dutyCycleData, "dutyCycle");

  String captureType = typeData.success ? typeData.stringValue : "";
  captureType.trim();
  captureType.toLowerCase();

  lastIRType = CAP_NONE;

  if (captureType == "simple") {
    if (!protocolData.success || !valueData.success) {
      uploadIRTestResult(requestId, false, "invalid_simple_signal");
      return;
    }
    String protocolName = protocolData.stringValue;
    protocolName.trim();
    lastIRProtocol = strToDecodeType(protocolName.c_str());
    if (lastIRProtocol == decode_type_t::UNKNOWN || lastIRProtocol == decode_type_t::UNUSED) {
      uploadIRTestResult(requestId, false, "unsupported_protocol");
      return;
    }
    lastIRSimpleValue = hexToUint64(valueData.stringValue);
    lastIRBits = bitsData.success ? (uint16_t)bitsData.intValue : 32;
    if (lastIRBits == 0 || lastIRBits > 64) {
      uploadIRTestResult(requestId, false, "invalid_bit_length");
      return;
    }
    lastIRType = CAP_SIMPLE;
  } else if (captureType == "database_parsed" || captureType == "parsed") {
    String protocolName = protocolData.success ? protocolData.stringValue : "";
    protocolName.trim();
    if (protocolName.length() == 0 || !addressData.success || !commandData.success ||
        !parseFlipperHex32LE(addressData.stringValue, lastIRDatabaseAddress) ||
        !parseFlipperHex32LE(commandData.stringValue, lastIRDatabaseCommand)) {
      uploadIRTestResult(requestId, false, "invalid_database_parsed_fields");
      return;
    }
    lastIRDatabaseProtocol = protocolName;
    lastIRDatabaseProtocol.toUpperCase();
    lastIRType = CAP_DATABASE_PARSED;
  } else if (captureType == "state") {
    if (!stateData.success) {
      uploadIRTestResult(requestId, false, "state_data_missing");
      return;
    }
    String stateHex = stateData.stringValue;
    stateHex.replace(" ", "");
    stateHex.replace(":", "");
    stateHex.replace("0x", "");
    stateHex.replace("0X", "");
    stateHex.toUpperCase();
    if (stateHex.length() == 0 || (stateHex.length() % 2) != 0) {
      uploadIRTestResult(requestId, false, "invalid_state_data");
      return;
    }
    uint16_t length = stateHex.length() / 2;
    if (length > kStateSizeMax) {
      uploadIRTestResult(requestId, false, "state_too_long");
      return;
    }
    for (uint16_t i = 0; i < length; i++) {
      String byteStr = stateHex.substring(i * 2, i * 2 + 2);
      char *endPtr = nullptr;
      long byteValue = strtol(byteStr.c_str(), &endPtr, 16);
      if (endPtr == nullptr || *endPtr != '\0' || byteValue < 0 || byteValue > 255) {
        uploadIRTestResult(requestId, false, "invalid_state_hex");
        return;
      }
      lastIRState[i] = (uint8_t)byteValue;
    }
    String protocolName = protocolData.success ? protocolData.stringValue : "";
    lastIRProtocol = strToDecodeType(protocolName.c_str());
    lastIRStateLength = length;
    lastIRType = CAP_STATE;
  } else if (captureType == "raw") {
    lastIRDispatchError = "";
    if (!parseRawTimings(json, "raw", rawData)) {
      uploadIRTestResult(requestId, false, lastIRDispatchError);
      return;
    }
    if (frequencyHzData.success && frequencyHzData.intValue > 0) {
      lastIRFrequencyHz = (uint32_t)frequencyHzData.intValue;
      lastIRFrequency = (lastIRFrequencyHz + 500) / 1000;
    } else if (frequencyKHzData.success && frequencyKHzData.floatValue > 0) {
      lastIRFrequency = (uint32_t)frequencyKHzData.floatValue;
      lastIRFrequencyHz = lastIRFrequency * 1000UL;
    } else {
      uint32_t frequency = frequencyData.success ? (uint32_t)frequencyData.intValue : 38;
      if (frequency < 1000) {
        lastIRFrequency = frequency ? frequency : 38;
        lastIRFrequencyHz = lastIRFrequency * 1000UL;
      } else {
        lastIRFrequencyHz = frequency;
        lastIRFrequency = (frequency + 500) / 1000;
      }
    }
    if (dutyData.success) {
      float duty = dutyData.floatValue;
      if (duty <= 1.0f) duty *= 100.0f;
      if (duty >= 10.0f && duty <= 100.0f) lastIRDutyCycle = (uint8_t)duty;
    } else if (dutyCycleData.success) {
      float duty = dutyCycleData.floatValue;
      if (duty <= 1.0f) duty *= 100.0f;
      if (duty >= 10.0f && duty <= 100.0f) lastIRDutyCycle = (uint8_t)duty;
    } else {
      lastIRDutyCycle = 33;
    }
    lastIRType = CAP_RAW;
  } else {
    uploadIRTestResult(requestId, false, "unsupported_capture_type");
    return;
  }

  isTestingCandidate = true;
  isIdentifyingRemote = false;
  activeIRTestRequestId = requestId;
  activeIRRequestId = requestId;
  irMode = IR_REPLAYING;

  Serial.println("[IR] Candidate signal loaded. Transmitting for user test.");
}

void uploadIRTestResult(String requestId, bool success, String status) {
  if (!Firebase.ready()) return;
  String path = userIRPath("testResult");
  if (path.length() == 0) return;

  FirebaseJson result;
  result.set("success", success);
  result.set("status", status);
  result.set("requestId", requestId);
  result.set("deviceId", DEVICE_ID);
  result.set("completedAt", getUnixTime());
  Firebase.RTDB.setJSON(&fbdo, path.c_str(), &result);
}

void saveIRCaptureToFirebase() {
  if (!Firebase.ready()) {
    Serial.println("[IR] Save skipped: Firebase not ready.");
    return;
  }
  if (activeUserUid.length() == 0) {
    Serial.println("[IR] Save failed: activeUserUid is empty.");
    return;
  }

  FirebaseJson json;
  json.set("requestId", activeIRRequestId);
  json.set("applianceId", activeIRApplianceId);
  json.set("name", activeIRButtonName);
  json.set("buttonName", activeIRButtonName);
  json.set("buttonId", activeIRButtonId);
  json.set("deviceId", DEVICE_ID);
  json.set("capturedAt", (double)getUnixTime());
  json.set("protocol", typeToString(lastIRProtocol));
  json.set("protocolName", typeToString(lastIRProtocol));

  uint16_t savedRawLength = 0;

  if (lastIRType == CAP_SIMPLE) {
    String hexOut = uint64ToHex(lastIRSimpleValue);
    json.set("captureType", "simple");
    json.set("value", hexOut);
    json.set("bits", (int)lastIRBits);
    Serial.print("[IR] Saving SIMPLE value to RTDB: ");
    Serial.println(hexOut);
  } else if (lastIRType == CAP_STATE) {
    json.set("captureType", "state");
    json.set("stateLength", (int)lastIRStateLength);
    json.set("bits", (int)(lastIRStateLength * 8));

    String stateHex = "";
    stateHex.reserve(lastIRStateLength * 3);
    for (uint16_t i = 0; i < lastIRStateLength; i++) {
      if (lastIRState[i] < 0x10) stateHex += "0";
      stateHex += String(lastIRState[i], HEX);
      if (i < lastIRStateLength - 1) stateHex += " ";
    }
    stateHex.toUpperCase();
    json.set("state", stateHex);
  } else if (lastIRType == CAP_RAW) {
    if (lastIRRawLength == 0) {
      uploadIRFailure(activeIRRequestId, activeIRApplianceId, activeIRButtonId, "raw_capture_empty");
      return;
    }

    FirebaseJsonArray rawArr;
    for (uint16_t i = 0; i < lastIRRawLength; i++) {
      rawArr.add((int)lastIRRawData[i]);
    }

    json.set("captureType", "raw");
    json.set("rawLength", (int)lastIRRawLength);
    json.set("bits", 0);
    json.set("raw", rawArr);
    savedRawLength = lastIRRawLength;

    uint32_t freqKhz = lastIRFrequency ? lastIRFrequency : 38;
    uint32_t freqHz = lastIRFrequencyHz ? lastIRFrequencyHz : (freqKhz * 1000UL);
    json.set("frequency", (int)freqKhz);
    json.set("frequencyHz", (int)freqHz);

    Serial.print("[IR] RAW timings being saved: ");
    Serial.println(lastIRRawLength);
  } else {
    uploadIRFailure(activeIRRequestId, activeIRApplianceId, activeIRButtonId, "no_signal_captured");
    return;
  }

  if (lastIRType != CAP_RAW && irResults.rawlen > 2) {
    uint16_t count = irResults.rawlen - 1;
    if (count > IR_CAPTURE_BUFFER_SIZE) count = IR_CAPTURE_BUFFER_SIZE;
    FirebaseJsonArray rawArr;
    for (uint16_t i = 0; i < count; i++) {
      rawArr.add((int)((uint32_t)irResults.rawbuf[i + 1] * (uint32_t)kRawTick));
    }
    json.set("raw", rawArr);
    json.set("rawLength", (int)count);
    savedRawLength = count;
  }

  String appliancePath = "/users/" + activeUserUid + "/ir/appliances/" + activeIRApplianceId + "/buttons/" + activeIRButtonId;
  if (!Firebase.RTDB.updateNode(&fbdo, appliancePath.c_str(), &json)) {
    Serial.print("[IR] Button RTDB save error (HTTP ");
    Serial.print(fbdo.httpCode());
    Serial.print("): ");
    Serial.println(fbdo.errorReason());
    uploadIRFailure(activeIRRequestId, activeIRApplianceId, activeIRButtonId, "firebase_save_failed");
    return;
  }

  Serial.print("[IR] Button saved to RTDB: ");
  Serial.println(appliancePath);

  FirebaseJson result;
  result.set("success", true);
  result.set("status", "capture_completed");
  result.set("requestId", activeIRRequestId);
  result.set("applianceId", activeIRApplianceId);
  result.set("buttonId", activeIRButtonId);
  result.set("protocol", typeToString(lastIRProtocol));
  result.set("captureType", getIRCaptureTypeString());
  result.set("rawLength", (int)savedRawLength);
  result.set("deviceId", DEVICE_ID);
  result.set("completedAt", (double)getUnixTime());

  String capResPath = userIRCaptureResultPath(activeIRRequestId);
  if (capResPath.length() > 0) {
    Firebase.RTDB.setJSON(&fbdo, capResPath.c_str(), &result);
  }
  Firebase.RTDB.setJSON(&fbdo, userIRPath("result").c_str(), &result);
}

String getIRCaptureTypeString() {
  switch (lastIRType) {
    case CAP_SIMPLE:          return "simple";
    case CAP_STATE:           return "state";
    case CAP_RAW:             return "raw";
    case CAP_DATABASE_PARSED: return "database_parsed";
    default:                  return "none";
  }
}

void startIRReplay(String requestId, String applianceId, String buttonId) {
  if (pn532Mode != PN532_IDLE || irMode != IR_IDLE || rfMode != RF_IDLE) {
    uploadIRFailure(requestId, applianceId, buttonId, "device_busy");
    return;
  }

  activeIRRequestId = requestId;
  activeIRApplianceId = applianceId;
  activeIRButtonId = buttonId;

  Serial.println();
  Serial.println("[IR] REPLAY REQUESTED");
  Serial.print("[IR] Appliance: "); Serial.println(applianceId);
  Serial.print("[IR] Button: "); Serial.println(buttonId);

  loadIRCaptureFromFirebase(requestId, applianceId, buttonId);
}

void loadIRCaptureFromFirebase(String requestId, String applianceId, String buttonId) {
  if (!Firebase.ready()) {
    uploadIRFailure(requestId, applianceId, buttonId, "firebase_unavailable");
    return;
  }

  String path = "/users/" + activeUserUid + "/ir/appliances/" + applianceId + "/buttons/" + buttonId;
  Serial.println();
  Serial.println("[IR] Loading saved capture...");
  Serial.print("[IR] Firebase path: "); Serial.println(path);

  bool gotButton = activeUserUid.length() > 0 && Firebase.RTDB.getJSON(&fbdo, path.c_str());
  if (!gotButton) {
    Serial.print("[IR] Could not load saved capture: ");
    Serial.println(fbdo.errorReason());
    uploadIRFailure(requestId, applianceId, buttonId, "capture_not_found");
    return;
  }

  FirebaseJson &json = fbdo.jsonObject();
  FirebaseJsonData typeData, protocolData, valueData, bitsData;
  FirebaseJsonData stateData, rawData, frequencyData, frequencyHzData, frequencyKHzData;
  FirebaseJsonData addressData, commandData, dutyData, dutyCycleData;

  json.get(typeData, "captureType");
  if (!typeData.success) json.get(typeData, "type");
  json.get(protocolData, "protocolName");
  if (!protocolData.success) json.get(protocolData, "protocol");
  json.get(valueData, "value");
  json.get(bitsData, "bits");
  json.get(stateData, "state");

  json.get(rawData, "raw");
  if (!rawData.success ||
      (rawData.typeNum == FirebaseJson::JSON_STRING && rawData.stringValue.length() == 0) ||
      (rawData.typeNum == FirebaseJson::JSON_ARRAY && rawData.stringValue == "[]")) {
    json.get(rawData, "rawData");
  }
  if (!rawData.success ||
      (rawData.typeNum == FirebaseJson::JSON_STRING && rawData.stringValue.length() == 0) ||
      (rawData.typeNum == FirebaseJson::JSON_ARRAY && rawData.stringValue == "[]")) {
    json.get(rawData, "data");
  }

  json.get(frequencyData, "frequency");
  json.get(frequencyHzData, "frequencyHz");
  json.get(frequencyKHzData, "frequencyKHz");
  json.get(addressData, "address");
  json.get(commandData, "command");
  json.get(dutyData, "duty_cycle");
  if (!dutyData.success) json.get(dutyCycleData, "dutyCycle");

  if (!typeData.success) {
    uploadIRFailure(requestId, applianceId, buttonId, "invalid_saved_capture");
    return;
  }

  String captureType = typeData.stringValue;
  captureType.trim();
  captureType.toLowerCase();
  lastIRType = CAP_NONE;
  lastIRDispatchError = "";

if (captureType == "simple") {
    String hexVal = valueData.success ? valueData.stringValue : "";
    hexVal.trim();
    if (hexVal.startsWith("0x") || hexVal.startsWith("0X")) {
      hexVal = hexVal.substring(2);
    }

    if (hexVal.length() == 0) {
      Serial.print("[IR] WARNING: 'value' empty in RTDB (typeNum=");
      Serial.print(valueData.typeNum);
      Serial.println("); checking 'raw' fallback...");
      if (rawData.success && parseRawTimings(json, "raw", rawData) && lastIRRawLength > 0) {
        lastIRFrequency = 38;
        lastIRFrequencyHz = 38000;
        lastIRDutyCycle = 33;
        lastIRType = CAP_RAW;
      } else {
        uploadIRFailure(requestId, applianceId, buttonId, "simple_value_empty");
        return;
      }
    } else {
      String protocolName = protocolData.success ? protocolData.stringValue : "";
      protocolName.trim();
      lastIRProtocol = strToDecodeType(protocolName.c_str());
      if (lastIRProtocol == decode_type_t::UNKNOWN || lastIRProtocol == decode_type_t::UNUSED) {
        uploadIRFailure(requestId, applianceId, buttonId, "unsupported_simple_protocol");
        return;
      }
      lastIRSimpleValue = hexToUint64(hexVal);
      int parsedBits = bitsData.success ? bitsData.intValue : 32;
      lastIRBits = (parsedBits > 0) ? (uint16_t)parsedBits : 32;
      if (lastIRBits > 64) {
        uploadIRFailure(requestId, applianceId, buttonId, "invalid_bit_length");
        return;
      }
      lastIRType = CAP_SIMPLE;
    }
  }else if (captureType == "database_parsed" || captureType == "parsed") {
    if (!protocolData.success || !addressData.success || !commandData.success) {
      uploadIRFailure(requestId, applianceId, buttonId, "database_parsed_fields_missing");
      return;
    }
    lastIRDatabaseProtocol = protocolData.stringValue;
    lastIRDatabaseProtocol.trim();
    lastIRDatabaseProtocol.toUpperCase();
    if (!parseFlipperHex32LE(addressData.stringValue, lastIRDatabaseAddress) ||
        !parseFlipperHex32LE(commandData.stringValue, lastIRDatabaseCommand)) {
      uploadIRFailure(requestId, applianceId, buttonId, "invalid_database_address_or_command");
      return;
    }
    lastIRType = CAP_DATABASE_PARSED;
    Serial.print("[IR] Database protocol: "); Serial.println(lastIRDatabaseProtocol);
    Serial.print("[IR] Address: 0x"); Serial.println(lastIRDatabaseAddress, HEX);
    Serial.print("[IR] Command: 0x"); Serial.println(lastIRDatabaseCommand, HEX);
  } else if (captureType == "state") {
    if (!stateData.success) {
      uploadIRFailure(requestId, applianceId, buttonId, "state_data_missing");
      return;
    }
    String stateHex = stateData.stringValue;
    stateHex.replace(" ", "");
    stateHex.replace(":", "");
    stateHex.replace("0x", "");
    stateHex.replace("0X", "");
    if (stateHex.length() == 0 || (stateHex.length() % 2) != 0 || stateHex.length() / 2 > kStateSizeMax) {
      uploadIRFailure(requestId, applianceId, buttonId, "invalid_state_data");
      return;
    }
    uint16_t length = stateHex.length() / 2;
    for (uint16_t i = 0; i < length; i++) {
      String byteStr = stateHex.substring(i * 2, i * 2 + 2);
      char *endPtr = nullptr;
      long byteValue = strtol(byteStr.c_str(), &endPtr, 16);
      if (endPtr == nullptr || *endPtr != '\0' || byteValue < 0 || byteValue > 255) {
        uploadIRFailure(requestId, applianceId, buttonId, "invalid_state_hex");
        return;
      }
      lastIRState[i] = (uint8_t)byteValue;
    }
    lastIRStateLength = length;
    String protocolName = protocolData.success ? protocolData.stringValue : "";
    lastIRProtocol = strToDecodeType(protocolName.c_str());
    lastIRType = CAP_STATE;
  } else if (captureType == "raw") {
    if (!parseRawTimings(json, "raw", rawData)) {
      uploadIRFailure(requestId, applianceId, buttonId, lastIRDispatchError.length() ? lastIRDispatchError : "raw_data_invalid");
      return;
    }
    if (frequencyHzData.success && frequencyHzData.intValue > 0) {
      lastIRFrequencyHz = (uint32_t)frequencyHzData.intValue;
      lastIRFrequency = (lastIRFrequencyHz + 500) / 1000;
    } else if (frequencyKHzData.success && frequencyKHzData.floatValue > 0) {
      lastIRFrequency = (uint32_t)frequencyKHzData.floatValue;
      lastIRFrequencyHz = lastIRFrequency * 1000UL;
    } else {
      uint32_t frequency = frequencyData.success ? (uint32_t)frequencyData.intValue : 38;
      if (frequency < 1000) {
        lastIRFrequency = frequency ? frequency : 38;
        lastIRFrequencyHz = lastIRFrequency * 1000UL;
      } else {
        lastIRFrequencyHz = frequency;
        lastIRFrequency = (frequency + 500) / 1000;
      }
    }
    if (dutyData.success) {
      float duty = dutyData.floatValue;
      if (duty <= 1.0f) duty *= 100.0f;
      if (duty >= 10.0f && duty <= 100.0f) lastIRDutyCycle = (uint8_t)duty;
    } else if (dutyCycleData.success) {
      float duty = dutyCycleData.floatValue;
      if (duty <= 1.0f) duty *= 100.0f;
      if (duty >= 10.0f && duty <= 100.0f) lastIRDutyCycle = (uint8_t)duty;
    } else {
      lastIRDutyCycle = 33;
    }
    lastIRType = CAP_RAW;
  } else {
    uploadIRFailure(requestId, applianceId, buttonId, "unsupported_capture_type");
    return;
  }

  activeIRRequestId = requestId;
  activeIRApplianceId = applianceId;
  activeIRButtonId = buttonId;
  irMode = IR_REPLAYING;
}

void serviceIRReplay() {
  Serial.print("[IR] Replaying type=");
  Serial.println((int)lastIRType);
  bool success = false;
  lastIRDispatchError = "";

  switch (lastIRType) {
    case CAP_SIMPLE:
      success = irsend.send(lastIRProtocol, lastIRSimpleValue, lastIRBits);
      if (!success) lastIRDispatchError = "simple_protocol_send_rejected";
      break;
    case CAP_DATABASE_PARSED:
      success = sendDatabaseParsedSignal();
      break;
    case CAP_STATE:
      if (lastIRStateLength == 0 || lastIRStateLength > kStateSizeMax) {
        lastIRDispatchError = "invalid_state_length";
        success = false;
      } else {
        success = irsend.send(lastIRProtocol, lastIRState, lastIRStateLength);
        if (!success) lastIRDispatchError = "state_protocol_send_rejected";
      }
      break;
    case CAP_RAW:
      success = sendRawTimings32();
      break;
    default:
      lastIRDispatchError = "nothing_to_replay";
      success = false;
      break;
  }

  Serial.print("[IR] Replay dispatch result: ");
  Serial.print(success ? "OK" : "FAIL");
  if (!success && lastIRDispatchError.length() > 0) {
    Serial.print(" (");
    Serial.print(lastIRDispatchError);
    Serial.print(")");
  }
  Serial.println();

  if (isTestingCandidate) {
    String status = success ? "test_transmission_sent_unverified" : (lastIRDispatchError.length() ? lastIRDispatchError : "test_failed");
    uploadIRTestResult(activeIRTestRequestId, success, status);
    isTestingCandidate = false;
    activeIRTestRequestId = "";
  } else if (success) {
    Serial.println("[IR] Transmission sent; appliance response is not verified.");
    uploadIRSuccess(activeIRRequestId, activeIRApplianceId, activeIRButtonId, "transmission_sent_unverified");
  } else {
    String reason = lastIRDispatchError.length() ? lastIRDispatchError : "nothing_to_replay";
    uploadIRFailure(activeIRRequestId, activeIRApplianceId, activeIRButtonId, reason);
  }

  irMode = IR_IDLE;
  activeIRRequestId = "";
  activeIRApplianceId = "";
  activeIRButtonId = "";
  updateIRStatus();
}
void uploadIRSuccess(String requestId, String applianceId, String buttonId, String status) {
  if (!Firebase.ready()) return;
  String path = userIRPath("result");
  if (path.length() == 0) return;

  FirebaseJson json;
  json.set("success", true);
  json.set("status", status);
  json.set("requestId", requestId);
  json.set("applianceId", applianceId);
  json.set("buttonId", buttonId);
  json.set("captureType", getIRCaptureTypeString());
  json.set("deviceId", DEVICE_ID);
  json.set("completedAt", getUnixTime());
  Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json);
}

void uploadIRFailure(String requestId, String applianceId, String buttonId, String reason) {
  Serial.print("[IR] Failure reason: ");
  Serial.println(reason);
  if (!Firebase.ready()) return;
  String path = userIRPath("result");
  if (path.length() == 0) return;

  FirebaseJson json;
  json.set("success", false);
  json.set("status", reason);
  json.set("requestId", requestId);
  json.set("applianceId", applianceId);
  json.set("buttonId", buttonId);
  json.set("deviceId", DEVICE_ID);
  json.set("completedAt", getUnixTime());

  String capResPath = userIRCaptureResultPath(requestId);
  if (requestId.startsWith("capture_") && capResPath.length() > 0) {
    Firebase.RTDB.setJSON(&fbdo, capResPath.c_str(), &json);
  }
  Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json);
}

void clearIRCapture() {
  lastIRType = CAP_NONE;
  lastIRProtocol = decode_type_t::UNKNOWN;
  lastIRSimpleValue = 0;
  lastIRBits = 0;
  lastIRStateLength = 0;
  lastIRRawLength = 0;
  lastIRDatabaseProtocol = "";
  lastIRDatabaseAddress = 0;
  lastIRDatabaseCommand = 0;
  lastIRDispatchError = "";
  lastIRFrequency = 38;
  lastIRFrequencyHz = 38000;
  lastIRDutyCycle = 33;

  Serial.println("[IR] Last capture cleared.");

  String path = userIRPath("result");
  if (Firebase.ready() && path.length() > 0) {
    FirebaseJson json;
    json.set("success", true);
    json.set("status", "capture_cleared");
    json.set("deviceId", DEVICE_ID);
    json.set("completedAt", getUnixTime());
    Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json);
  }
}

void printStateHex(uint8_t *state, uint16_t length) {
  Serial.print("[IR] State: ");
  for (uint16_t i = 0; i < length; i++) {
    if (state[i] < 0x10) Serial.print("0");
    Serial.print(state[i], HEX);
    if (i < length - 1) Serial.print(" ");
  }
  Serial.println();
}
// =====================================================
// CC1101 SUB-GHZ RF HARDWARE & RMT FUNCTIONS
// =====================================================
void tuneRFChannel(size_t chanIdx) {
  if (chanIdx >= NUM_CHANNELS) return;
  currentChanIdx = chanIdx;
  setCC1101Rx(SCAN_CHANNELS[chanIdx].mhz);
}

void setCC1101Rx(float freqMhz) {
  currentFreqMhz = freqMhz;
  ELECHOUSE_cc1101.setSidle();
  ELECHOUSE_cc1101.setCCMode(0);
  ELECHOUSE_cc1101.setModulation(2); // ASK/OOK
  ELECHOUSE_cc1101.setMHZ(freqMhz);
  ELECHOUSE_cc1101.setRxBW(RF_RX_BW);

  ELECHOUSE_cc1101.SpiWriteReg(0x08, 0x30); // PKTCTRL0: Async serial
  ELECHOUSE_cc1101.SpiWriteReg(0x02, 0x0D); // IOCFG0: Serial data output

  ELECHOUSE_cc1101.SetRx();
  delay(10);
}

void setCC1101Tx(float freqMhz) {
  ELECHOUSE_cc1101.setSidle();
  ELECHOUSE_cc1101.setCCMode(0);
  ELECHOUSE_cc1101.setModulation(2); // ASK/OOK
  ELECHOUSE_cc1101.setMHZ(freqMhz);
  ELECHOUSE_cc1101.setPA(10);        // +10 dBm max output

  ELECHOUSE_cc1101.SpiWriteReg(0x08, 0x30);
  ELECHOUSE_cc1101.SpiWriteReg(0x02, 0x2E); // IOCFG0: TX serial input

  ELECHOUSE_cc1101.SetTx();
  delay(5);
}

void rfReceiveCallback(uint32_t* data, size_t length, void* argument) {
  if (data == nullptr || length == 0) return;

  portENTER_CRITICAL(&rfMux);
  if (rfQueueCount >= QUEUE_SLOTS) {
    rfDroppedCallbacks++;
    portEXIT_CRITICAL(&rfMux);
    return;
  }

  size_t count = (length > MAX_SYMBOLS) ? MAX_SYMBOLS : length;
  CallbackSlot& slot = rfCallbackQueue[rfQueueHead];
  for (size_t i = 0; i < count; i++) {
    slot.data[i] = data[i];
  }
  slot.length = count;

  rfQueueHead = (rfQueueHead + 1) % QUEUE_SLOTS;
  rfQueueCount++;
  portEXIT_CRITICAL(&rfMux);
}

void clearRFCallbackQueue() {
  portENTER_CRITICAL(&rfMux);
  rfQueueHead = 0;
  rfQueueTail = 0;
  rfQueueCount = 0;
  rfDroppedCallbacks = 0;
  portEXIT_CRITICAL(&rfMux);
}

bool setupRFRMT() {
  if (rfRmt != nullptr) {
    rmtDeinit(rfRmt);
    rfRmt = nullptr;
  }

  pinMode(RF_GDO0, INPUT);
 rfRmt = rmtInit(RF_GDO0, RMT_RX_MODE, RMT_MEM_512);
if (rfRmt == nullptr) return false;

rmtSetTick(rfRmt, RMT_TICK_NS);
rmtSetRxThreshold(rfRmt, 6000);       // Split frames at 6ms gap instead of 16ms
rmtSetFilter(rfRmt, true, 150);       // Filter <150us noise spikes

  return rmtRead(rfRmt, rfReceiveCallback, nullptr);
}

void stopRFRMT() {
  if (rfRmt != nullptr) {
    rmtDeinit(rfRmt);
    rfRmt = nullptr;
  }
  if (cc1101Ready) {
    ELECHOUSE_cc1101.setSidle();
  }
}

void initializeCC1101() {
  Serial.println();
  Serial.println("[CC1101] Initializing Dual-Range RF Scanner...");
  ELECHOUSE_cc1101.setSpiPin(RF_SCK, RF_MISO, RF_MOSI, RF_CS);
  ELECHOUSE_cc1101.Init();

  uint8_t ver = ELECHOUSE_cc1101.SpiReadStatus(0x31); // CC1101 VERSION register
  if (ver == 0x00 || ver == 0xFF) {
    Serial.println("[CC1101] Not detected on SPI.");
    cc1101Ready = false;
    return;
  }

  cc1101Ready = true;
  ELECHOUSE_cc1101.setSidle();
  Serial.print("[CC1101] Ready (Version: 0x");
  Serial.print(ver, HEX);
  Serial.println(").");
  printHeap("CC1101");
}

bool processRFCallback() {
  uint32_t local[MAX_SYMBOLS];
  size_t count = 0;

  portENTER_CRITICAL(&rfMux);
  if (rfQueueCount == 0) {
    portEXIT_CRITICAL(&rfMux);
    return false;
  }
  CallbackSlot& slot = rfCallbackQueue[rfQueueTail];
  count = slot.length;
  for (size_t i = 0; i < count; i++) {
    local[i] = slot.data[i];
  }
  rfQueueTail = (rfQueueTail + 1) % QUEUE_SLOTS;
  rfQueueCount--;
  portEXIT_CRITICAL(&rfMux);

  if (count == 0 || rfFrameCount >= MAX_FRAMES) return false;

  FrameRecord frame = {};
  frame.minPulse = 65535;
  frame.maxPulse = 0;
  frame.rssi = ELECHOUSE_cc1101.getRssi();
  frame.freqMhz = currentFreqMhz;
  frame.freqHz = (uint32_t)(round(currentFreqMhz * 1000000.0));
  frame.hasValidSync = false;

  for (size_t i = 0; i < count; i++) {
    rmt_data_t symbol;
    symbol.val = local[i];

    uint16_t durations[2] = { symbol.duration0, symbol.duration1 };
    uint8_t levels[2] = { symbol.level0, symbol.level1 };

    for (int j = 0; j < 2; j++) {
      uint16_t d = durations[j];
      if (d < MIN_PULSE_US || frame.pulseCount >= MAX_PULSES) continue;

      frame.pulses[frame.pulseCount].level = levels[j];
      frame.pulses[frame.pulseCount].duration = d;
      frame.pulseCount++;
      frame.totalDuration += d;

      if (d < frame.minPulse) frame.minPulse = d;
      if (d > frame.maxPulse) frame.maxPulse = d;

      if (levels[j] == 0 && d >= 4000) {
        frame.hasValidSync = true;
      }
    }
  }

if (frame.pulseCount < 20) return false;

  rfFrames[rfFrameCount++] = frame;
  rfCaptureNumber++;
  rfLastFrameTime = millis();
  return true;
}

int findRFSyncAlignedStart(const FrameRecord& frame, uint16_t expectedDataPulses) {
  if (frame.pulseCount >= expectedDataPulses) {
    if (frame.pulses[0].level == 1 && frame.pulses[1].level == 0) {
      if (frame.pulseCount == expectedDataPulses ||
          (frame.pulseCount >= expectedDataPulses + 2 &&
           frame.pulses[expectedDataPulses + 1].duration >= 3500)) {
        return 0;
      }
    }
  }

  for (size_t i = 0; i + expectedDataPulses < frame.pulseCount; i++) {
    if (frame.pulses[i].level == 0 && frame.pulses[i].duration >= 3500) {
      if (frame.pulses[i + 1].level == 1) {
        return (int)(i + 1);
      }
    }
  }
  return -1;
}

bool decodeOOKProtocols(const FrameRecord& frame, VerifiedButton& out) {
  int startIdx = findRFSyncAlignedStart(frame, 48);
  if (startIdx < 0 || (size_t)(startIdx + 48) > frame.pulseCount) {
    return false;
  }

  char halfBits[24];
  uint32_t teSum = 0;

  for (int b = 0; b < 24; b++) {
    size_t idx = startIdx + (b * 2);
    if (frame.pulses[idx].level != 1 || frame.pulses[idx + 1].level != 0) {
      return false;
    }

    uint16_t hi = frame.pulses[idx].duration;
    uint16_t lo = frame.pulses[idx + 1].duration;

    if (lo >= hi * 2 && lo <= (uint16_t)(hi * 4.8f)) {
      halfBits[b] = 'S';
      teSum += hi;
    } else if (hi >= lo * 2 && hi <= (uint16_t)(lo * 4.8f)) {
      halfBits[b] = 'L';
      teSum += lo;
    } else {
      return false;
    }
  }

  uint16_t avgTe = teSum / 24;

  bool validPt2262 = true;
  String triState = "";
  bool hasFloatingBit = false;

  for (int t = 0; t < 12; t++) {
    char first  = halfBits[t * 2];
    char second = halfBits[t * 2 + 1];

    if (first == 'S' && second == 'S') {
      triState += '0';
    } else if (first == 'L' && second == 'L') {
      triState += '1';
    } else if (first == 'S' && second == 'L') {
      triState += 'F';
      hasFloatingBit = true;
    } else {
      validPt2262 = false;
      break;
    }
  }

  if (validPt2262 && hasFloatingBit) {
    out.captureType = "decoded";
    out.protocol = "PT2262";
    out.bitLength = 12;
    out.te = avgTe;
    out.encodedValue = triState;
    return true;
  }

  uint32_t binaryVal = 0;
  for (int b = 0; b < 24; b++) {
    binaryVal = (binaryVal << 1) | ((halfBits[b] == 'L') ? 1 : 0);
  }

  char hexBuf[10];
  snprintf(hexBuf, sizeof(hexBuf), "%06lX", (unsigned long)binaryVal);

  out.captureType = "decoded";
  out.protocol = "EV1527";
  out.bitLength = 24;
  out.te = avgTe;
  out.encodedValue = String(hexBuf);
  return true;
}

void evaluateAndBuildRFButton() {
  savedRFButton = VerifiedButton();
  if (rfFrameCount == 0) return;

  size_t modalCount = 0;
  size_t bestFrequency = 0;
  float rssiSum = 0;
  float maxRssi = -120.0;

  for (size_t i = 0; i < rfFrameCount; i++) {
    rssiSum += rfFrames[i].rssi;
    if (rfFrames[i].rssi > maxRssi) maxRssi = rfFrames[i].rssi;

    if (!rfFrames[i].hasValidSync && rfFrameCount > 1) continue;

   size_t matches = 0;
    for (size_t j = 0; j < rfFrameCount; j++) {
      int diff = abs((int)rfFrames[j].pulseCount - (int)rfFrames[i].pulseCount);
      if (diff <= 2) matches++;
    }
    if (matches > bestFrequency) {
      bestFrequency = matches;
      modalCount = rfFrames[i].pulseCount;
    }
  }

  if (modalCount == 0) {
    modalCount = rfFrames[0].pulseCount;
    bestFrequency = 1;
  }

  int chosenIdx = -1;
  float chosenRssi = -120.0;
  for (size_t i = 0; i < rfFrameCount; i++) {
    if (rfFrames[i].pulseCount == modalCount) {
      if (chosenIdx == -1 || rfFrames[i].rssi > chosenRssi) {
        chosenIdx = (int)i;
        chosenRssi = rfFrames[i].rssi;
      }
    }
  }

  if (chosenIdx < 0) return;
  const FrameRecord& chosen = rfFrames[chosenIdx];

  savedRFButton.valid = true;
  savedRFButton.frequencyMhz = chosen.freqMhz;
  savedRFButton.frequencyHz  = chosen.freqHz;
  savedRFButton.preset = "AM650";
  savedRFButton.repeat = (bestFrequency >= 4 && bestFrequency <= 16) ? bestFrequency : 8;
  savedRFButton.avgRssi = rssiSum / rfFrameCount;
  savedRFButton.peakRssi = maxRssi;
  savedRFButton.consensusCount = bestFrequency;

  uint16_t len = (chosen.pulseCount > MAX_PULSES) ? MAX_PULSES : chosen.pulseCount;
  for (uint16_t i = 0; i < len; i++) {
    int32_t d = (int32_t)chosen.pulses[i].duration;
    savedRFButton.rawTimings[i] = (chosen.pulses[i].level == 1) ? d : -d;
  }
  savedRFButton.rawLength = len;

  if (!decodeOOKProtocols(chosen, savedRFButton)) {
    savedRFButton.captureType = "raw";
    savedRFButton.protocol = "RAW";
  }

bool hasConsensus = (bestFrequency >= 2) || (savedRFButton.valid && savedRFButton.rawLength >= 20 && bestFrequency >= 1);
  bool noDrops      = (rfDroppedCallbacks == 0);

  if (hasConsensus && noDrops) {
    savedRFButton.captureComplete = true;
    savedRFButton.captureQuality = (bestFrequency >= 2) ? "verified_complete" : "single_frame_clean";
  } else {
    savedRFButton.captureComplete = false;
    savedRFButton.captureQuality = "partial_or_noisy";
  }
}

void resetRFLearning() {
  rfFrameCount = 0;
  rfLearning = false;
  frequencyLocked = false;
  rfCaptureStartedAt = 0;
  clearRFCallbackQueue();
}

// =====================================================
// FIREBASE RF COMMAND POLLING & HANDLERS
// =====================================================
void checkRFCommands() {
  if (activeUserUid.length() == 0) return;
  // Commands are isolated inside the currently active user's workspace.
  String capPath = userDevicePath("rf", "commands/capture");
  if (Firebase.RTDB.getJSON(&fbdo, capPath.c_str())) {
    FirebaseJson &json = fbdo.jsonObject();
    FirebaseJsonData reqIdData, remoteIdData, buttonIdData, buttonNameData, uidData, freqData, timeoutData;

    json.get(reqIdData, "request_id");
    if (!reqIdData.success) json.get(reqIdData, "requestId");

    String reqId = reqIdData.success ? reqIdData.stringValue : "";
    reqId.trim();

    if (reqId.length() > 0 && reqId != lastProcessedRFCaptureId) {
      lastProcessedRFCaptureId = reqId;
      Firebase.RTDB.deleteNode(&fbdo, capPath.c_str());

      json.get(remoteIdData, "remote_id");
      json.get(buttonIdData, "button_id");
      json.get(buttonNameData, "button_name");
      json.get(uidData, "uid");
      json.get(freqData, "frequency_hz");
      json.get(timeoutData, "timeout_ms");

      String remoteId = remoteIdData.success ? remoteIdData.stringValue : "remote_01";
      String buttonId = buttonIdData.success ? buttonIdData.stringValue : "button_01";
      String buttonName = buttonNameData.success ? buttonNameData.stringValue : "Button";

      if (!cc1101Ready) {
        uploadRFCaptureFailure(reqId, remoteId, buttonId, buttonName, "CC1101 RF module not detected.");
        return;
      }

      activeRFReq.active     = true;
      activeRFReq.requestId  = reqId;
      activeRFReq.remoteId   = remoteId;
      activeRFReq.buttonId   = buttonId;
      activeRFReq.buttonName = buttonName;
      activeRFReq.uid        = activeUserUid;
      activeRFReq.timeoutMs  = timeoutData.success ? (uint32_t)timeoutData.intValue : 20000;
      activeRFReq.startedAt  = millis();

      resetRFLearning();

      uint32_t reqFreqHz = freqData.success ? (uint32_t)freqData.intValue : 0;
      if (reqFreqHz >= 300000000UL && reqFreqHz <= 928000000UL) {
        rfFixedFrequency = true;
        frequencyLocked = true;
        setCC1101Rx(reqFreqHz / 1000000.0f);
      } else {
        rfFixedFrequency = false;
        currentScanMode = SCAN_ALL_RANGES;
        currentChanIdx = 1;
        setCC1101Rx(SCAN_CHANNELS[currentChanIdx].mhz);
      }

      if (!setupRFRMT()) {
        stopRFRMT();
        activeRFReq.active = false;
        uploadRFCaptureFailure(reqId, remoteId, buttonId, buttonName, "RMT RX initialization failed.");
        return;
      }

      rfMode = RF_CAPTURING;
      lastHopMs = millis();
      Serial.println();
      Serial.println("[RF] Capture command received from Flutter!");
      Serial.print("[RF] Request ID: "); Serial.println(reqId);
      return;
    }
  }

  // 2. Check the active user's transmit command.
  String txPath = userDevicePath("rf", "commands/transmit");
  if (Firebase.RTDB.getJSON(&fbdo, txPath.c_str())) {
    FirebaseJson &json = fbdo.jsonObject();
    FirebaseJsonData reqIdData;
    json.get(reqIdData, "request_id");
    if (!reqIdData.success) json.get(reqIdData, "requestId");

    String reqId = reqIdData.success ? reqIdData.stringValue : "";
    reqId.trim();

    if (reqId.length() > 0 && reqId != lastProcessedRFTransmitId) {
      lastProcessedRFTransmitId = reqId;
      // Copy JSON string before deleting node so fbdo buffer isn't overwritten
      String rawJsonStr;
      json.toString(rawJsonStr);
      Firebase.RTDB.deleteNode(&fbdo, txPath.c_str());

      FirebaseJson txJson;
      txJson.setJsonData(rawJsonStr);
      executeRFTransmit(txJson);
    }
  }
}

void serviceRFCapture() {
  if (!activeRFReq.active) {
    stopRFRMT();
    rfMode = RF_IDLE;
    return;
  }

  // Auto-hop ONLY when RSSI is below threshold (exact standalone behavior)
  if (!rfLearning && !frequencyLocked && !rfFixedFrequency) {
    float rssi = ELECHOUSE_cc1101.getRssi();
    if (rssi < RSSI_LOCK_THRESHOLD && (millis() - lastHopMs >= CHANNEL_DWELL_MS)) {
      lastHopMs = millis();
      size_t nextIdx = (currentChanIdx + 1) % NUM_CHANNELS;
      tuneRFChannel(nextIdx);
      clearRFCallbackQueue();
    }
  }

  // Ingest incoming RMT frames (requires >= 20 pulses, so stray static is ignored)
  if (processRFCallback()) {
    if (!rfLearning) {
      rfLearning = true;
      frequencyLocked = true;
      rfCaptureStartedAt = millis();
      Serial.print("[RF] Capturing frames on ");
      Serial.print(currentFreqMhz, 2);
      Serial.println(" MHz...");
    }
    Serial.print("[RF] Frame "); Serial.print(rfFrameCount);
    Serial.print(" | Band: "); Serial.print(rfFrames[rfFrameCount - 1].freqMhz, 2);
    Serial.print(" MHz | Pulses: "); Serial.println(rfFrames[rfFrameCount - 1].pulseCount);
  }

  // Finalize after silence gap
  if (rfLearning && (millis() - rfLastFrameTime >= RF_SILENCE_TIMEOUT)) {
    finalizeRFCapture();
    stopRFRMT();
    resetRFLearning();
    rfMode = RF_IDLE;
    return;
  }

  // Safety max burst window (5s once signal starts)
  if (rfLearning && (millis() - rfCaptureStartedAt >= 5000)) {
    finalizeRFCapture();
    stopRFRMT();
    resetRFLearning();
    rfMode = RF_IDLE;
    return;
  }

  // Overall command timeout waiting for user to press button
  if (!rfLearning && (millis() - activeRFReq.startedAt >= activeRFReq.timeoutMs)) {
    Serial.println("[RF] Capture command timed out.");
    stopRFRMT();
    resetRFLearning();
    rfMode = RF_IDLE;
    uploadRFCaptureFailure(
      activeRFReq.requestId,
      activeRFReq.remoteId,
      activeRFReq.buttonId,
      activeRFReq.buttonName,
      "Timed out waiting for RF button press."
    );
    activeRFReq.active = false;
  }
}
void finalizeRFCapture() {
  evaluateAndBuildRFButton();
  uint32_t captureFinishedAt = millis();

  bool isDecoded      = (savedRFButton.captureType == "decoded");
  uint16_t rawLen     = isDecoded ? 0 : savedRFButton.rawLength;
  uint16_t chunkCount = (rawLen > 0) ? ((rawLen + RAW_CHUNK_SIZE - 1) / RAW_CHUNK_SIZE) : 0;
  uint16_t chunkSize  = (rawLen > 0) ? RAW_CHUNK_SIZE : 0;
  String rawRef       = (rawLen > 0)
                        ? ("users/" + activeRFReq.uid + "/rf_raw_data/" + activeRFReq.remoteId + "/" + activeRFReq.buttonId)
                        : "";

  // Upload RAW chunks if needed
  if (rawLen > 0 && Firebase.ready()) {
    for (uint16_t c = 0; c < chunkCount; c++) {
      uint16_t startIdx = c * RAW_CHUNK_SIZE;
      uint16_t endIdx   = min((uint16_t)(startIdx + RAW_CHUNK_SIZE), rawLen);

      FirebaseJsonArray arr;
      for (uint16_t i = startIdx; i < endIdx; i++) {
        arr.add((int)savedRFButton.rawTimings[i]);
      }
      String chunkPath = "/" + rawRef + "/chunks/" + String(c);
      Firebase.RTDB.setArray(&fbdo, chunkPath.c_str(), &arr);
    }
  }

  FirebaseJson doc;
  doc.set("remote_id", activeRFReq.remoteId);
  doc.set("button_id", activeRFReq.buttonId);
  doc.set("button_name", activeRFReq.buttonName);
  doc.set("request_id", activeRFReq.requestId);
  doc.set("status", savedRFButton.captureComplete ? "success" : "error");
  if (!savedRFButton.captureComplete) {
    doc.set("message", "Frames: " + String(rfFrameCount) +
                       ", Consensus: " + String(savedRFButton.consensusCount) +
                       ", Drops: " + String(rfDroppedCallbacks) +
                       ", Peak RSSI: " + String(savedRFButton.peakRssi, 1) + " dBm");
  }

  doc.set("capture_id", (int)rfCaptureNumber);
  doc.set("capture_type", savedRFButton.captureType);
  doc.set("protocol", savedRFButton.protocol);
  doc.set("frequency_mhz", (double)savedRFButton.frequencyMhz);
  doc.set("frequency_hz", (int)savedRFButton.frequencyHz);
  doc.set("preset", savedRFButton.preset);
  doc.set("modulation", "OOK");
  doc.set("rx_bandwidth_khz", RF_RX_BW);
  doc.set("decoded_value_available", isDecoded);
  doc.set("bit", savedRFButton.bitLength);
  doc.set("value", savedRFButton.encodedValue);
  doc.set("repeat", savedRFButton.repeat);
  doc.set("te", savedRFButton.te);

  doc.set("raw_length", rawLen);
  doc.set("raw_data_length", rawLen);
  doc.set("raw_chunk_count", chunkCount);
  doc.set("raw_chunk_size", chunkSize);
  doc.set("raw_data_ref", rawRef);

  doc.set("frame_count", (int)rfFrameCount);
  doc.set("consensus_frames", (int)savedRFButton.consensusCount);
  doc.set("average_rssi_dbm", (double)savedRFButton.avgRssi);
  doc.set("strongest_rssi_dbm", (double)savedRFButton.peakRssi);
  doc.set("dropped_callbacks", (int)rfDroppedCallbacks);
  doc.set("capture_duration_ms", (int)(captureFinishedAt - rfCaptureStartedAt));
  doc.set("capture_quality", savedRFButton.captureQuality);
  doc.set("capture_complete", savedRFButton.captureComplete);

  FirebaseJson meta;
  meta.set("modulation", "OOK");
  meta.set("source", "CC1101");
  meta.set("captured_at", (int)captureFinishedAt);
  doc.set("metadata", meta);

 if (Firebase.ready()) {
  String keyedPath = userDevicePath("rf", "captureResults/" + activeRFReq.requestId);
  Firebase.RTDB.setJSON(&fbdo, keyedPath.c_str(), &doc);
  Serial.println("[RF] Published captureResults to Firebase.");
}

  activeRFReq.active = false;
}

void uploadRFCaptureFailure(
  const String &requestId,
  const String &remoteId,
  const String &buttonId,
  const String &buttonName,
  const String &message
) {
  if (!Firebase.ready()) return;

  FirebaseJson doc;
  doc.set("request_id", requestId);
  doc.set("remote_id", remoteId);
  doc.set("button_id", buttonId);
  doc.set("button_name", buttonName);
  doc.set("status", "error");
  doc.set("message", message);
  doc.set("capture_complete", false);

String keyedPath = userDevicePath("rf", "captureResults/" + requestId);
Firebase.RTDB.setJSON(&fbdo, keyedPath.c_str(), &doc);
}

// =====================================================
// RF TRANSMIT / REPLAY HANDLER (DECODED & RAW)
// =====================================================
size_t buildPulsesFromDecoded(
  const String &protocol,
  const String &valueStr,
  uint16_t bitLen,
  uint16_t te,
  int32_t *outPulses,
  size_t maxPulses
) {
  if (te == 0) te = 350;
  size_t idx = 0;

  String proto = protocol;
  proto.trim();
  proto.toUpperCase();

  if (proto == "PT2262") {
    // 12 tri-state symbols ('0', '1', 'F') -> 24 half-bits -> 48 pulses + sync
    String trits = valueStr;
    trits.trim();
    trits.toUpperCase();
    for (size_t t = 0; t < trits.length() && idx + 4 <= maxPulses; t++) {
      char sym = trits[t];
      char h1 = 'S', h2 = 'S';
      if (sym == '1') { h1 = 'L'; h2 = 'L'; }
      else if (sym == 'F') { h1 = 'S'; h2 = 'L'; }

      outPulses[idx++] = (h1 == 'L') ? (te * 3) : te;
      outPulses[idx++] = (h1 == 'L') ? -te : -(te * 3);
      outPulses[idx++] = (h2 == 'L') ? (te * 3) : te;
      outPulses[idx++] = (h2 == 'L') ? -te : -(te * 3);
    }
  } else {
    // Standard OOK / EV1527 / Princeton hex payload
    uint16_t bits = (bitLen > 0 && bitLen <= 64) ? bitLen : 24;
    uint64_t val = hexToUint64(valueStr);

    for (int b = bits - 1; b >= 0 && idx + 2 <= maxPulses; b--) {
      bool one = ((val >> b) & 1ULL) != 0;
      if (one) {
        outPulses[idx++] = te * 3;
        outPulses[idx++] = -te;
      } else {
        outPulses[idx++] = te;
        outPulses[idx++] = -(te * 3);
      }
    }
  }

  // Append sync pulse (1 te high, 31 te low)
  if (idx + 2 <= maxPulses) {
    outPulses[idx++] = te;
    outPulses[idx++] = -(int32_t)min((uint32_t)32000, (uint32_t)te * 31);
  }

  return idx;
}

void executeRFTransmit(FirebaseJson &json) {
  FirebaseJsonData reqIdData, capTypeData, protoData, freqHzData, freqMhzData;
  FirebaseJsonData bitData, valData, repData, teData, rawRefData, rawLenData, chunkCountData;

  json.get(reqIdData, "request_id");
  if (!reqIdData.success) json.get(reqIdData, "requestId");
  String requestId = reqIdData.success ? reqIdData.stringValue : "";

  if (!cc1101Ready) {
    uploadRFTransmitResult(requestId, false, "CC1101 RF module not detected.");
    return;
  }

  json.get(capTypeData, "capture_type");
  json.get(protoData, "protocol");
  json.get(freqHzData, "frequency_hz");
  if (!freqHzData.success) json.get(freqHzData, "frequency");
  json.get(freqMhzData, "frequency_mhz");
  json.get(bitData, "bit");
  json.get(valData, "value");
  json.get(repData, "repeat");
  json.get(teData, "te");
  json.get(rawRefData, "raw_data_ref");
  json.get(rawLenData, "raw_length");
  json.get(chunkCountData, "raw_chunk_count");

  float freqMhz = 433.92f;
  if (freqHzData.success && freqHzData.intValue > 0) {
    freqMhz = freqHzData.intValue / 1000000.0f;
  } else if (freqMhzData.success && freqMhzData.floatValue > 0) {
    freqMhz = freqMhzData.floatValue;
  }

  String capType = capTypeData.success ? capTypeData.stringValue : "decoded";
  capType.trim();
  capType.toLowerCase();

  String protocol = protoData.success ? protoData.stringValue : "EV1527";
  String valStr = valData.success ? valData.stringValue : "";
  uint16_t bits = bitData.success ? (uint16_t)bitData.intValue : 24;
  uint16_t te = teData.success ? (uint16_t)teData.intValue : 350;
  uint16_t repeats = (repData.success && repData.intValue > 0) ? (uint16_t)repData.intValue : 6;
  if (repeats > 20) repeats = 20;

  int32_t txPulses[MAX_PULSES];
  size_t pulseCount = 0;

  if (capType == "raw") {
    String rawRef = rawRefData.success ? rawRefData.stringValue : "";
    uint16_t chunkCount = chunkCountData.success ? (uint16_t)chunkCountData.intValue : 1;
    if (chunkCount == 0) chunkCount = 1;

    if (rawRef.length() == 0) {
      uploadRFTransmitResult(requestId, false, "Missing raw_data_ref for RAW RF replay.");
      return;
    }

    for (uint16_t c = 0; c < chunkCount && pulseCount < MAX_PULSES; c++) {
      String chunkPath = "/" + rawRef + "/chunks/" + String(c);
      if (Firebase.RTDB.getArray(&fbdo, chunkPath.c_str())) {
        FirebaseJsonArray &arr = fbdo.jsonArray();
        for (size_t i = 0; i < arr.size() && pulseCount < MAX_PULSES; i++) {
          FirebaseJsonData item;
          arr.get(item, i);
          txPulses[pulseCount++] = (int32_t)item.intValue;
        }
      }
    }

    if (pulseCount == 0) {
      uploadRFTransmitResult(requestId, false, "Failed to load RAW RF timing chunks.");
      return;
    }
  } else {
    if (valStr.length() == 0) {
      uploadRFTransmitResult(requestId, false, "Missing decoded signal value for RF replay.");
      return;
    }
    pulseCount = buildPulsesFromDecoded(protocol, valStr, bits, te, txPulses, MAX_PULSES);
  }

  if (pulseCount == 0) {
    uploadRFTransmitResult(requestId, false, "Unable to construct RF waveform.");
    return;
  }

  rfMode = RF_TRANSMITTING;
  stopRFRMT();
  setCC1101Tx(freqMhz);

  rmt_obj_t* txRmt = rmtInit(RF_GDO0, RMT_TX_MODE, RMT_MEM_256);
  if (txRmt == nullptr) {
    ELECHOUSE_cc1101.setSidle();
    rfMode = RF_IDLE;
    uploadRFTransmitResult(requestId, false, "RMT TX initialization failed.");
    return;
  }

  rmtSetTick(txRmt, RMT_TICK_NS);

  size_t symbolCount = (pulseCount + 1) / 2;
  if (symbolCount > MAX_SYMBOLS) symbolCount = MAX_SYMBOLS;
  rmt_data_t txSymbols[MAX_SYMBOLS];

  for (size_t s = 0; s < symbolCount; s++) {
    size_t i0 = s * 2;
    size_t i1 = i0 + 1;

    int32_t d0 = txPulses[i0];
    txSymbols[s].level0 = (d0 > 0) ? 1 : 0;
    txSymbols[s].duration0 = (uint16_t)min((int32_t)32767, abs(d0));

    if (i1 < pulseCount) {
      int32_t d1 = txPulses[i1];
      txSymbols[s].level1 = (d1 > 0) ? 1 : 0;
      txSymbols[s].duration1 = (uint16_t)min((int32_t)32767, abs(d1));
    } else {
      txSymbols[s].level1 = 0;
      txSymbols[s].duration1 = 10000;
    }
  }

  for (uint16_t r = 0; r < repeats; r++) {
    rmtWriteBlocking(txRmt, txSymbols, symbolCount);
    delay(10);
  }

  rmtDeinit(txRmt);
  ELECHOUSE_cc1101.setSidle();
  rfMode = RF_IDLE;

  String msg = "RF signal transmitted on " + String(freqMhz, 2) + " MHz (" + protocol + ").";
  Serial.println("[RF] " + msg);
  uploadRFTransmitResult(requestId, true, msg);
}

void uploadRFTransmitResult(const String &requestId, bool success, const String &message) {
  if (!Firebase.ready()) return;

  FirebaseJson res;
  res.set("request_id", requestId);
  res.set("status", success ? "success" : "failed");
  res.set("success", success);
  res.set("message", message);
  res.set("device_id", DEVICE_ID);
  res.set("completed_at", (int)getUnixTime());

  String path = userDevicePath("rf", "transmitResults");
  Firebase.RTDB.setJSON(&fbdo, path.c_str(), &res);
}
// =====================================================
// SUB-GHZ RF PASSIVE ANOMALY DETECTION
// =====================================================
void checkRFAnomaly() {
  if (!cc1101Ready) return;

  // If no signal is currently locked, hop to the next channel and start RX
  if (rfAnomalyHits == 0) {
    rfAnomalyLockedFreq = SCAN_CHANNELS[rfAnomalyChanIdx].mhz;
    rfAnomalyChanIdx = (rfAnomalyChanIdx + 1) % NUM_CHANNELS;

    ELECHOUSE_cc1101.setSidle();
    ELECHOUSE_cc1101.setCCMode(0);
    ELECHOUSE_cc1101.setModulation(2);
    ELECHOUSE_cc1101.setMHZ(rfAnomalyLockedFreq);
    ELECHOUSE_cc1101.setRxBW(RF_RX_BW);
    ELECHOUSE_cc1101.SetRx();
    delay(3);
  }

  float rssi = ELECHOUSE_cc1101.getRssi();

  if (rssi >= RF_ANOMALY_RSSI_THRESHOLD) {
    rfAnomalyHits++;
    // Wait for 2 consecutive checks (~80ms apart) to confirm a real carrier burst
    if (rfAnomalyHits < 2) {
      return;
    }

    rfAnomalyHits = 0;
    ELECHOUSE_cc1101.setSidle();

    if (millis() - lastRFAnomalyTime < RF_ANOMALY_COOLDOWN) {
      return;
    }
    lastRFAnomalyTime = millis();

    Serial.println();
    Serial.println("[ANOMALY] Unexpected Sub-GHz RF burst detected!");
    Serial.print("[ANOMALY] Band: "); Serial.print(rfAnomalyLockedFreq, 2);
    Serial.print(" MHz | RSSI: "); Serial.print(rssi, 1); Serial.println(" dBm");

    uploadRFAnomaly(rfAnomalyLockedFreq, rssi);
  } else {
    rfAnomalyHits = 0;
    ELECHOUSE_cc1101.setSidle();
  }
}

void uploadRFAnomaly(float freqMhz, float rssi) {
  if (!Firebase.ready()) return;

  String eventId = "rf_" + String(getUnixTime()) + "_" + String(random(1000, 9999));

  FirebaseJson json;
  json.set("eventId", eventId);
  json.set("type", "rf_unexpected_transmission");
  json.set("module", "RF/SubGHz");
  json.set("deviceId", DEVICE_ID);
  json.set("severity", "high");
  json.set("description", "Strong unexpected Sub-GHz RF carrier burst detected while no RF capture or transmit was active.");
  json.set("frequencyMhz", (double)freqMhz);
  json.set("rssiDbm", (double)rssi);
  json.set("modulation", "OOK");
  json.set("source", "CC1101");
  json.set("timestamp", getUnixTime());
  json.set("acknowledged", false);
  json.set("requiresInvestigation", true);

  String path = getAnomalyPath(eventId);
  if (path.length() == 0) return;

  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json)) {
    Serial.print("[ANOMALY] RF event uploaded: ");
    Serial.println(eventId);
  }
}

// =====================================================
// NVS LOCAL STORAGE OPERATIONS (SAVE / LOAD / DELETE)
// =====================================================
void loadAllLocalSlots() {
  localPrefs.begin("cp_local", true);
  for (int i = 0; i < MAX_LOCAL_SLOTS; i++) {
    String key = "slot_" + String(i + 1);
    String raw = localPrefs.getString(key.c_str(), "");
    localSlots[i].id = i + 1;
    if (raw.length() == 0) {
      localSlots[i].used = false;
      localSlots[i].protocol = "";
      localSlots[i].subType = "";
      localSlots[i].protoName = "";
      localSlots[i].label = "";
      localSlots[i].payload = "";
      localSlots[i].bits = 0;
      localSlots[i].freqHz = 0;
      localSlots[i].te = 0;
    } else {
      DynamicJsonDocument doc(2048);
      if (!deserializeJson(doc, raw)) {
        localSlots[i].used = true;
        localSlots[i].protocol  = doc["proto"]     | "UNK";
        localSlots[i].subType   = doc["subType"]   | "";
        localSlots[i].protoName = doc["protoName"] | "";
        localSlots[i].label     = doc["label"]     | "Signal";
        localSlots[i].payload   = doc["payload"]   | "";
        localSlots[i].bits      = doc["bits"]      | 0;
        localSlots[i].freqHz    = doc["freqHz"]    | 0;
        localSlots[i].te        = doc["te"]        | 0;
      } else {
        localSlots[i].used = false;
      }
    }
  }
  localPrefs.end();
}

int saveLocalSlot(const LocalSignalSlot &newSlot) {
  int targetIdx = -1;
  for (int i = 0; i < MAX_LOCAL_SLOTS; i++) {
    if (!localSlots[i].used) {
      targetIdx = i;
      break;
    }
  }
  if (targetIdx == -1) targetIdx = 0; // Overwrite slot #1 if all 10 are full

  DynamicJsonDocument doc(2048);
  doc["proto"]     = newSlot.protocol;
  doc["subType"]   = newSlot.subType;
  doc["protoName"] = newSlot.protoName;
  doc["label"]     = newSlot.label;
  doc["payload"]   = newSlot.payload;
  doc["bits"]      = newSlot.bits;
  doc["freqHz"]    = newSlot.freqHz;
  doc["te"]        = newSlot.te;

  String serialized;
  serializeJson(doc, serialized);

  localPrefs.begin("cp_local", false);
  String key = "slot_" + String(targetIdx + 1);
  localPrefs.putString(key.c_str(), serialized);
  localPrefs.end();

  localSlots[targetIdx] = newSlot;
  localSlots[targetIdx].id = targetIdx + 1;
  localSlots[targetIdx].used = true;

  return targetIdx + 1;
}

void clearAllLocalSlots() {
  localPrefs.begin("cp_local", false);
  localPrefs.clear();
  localPrefs.end();

  for (int i = 0; i < MAX_LOCAL_SLOTS; i++) {
    localSlots[i].used = false;
    localSlots[i].protocol = "";
    localSlots[i].subType = "";
    localSlots[i].protoName = "";
    localSlots[i].label = "";
    localSlots[i].payload = "";
    localSlots[i].bits = 0;
    localSlots[i].freqHz = 0;
    localSlots[i].te = 0;
  }
}

int countUsedSlots() {
  int count = 0;
  for (int i = 0; i < MAX_LOCAL_SLOTS; i++) {
    if (localSlots[i].used) count++;
  }
  return count;
}

// =====================================================
// REAL HARDWARE CAPTURE & REPLAY FOR LOCAL UI
// =====================================================
void startLocalHardwareCapture(int protoIdx) {
  localCaptureActive = true;
  localCaptureStart = millis();

  if (protoIdx == 0) {
    irrecv.resume();
    Serial.println("[LOCAL-IR] Listening for IR remote...");
  } 
  else if (protoIdx == 1) {
    if (!cc1101Ready) {
      localCaptureActive = false;
      showStatus("RF Error!", "CC1101 not found");
      return;
    }
    resetRFLearning();
    rfFixedFrequency = false;
    currentScanMode = SCAN_ALL_RANGES;
    currentChanIdx = 1; // Start on 433.92 MHz
    setCC1101Rx(SCAN_CHANNELS[currentChanIdx].mhz);
    if (!setupRFRMT()) {
      stopRFRMT();
      localCaptureActive = false;
      showStatus("RF Error!", "RMT RX failed");
      return;
    }
    lastHopMs = millis();
    Serial.println("[LOCAL-RF] Sweeping 315/433.92 MHz...");
  } 
  else if (protoIdx == 2) {
    if (!pn532Ready) {
      localCaptureActive = false;
      showStatus("RFID Error!", "PN532 not found");
      return;
    }
    nfc.SAMConfig();
    Serial.println("[LOCAL-RFID] Waiting for card tap...");
  }
}

void stopLocalHardwareCapture() {
  if (!localCaptureActive) return;
  if (captureProtocolIdx == 0) {
    irrecv.resume();
  } else if (captureProtocolIdx == 1) {
    stopRFRMT();
    resetRFLearning();
  }
  localCaptureActive = false;
}

void serviceLocalHardwareCapture() {
  if (!localCaptureActive) return;

  if (millis() - localCaptureStart >= LOCAL_CAPTURE_TIMEOUT_MS) {
    stopLocalHardwareCapture();
    showStatus("Timed Out!", "No signal detected");
    return;
  }

  // ---------------------------------------------------
  // 0: REAL INFRARED CAPTURE
  // ---------------------------------------------------
  if (captureProtocolIdx == 0) {
    if (irrecv.decode(&irResults)) {
      bool isKnown = (irResults.decode_type != decode_type_t::UNKNOWN &&
                      irResults.decode_type != decode_type_t::UNUSED);
      if (irResults.repeat || (!isKnown && irResults.rawlen < 16)) {
        irrecv.resume();
        return;
      }

      LocalSignalSlot slot;
      slot.protocol = "IR";
      slot.freqHz = 38000;
      slot.te = 0;

      if (isKnown && !hasACState(irResults.decode_type)) {
        String pName = typeToString(irResults.decode_type, false);
        slot.subType   = "simple";
        slot.protoName = pName;
        slot.payload   = uint64ToHex(irResults.value);
        slot.bits      = irResults.bits;
        slot.label     = pName.substring(0, 8);
      } else {
        uint16_t rawLen = (irResults.rawlen > 1) ? (irResults.rawlen - 1) : 0;
        if (rawLen > 150) rawLen = 150;
        String rawStr = "";
        for (uint16_t i = 0; i < rawLen; i++) {
          if (i > 0) rawStr += ",";
          rawStr += String((uint32_t)irResults.rawbuf[i + 1] * (uint32_t)kRawTick);
        }
        slot.subType   = "raw";
        slot.protoName = "RAW";
        slot.payload   = rawStr;
        slot.bits      = rawLen;
        slot.label     = "RAW_" + String(rawLen);
      }

      irrecv.resume();
      localCaptureActive = false;
      int savedId = saveLocalSlot(slot);
      Serial.printf("[LOCAL-IR] Saved %s (%s) to slot #%02d\n",
                    slot.protoName.c_str(), slot.payload.c_str(), savedId);
      showStatus("IR Saved! #" + String(savedId), slot.label);
    }
  }

  // ---------------------------------------------------
  // 1: REAL SUB-GHZ RF CAPTURE (CC1101 + RMT)
  // ---------------------------------------------------
  else if (captureProtocolIdx == 1) {
    if (!rfLearning && !frequencyLocked) {
      float rssi = ELECHOUSE_cc1101.getRssi();
      if (rssi < RSSI_LOCK_THRESHOLD && (millis() - lastHopMs >= CHANNEL_DWELL_MS)) {
        lastHopMs = millis();
        size_t nextIdx = (currentChanIdx + 1) % NUM_CHANNELS;
        tuneRFChannel(nextIdx);
        clearRFCallbackQueue();
      }
    }

    if (processRFCallback()) {
      if (!rfLearning) {
        rfLearning = true;
        frequencyLocked = true;
        rfCaptureStartedAt = millis();
        Serial.printf("[LOCAL-RF] Signal locked on %.2f MHz\n", currentFreqMhz);
      }
    }

    if (rfLearning && ((millis() - rfLastFrameTime >= RF_SILENCE_TIMEOUT) ||
                       (millis() - rfCaptureStartedAt >= 4000))) {
      evaluateAndBuildRFButton();
      stopRFRMT();
      localCaptureActive = false;

      if (!savedRFButton.valid) {
        resetRFLearning();
        showStatus("RF Failed!", "Weak/noisy signal");
        return;
      }

      LocalSignalSlot slot;
      slot.protocol  = "RF";
      slot.protoName = savedRFButton.protocol;
      slot.freqHz    = savedRFButton.frequencyHz;
      slot.bits      = savedRFButton.bitLength;
      slot.te        = savedRFButton.te;

      if (savedRFButton.captureType == "decoded") {
        slot.subType = "decoded";
        slot.payload = savedRFButton.encodedValue;
        slot.label   = savedRFButton.protocol + "_" + savedRFButton.encodedValue.substring(0, 4);
      } else {
        slot.subType = "raw";
        uint16_t maxSave = min((uint16_t)150, savedRFButton.rawLength);
        String rawStr = "";
        for (uint16_t i = 0; i < maxSave; i++) {
          if (i > 0) rawStr += ",";
          rawStr += String(savedRFButton.rawTimings[i]);
        }
        slot.payload = rawStr;
        slot.label   = String((int)round(savedRFButton.frequencyMhz)) + "M_RAW";
      }

      resetRFLearning();
      int savedId = saveLocalSlot(slot);
      Serial.printf("[LOCAL-RF] Saved %s to slot #%02d\n", slot.label.c_str(), savedId);
      showStatus("RF Saved! #" + String(savedId), slot.label);
    }
  }

  // ---------------------------------------------------
  // 2: REAL RFID / NFC CAPTURE (PN532)
  // ---------------------------------------------------
  else if (captureProtocolIdx == 2) {
    uint8_t uid[10];
    uint8_t uidLength = 0;
    if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &uidLength, 50)) {
      String uidStr = uidToString(uid, uidLength);
      String shortUid = uidStr;
      shortUid.replace(" ", "");

      LocalSignalSlot slot;
      slot.protocol  = "RFID";
      slot.subType   = "ISO14443A";
      slot.protoName = "MIFARE";
      slot.payload   = uidStr;
      slot.bits      = uidLength * 8;
      slot.freqHz    = 13560000;
      slot.te        = 0;
      slot.label     = shortUid.substring(0, 8);

      localCaptureActive = false;
      int savedId = saveLocalSlot(slot);
      Serial.printf("[LOCAL-RFID] Saved UID %s to slot #%02d\n", uidStr.c_str(), savedId);
      showStatus("UID Saved! #" + String(savedId), uidStr);
    }
  }
}

void replayLocalSlot(const LocalSignalSlot &slot) {
  Serial.printf("[LOCAL] Replaying #%02d [%s] %s -> %s\n",
                slot.id, slot.protocol.c_str(), slot.protoName.c_str(), slot.payload.c_str());

  // ---------------------------------------------------
  // REPLAY INFRARED
  // ---------------------------------------------------
  if (slot.protocol == "IR") {
    if (slot.subType == "simple") {
      decode_type_t proto = strToDecodeType(slot.protoName.c_str());
      uint64_t val = hexToUint64(slot.payload);
      bool ok = irsend.send(proto, val, slot.bits ? slot.bits : 32);
      showStatus(ok ? "IR Sent!" : "IR Error!", slot.label);
    } else {
      lastIRRawLength = 0;
      int pos = 0;
      while (pos < slot.payload.length() && lastIRRawLength < IR_CAPTURE_BUFFER_SIZE) {
        int comma = slot.payload.indexOf(',', pos);
        String tok = (comma < 0) ? slot.payload.substring(pos) : slot.payload.substring(pos, comma);
        tok.trim();
        if (tok.length() > 0) lastIRRawData[lastIRRawLength++] = (uint32_t)tok.toInt();
        if (comma < 0) break;
        pos = comma + 1;
      }
      lastIRFrequencyHz = slot.freqHz ? slot.freqHz : 38000;
      lastIRDutyCycle = 33;
      bool ok = sendRawTimings32();
      showStatus(ok ? "IR Raw Sent!" : "IR Error!", slot.label);
    }
    irrecv.resume();
  }

  // ---------------------------------------------------
  // REPLAY SUB-GHZ RF
  // ---------------------------------------------------
  else if (slot.protocol == "RF") {
    if (!cc1101Ready) {
      showStatus("RF Error!", "CC1101 not found");
      return;
    }

    int32_t txPulses[MAX_PULSES];
    size_t pulseCount = 0;

    if (slot.subType == "decoded") {
      pulseCount = buildPulsesFromDecoded(slot.protoName, slot.payload, slot.bits, slot.te, txPulses, MAX_PULSES);
    } else {
      int pos = 0;
      while (pos < slot.payload.length() && pulseCount < MAX_PULSES) {
        int comma = slot.payload.indexOf(',', pos);
        String tok = (comma < 0) ? slot.payload.substring(pos) : slot.payload.substring(pos, comma);
        tok.trim();
        if (tok.length() > 0) txPulses[pulseCount++] = (int32_t)tok.toInt();
        if (comma < 0) break;
        pos = comma + 1;
      }
    }

    if (pulseCount == 0) {
      showStatus("RF Error!", "Invalid waveform");
      return;
    }

    float freqMhz = (slot.freqHz > 0) ? (slot.freqHz / 1000000.0f) : 433.92f;
    stopRFRMT();
    setCC1101Tx(freqMhz);

    rmt_obj_t* txRmt = rmtInit(RF_GDO0, RMT_TX_MODE, RMT_MEM_256);
    if (txRmt == nullptr) {
      ELECHOUSE_cc1101.setSidle();
      showStatus("RF Error!", "RMT TX failed");
      return;
    }

    rmtSetTick(txRmt, RMT_TICK_NS);
    size_t symbolCount = (pulseCount + 1) / 2;
    if (symbolCount > MAX_SYMBOLS) symbolCount = MAX_SYMBOLS;
    rmt_data_t txSymbols[MAX_SYMBOLS];

    for (size_t s = 0; s < symbolCount; s++) {
      size_t i0 = s * 2;
      size_t i1 = i0 + 1;
      int32_t d0 = txPulses[i0];
      txSymbols[s].level0 = (d0 > 0) ? 1 : 0;
      txSymbols[s].duration0 = (uint16_t)min((int32_t)32767, abs(d0));

      if (i1 < pulseCount) {
        int32_t d1 = txPulses[i1];
        txSymbols[s].level1 = (d1 > 0) ? 1 : 0;
        txSymbols[s].duration1 = (uint16_t)min((int32_t)32767, abs(d1));
      } else {
        txSymbols[s].level1 = 0;
        txSymbols[s].duration1 = 10000;
      }
    }

    for (uint16_t r = 0; r < 6; r++) {
      rmtWriteBlocking(txRmt, txSymbols, symbolCount);
      delay(10);
    }

    rmtDeinit(txRmt);
    ELECHOUSE_cc1101.setSidle();
    showStatus("RF Transmitted!", String(freqMhz, 2) + " MHz");
  }

  // ---------------------------------------------------
  // EMULATE RFID / NFC UID
  // ---------------------------------------------------
  else if (slot.protocol == "RFID") {
    if (!pn532Ready) {
      showStatus("RFID Error!", "PN532 not found");
      return;
    }
    uint8_t targetUid[4] = { 0 };
    if (!parseUidString(slot.payload, targetUid)) {
      showStatus("RFID Error!", "Only 4B UID supported");
      return;
    }

    if (oledReady) {
      display.clearDisplay();
      display.fillRect(0, 0, SCREEN_WIDTH, 14, SH110X_WHITE);
      display.setTextColor(SH110X_BLACK);
      display.setCursor(4, 3);
      display.print("EMULATING UID...");
      display.setTextColor(SH110X_WHITE);
      display.setCursor(4, 24);
      display.println(slot.payload);
      display.setCursor(4, 42);
      display.println("Tap to reader (5s)");
      display.display();
    }

    uint8_t command[] = {
      0x8C,
      0x04, 0x00, 0x08, 0x00,
      targetUid[0], targetUid[1], targetUid[2],
      0x60,
      0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00
    };

    bool emulated = false;
    unsigned long startEmu = millis();
    while (millis() - startEmu < 5000) {
      if (nfc.tgInitAsTarget(command, sizeof(command), 200) >= 0) {
        emulated = true;
        break;
      }
    }
    nfc.SAMConfig();
    showStatus(emulated ? "UID Emulated!" : "No Reader Found", slot.payload);
  }
}

// =====================================================
// OLED INITIALIZATION & RENDERING (SH1106)
// =====================================================
void initializeOLED() {
  if (!display.begin(OLED_ADDR, true)) {
    Serial.println("[OLED] SH1106 not found at 0x3C! Continuing without display.");
    oledReady = false;
    return;
  }
  oledReady = true;
  display.clearDisplay();
  display.display();
  Serial.println("[OLED] SH1106 Ready at 0x3C.");
}

void showStatus(const String &line1, const String &line2, unsigned long durationMs) {
  statusLine1 = line1;
  statusLine2 = line2;
  statusShowUntil = millis() + durationMs;
  menuState = MENU_STATUS_MSG;
}

void drawHeader(const String &title) {
  display.fillRect(0, 0, SCREEN_WIDTH, 14, SH110X_WHITE);
  display.setTextColor(SH110X_BLACK);
  display.setTextSize(1);
  display.setCursor(4, 3);
  display.print(title);
  display.setTextColor(SH110X_WHITE);
}

void renderOLED() {
  if (!oledReady) return;
  display.clearDisplay();

  if (menuState == MENU_STATUS_MSG) {
    drawHeader("CYBERPULSE");
    display.setCursor(4, 24);
    display.println(statusLine1);
    display.setCursor(4, 38);
    display.println(statusLine2);
    display.display();
    return;
  }

  if (menuState == MENU_MAIN) {
    drawHeader("CYBERPULSE LOCAL");
    const char* items[3] = {
      "1. Capture Signal",
      "2. Replay Saved",
      "3. Clear Saved"
    };
    for (int i = 0; i < 3; i++) {
      int y = 18 + (i * 14);
      if (i == cursorIdx) {
        display.fillRoundRect(2, y - 2, 124, 12, 2, SH110X_WHITE);
        display.setTextColor(SH110X_BLACK);
      } else {
        display.setTextColor(SH110X_WHITE);
      }
      display.setCursor(6, y);
      display.print(items[i]);
      if (i == 1) {
        display.print(" (");
        display.print(countUsedSlots());
        display.print(")");
      }
    }
    display.setTextColor(SH110X_WHITE);
  }
  else if (menuState == MENU_CAPTURE_TYPE) {
    drawHeader("SELECT PROTOCOL");
    const char* protos[3] = { "Infrared (IR)", "Sub-GHz (RF)", "RFID / NFC" };
    for (int i = 0; i < 3; i++) {
      int y = 18 + (i * 14);
      if (i == cursorIdx) {
        display.fillRoundRect(2, y - 2, 124, 12, 2, SH110X_WHITE);
        display.setTextColor(SH110X_BLACK);
      } else {
        display.setTextColor(SH110X_WHITE);
      }
      display.setCursor(6, y);
      display.print(protos[i]);
    }
    display.setTextColor(SH110X_WHITE);
  }
  else if (menuState == MENU_WAITING_CAPTURE) {
    drawHeader("LISTENING...");
    display.setCursor(4, 20);
    if (captureProtocolIdx == 0) display.println("Press IR remote now");
    else if (captureProtocolIdx == 1) display.println("Press RF remote now");
    else display.println("Tap RFID card now");

    int secsLeft = max(0, (int)((LOCAL_CAPTURE_TIMEOUT_MS - (millis() - localCaptureStart)) / 1000));
    display.setCursor(4, 34);
    display.printf("Timeout: %ds", secsLeft);

    display.setCursor(4, 52);
    display.println("[Hold SELECT: Cancel]");
  }
  else if (menuState == MENU_SAVED_LIST) {
    drawHeader("SAVED SIGNALS");
    int used = countUsedSlots();
    if (used == 0) {
      display.setCursor(10, 28);
      display.println("No saved signals.");
      display.setCursor(10, 48);
      display.println("[Hold SELECT: Back]");
    } else {
      int activeIndices[MAX_LOCAL_SLOTS];
      int activeCount = 0;
      for (int i = 0; i < MAX_LOCAL_SLOTS; i++) {
        if (localSlots[i].used) activeIndices[activeCount++] = i;
      }
      if (cursorIdx >= activeCount) cursorIdx = activeCount - 1;
      if (cursorIdx < 0) cursorIdx = 0;

      int startRow = (cursorIdx >= 3) ? (cursorIdx - 2) : 0;
      for (int row = 0; row < 3 && (startRow + row) < activeCount; row++) {
        int listPos = startRow + row;
        LocalSignalSlot &slot = localSlots[activeIndices[listPos]];
        int y = 18 + (row * 14);

        if (listPos == cursorIdx) {
          display.fillRoundRect(2, y - 2, 124, 12, 2, SH110X_WHITE);
          display.setTextColor(SH110X_BLACK);
        } else {
          display.setTextColor(SH110X_WHITE);
        }

        char lineBuf[24];
        snprintf(lineBuf, sizeof(lineBuf), "#%02d [%s] %s",
                 slot.id, slot.protocol.c_str(), slot.label.c_str());
        display.setCursor(4, y);
        display.print(lineBuf);
      }
      display.setTextColor(SH110X_WHITE);
    }
  }
  else if (menuState == MENU_CONFIRM_CLEAR) {
    drawHeader("CLEAR ALL?");
    display.setCursor(4, 22);
    display.println("Delete all saved");
    display.setCursor(4, 34);
    display.println("local signal slots?");
    display.setCursor(4, 50);
    display.println("OK: Yes | Hold: No");
  }

  display.display();
}

void serviceLocalUI() {
  bool needsRender = false;

  if (menuState == MENU_STATUS_MSG && millis() >= statusShowUntil) {
    menuState = MENU_MAIN;
    cursorIdx = 0;
    needsRender = true;
  }

  ButtonEvent evUp = pollButton(btnUp);
  ButtonEvent evDown = pollButton(btnDown);
  ButtonEvent evSel = pollButton(btnSelect);

  if (evUp != BTN_NONE || evDown != BTN_NONE || evSel != BTN_NONE) {
    needsRender = true;
  }

  if (evSel == BTN_LONG && menuState != MENU_MAIN) {
    stopLocalHardwareCapture();
    menuState = MENU_MAIN;
    cursorIdx = 0;
    renderOLED();
    return;
  }

  switch (menuState) {
    case MENU_MAIN:
      if (evUp == BTN_SHORT) cursorIdx = (cursorIdx + 2) % 3;
      if (evDown == BTN_SHORT) cursorIdx = (cursorIdx + 1) % 3;
      if (evSel == BTN_SHORT) {
        if (cursorIdx == 0) {
          menuState = MENU_CAPTURE_TYPE;
          cursorIdx = 0;
        } else if (cursorIdx == 1) {
          menuState = MENU_SAVED_LIST;
          cursorIdx = 0;
        } else if (cursorIdx == 2) {
          menuState = MENU_CONFIRM_CLEAR;
        }
      }
      break;

    case MENU_CAPTURE_TYPE:
      if (evUp == BTN_SHORT) cursorIdx = (cursorIdx + 2) % 3;
      if (evDown == BTN_SHORT) cursorIdx = (cursorIdx + 1) % 3;
      if (evSel == BTN_SHORT) {
        captureProtocolIdx = cursorIdx;
        menuState = MENU_WAITING_CAPTURE;
        startLocalHardwareCapture(captureProtocolIdx);
      }
      break;

    case MENU_WAITING_CAPTURE: {
      serviceLocalHardwareCapture();
      static int lastSecsLeft = -1;
      int secsLeft = max(0, (int)((LOCAL_CAPTURE_TIMEOUT_MS - (millis() - localCaptureStart)) / 1000));
      if (secsLeft != lastSecsLeft) {
        lastSecsLeft = secsLeft;
        needsRender = true;
      }
      break;
    }

    case MENU_SAVED_LIST: {
      int used = countUsedSlots();
      if (used > 0) {
        if (evUp == BTN_SHORT) cursorIdx = (cursorIdx - 1 + used) % used;
        if (evDown == BTN_SHORT) cursorIdx = (cursorIdx + 1) % used;
        if (evSel == BTN_SHORT) {
          int activeIndices[MAX_LOCAL_SLOTS];
          int activeCount = 0;
          for (int i = 0; i < MAX_LOCAL_SLOTS; i++) {
            if (localSlots[i].used) activeIndices[activeCount++] = i;
          }
          replayLocalSlot(localSlots[activeIndices[cursorIdx]]);
        }
      }
      break;
    }

    case MENU_CONFIRM_CLEAR:
      if (evSel == BTN_SHORT) {
        clearAllLocalSlots();
        Serial.println("[LOCAL] All local slots cleared.");
        showStatus("Deleted!", "Local slots reset.");
      }
      break;

    case MENU_STATUS_MSG:
      break;
  }

  if (needsRender) {
    lastOledRender = millis();
    renderOLED();
  }
}
