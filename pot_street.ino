// ================================================================
// ESP32-1: POTHOLE DETECTION + STREET LIGHT + GPS + FIREBASE
// ================================================================
// COMPLETE FIXED VERSION
// - NTP time sync for SSL
// - JSON batch writes (1 write instead of 15+)
// - JSON batch reads (2 reads instead of 7+)
// - Reduced SSL buffer sizes
// - WiFi reconnection watchdog
// - Memory monitoring
// - 3-tier control priority: GPIO > Dashboard > Auto
// ================================================================

#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <HardwareSerial.h>
#include <TinyGPSPlus.h>
#include <Firebase_ESP_Client.h>
#include <time.h>
#include "addons/TokenHelper.h"
#include "addons/RTDBHelper.h"

// ==================== WiFi + FIREBASE ====================

#define WIFI_SSID          "hotwater"
#define WIFI_PASSWORD      "sowjanya"
#define API_KEY            "AIzaSyAwEExMpZV7NXQjG--d3LKIk4ZWhdFANCU"
#define DATABASE_URL       "https://pothole-detection-90641-default-rtdb.firebaseio.com"

// ==================== PIN DEFINITIONS ====================

#define TRIG_PIN           5
#define ECHO_PIN           18
#define LDR_PIN            34
#define LED_STREET_1       25
#define LED_STREET_2       26
#define LED_STREET_3       27
#define BUZZER_PIN         13
#define GPS_RX_PIN         16
#define GPS_TX_PIN         17
#define GPS_BAUD           9600

// ==================== THRESHOLDS ====================

#define ROAD_BASELINE_CM         12.0
#define POTHOLE_DEPTH_CHANGE     5.0
#define POTHOLE_MIN_DEPTH        3.0
#define LDR_DARK_THRESHOLD       2000
#define LDR_BRIGHT_THRESHOLD     1000

// ==================== POTHOLE LOG ====================

#define MAX_POTHOLES             20
#define MIN_POTHOLE_DISTANCE_M   5.0

// ==================== TIMING ====================

#define ULTRASONIC_INTERVAL          100
#define LDR_INTERVAL                 1000
#define GPS_PARSE_INTERVAL           100
#define DISPLAY_INTERVAL             3000
#define ESPNOW_SEND_INTERVAL         2000
#define FIREBASE_SEND_INTERVAL       3000    // ★ Was 2000 → 3s for SSL stability
#define FIREBASE_READ_INTERVAL       2000    // ★ Was 1000 → 2s for SSL stability
#define WIFI_CHECK_INTERVAL          30000   // ★ NEW: Check WiFi every 30s
#define FIREBASE_RECONNECT_INTERVAL  60000   // ★ NEW: Reconnect attempt every 60s
#define BUZZER_DURATION              1500
#define POTHOLE_COOLDOWN             3000
#define CONFIRM_COUNT                3

// ==================== OBJECTS ====================

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

// Firebase
FirebaseData fbdo;
FirebaseData fbdoRead;
FirebaseAuth auth;
FirebaseConfig firebaseConfig;
bool firebaseReady = false;

// ==================== DATA STRUCTURES ====================

struct PotholeRecord {
    float latitude;
    float longitude;
    float depth;
    unsigned long timestamp;
    int id;
    bool valid;
    bool uploadedToFirebase;
};

// ESP-NOW transmission structure
typedef struct {
    float currentLat;
    float currentLng;
    float potholeDepth;
    bool potholeDetected;
    bool gpsFixed;
    int ldrValue;
    bool streetLightsOn;
    int totalPotholeCount;
    float lastPotholeLat;
    float lastPotholeLng;
    float lastPotholeDepth;
    unsigned long lastPotholeTime;
} ESP1_Data_t;

ESP1_Data_t outgoingData;

// ==================== GLOBAL VARIABLES ====================

// Ultrasonic
float currentDistance = 0.0;
float filteredDistance = 0.0;
float distanceBuffer[7] = {0};
int bufferIndex = 0;
float baselineDistance = ROAD_BASELINE_CM;
bool baselineCalibrated = false;

// Pothole Detection
bool potholeDetected = false;
int confirmCount = 0;
int totalPotholeCount = 0;
unsigned long lastPotholeTime = 0;
float lastPotholeDepth = 0.0;

// Pothole Log
PotholeRecord potholeLog[MAX_POTHOLES];
int potholeLogIndex = 0;

// LDR / Street Lights
int ldrValue = 0;
bool streetLightsOn = false;
int brightnessLevel = 0;

// GPS
float currentLat = 0.0;
float currentLng = 0.0;
bool gpsFixed = false;
int satellites = 0;
float gpsSpeed = 0.0;
float gpsAltitude = 0.0;
String gpsTime = "--:--:--";
String gpsDate = "--/--/----";

// Buzzer
bool buzzerActive = false;
unsigned long buzzerStartTime = 0;

// ═══════════════════════════════════════════════════════
// Dashboard control state tracking
// ═══════════════════════════════════════════════════════

// Master LED control from /controls/led
bool dashboardLEDOverride = false;
bool dashboardLEDState = false;

// Individual GPIO control from /gpio/esp1/*
bool gpioOverride[4] = {false, false, false, false};  // gpio25, 26, 27, 13
int  gpioPWM[3] = {0, 0, 0};                          // pwm25, 26, 27
bool gpioState[4] = {false, false, false, false};

// Track what Firebase last told us (to detect changes)
bool lastDashLED = false;
bool lastGpioState[4] = {false, false, false, false};
int  lastGpioPWM[3] = {-1, -1, -1};

// GPIO pin mapping
const int GPIO_PINS[4] = {25, 26, 27, 13};
const int PWM_CHANNELS[3] = {0, 1, 2};

// ═══════════════════════════════════════════════════════

// Timing
unsigned long lastUltrasonicRead = 0;
unsigned long lastLDRRead = 0;
unsigned long lastGPSParse = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastESPNowSend = 0;
unsigned long lastFirebaseSend = 0;
unsigned long lastFirebaseRead = 0;
unsigned long lastWiFiCheck = 0;
unsigned long lastFirebaseReconnect = 0;
int firebaseFailCount = 0;

// ESP-NOW
uint8_t esp2Address[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool espNowReady = false;

// ==================== NTP TIME SYNC ====================

void syncTime() {
    Serial.print("[NTP] Syncing time...");

    // Configure NTP — IST = UTC+5:30 = 19800 seconds
    // Change 19800 to your timezone offset in seconds:
    //   UTC = 0, EST = -18000, CST = -21600, PST = -28800
    //   IST = 19800, CET = 3600, JST = 32400
    configTime(19800, 0, "pool.ntp.org", "time.nist.gov", "time.google.com");

    // Wait for time to sync (max 15 seconds)
    int attempts = 0;
    time_t now = time(nullptr);
    while (now < 1700000000 && attempts < 30) {  // Nov 2023 epoch
        delay(500);
        Serial.print(".");
        now = time(nullptr);
        attempts++;
    }

    if (now > 1700000000) {
        struct tm timeinfo;
        localtime_r(&now, &timeinfo);
        Serial.printf(" ✅ %04d-%02d-%02d %02d:%02d:%02d\n",
            timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
            timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
    } else {
        Serial.println(" ⚠️ Failed! Firebase SSL may not work.");
    }
}

// ==================== LEDC PWM ====================

void setupPWM() {
    ledcSetup(0, 5000, 8);  // Channel 0 = GPIO 25
    ledcSetup(1, 5000, 8);  // Channel 1 = GPIO 26
    ledcSetup(2, 5000, 8);  // Channel 2 = GPIO 27
    ledcAttachPin(LED_STREET_1, 0);
    ledcAttachPin(LED_STREET_2, 1);
    ledcAttachPin(LED_STREET_3, 2);
}

void setStreetLightBrightness(int pwmValue) {
    // Only set pins NOT under individual GPIO control
    if (!gpioOverride[0]) ledcWrite(0, pwmValue);
    if (!gpioOverride[1]) ledcWrite(1, pwmValue);
    if (!gpioOverride[2]) ledcWrite(2, pwmValue);
}

// ==================== CONNECTION WATCHDOG ====================

void checkConnections() {
    unsigned long now = millis();

    // ═══ WiFi Health Check ═══
    if (now - lastWiFiCheck >= WIFI_CHECK_INTERVAL) {
        lastWiFiCheck = now;

        if (WiFi.status() != WL_CONNECTED) {
            Serial.println("[WiFi] ⚠️ Disconnected! Reconnecting...");
            WiFi.disconnect();
            delay(100);
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

            int attempts = 0;
            while (WiFi.status() != WL_CONNECTED && attempts < 20) {
                delay(500);
                Serial.print(".");
                attempts++;
            }

            if (WiFi.status() == WL_CONNECTED) {
                Serial.println(" ✅ Reconnected!");
                Serial.print("[WiFi] RSSI: ");
                Serial.println(WiFi.RSSI());
                // Re-sync time after reconnect
                syncTime();
            } else {
                Serial.println(" ❌ Still disconnected");
            }
        }

        // Print health status
        Serial.printf("[Health] Heap:%d WiFi:%s RSSI:%d Firebase:%s\n",
            ESP.getFreeHeap(),
            WiFi.status() == WL_CONNECTED ? "OK" : "DOWN",
            WiFi.RSSI(),
            (firebaseReady && Firebase.ready()) ? "OK" : "DOWN");
    }

    // ═══ Firebase Health Check ═══
    if (firebaseReady && !Firebase.ready()) {
        firebaseFailCount++;
        if (firebaseFailCount > 5 && now - lastFirebaseReconnect >= FIREBASE_RECONNECT_INTERVAL) {
            lastFirebaseReconnect = now;
            Serial.println("[Firebase] 🔄 Reconnecting...");
            Firebase.begin(&firebaseConfig, &auth);
            firebaseFailCount = 0;
        }
    } else {
        firebaseFailCount = 0;
    }
}

// ==================== SETUP ====================

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("╔═══════════════════════════════════════════════════════╗");
    Serial.println("║  ESP32-1: POTHOLE + LIGHTS + GPS + FIREBASE (FIXED)  ║");
    Serial.println("╚═══════════════════════════════════════════════════════╝");
    Serial.println();

    // --- Pin Setup ---
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    pinMode(LDR_PIN, INPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    setupPWM();
    setStreetLightBrightness(0);

    // --- GPS Setup ---
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    Serial.println("[GPS] Initialized on Serial2");

    // --- Initialize Pothole Log ---
    for (int i = 0; i < MAX_POTHOLES; i++) {
        potholeLog[i].valid = false;
        potholeLog[i].uploadedToFirebase = false;
    }

    // ═══════════════════════════════════════
    // STEP 1: Connect to WiFi
    // ═══════════════════════════════════════
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(true);  // Clear old connections
    delay(100);

    Serial.print("[WiFi] Connecting to ");
    Serial.print(WIFI_SSID);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 40) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println(" ✅");
        Serial.print("[WiFi] IP: ");
        Serial.println(WiFi.localIP());
        Serial.print("[WiFi] MAC: ");
        Serial.println(WiFi.macAddress());
        Serial.print("[WiFi] RSSI: ");
        Serial.print(WiFi.RSSI());
        Serial.println(" dBm");

        if (WiFi.RSSI() < -80) {
            Serial.println("[WiFi] ⚠️ WEAK SIGNAL! Move closer to router.");
        }
    } else {
        Serial.println(" ❌ Failed! Running without Firebase.");
    }

    // ═══════════════════════════════════════
    // STEP 2: Sync time via NTP BEFORE Firebase
    // ★ CRITICAL — SSL needs correct time!
    // ═══════════════════════════════════════
    if (WiFi.status() == WL_CONNECTED) {
        syncTime();
    }

    // ═══════════════════════════════════════
    // STEP 3: Init ESP-NOW
    // ═══════════════════════════════════════
    if (esp_now_init() == ESP_OK) {
        Serial.println("[ESP-NOW] Initialized ✅");
        espNowReady = true;

        esp_now_register_send_cb([](const uint8_t *mac, esp_now_send_status_t status) {
            // Silent callback
        });

        esp_now_peer_info_t peerInfo;
        memset(&peerInfo, 0, sizeof(peerInfo));
        memcpy(peerInfo.peer_addr, esp2Address, 6);
        peerInfo.channel = 0;
        peerInfo.encrypt = false;
        esp_now_add_peer(&peerInfo);
    } else {
        Serial.println("[ESP-NOW] Init FAILED ❌");
    }

    // ═══════════════════════════════════════
    // STEP 4: Connect to Firebase with proper SSL setup
    // ═══════════════════════════════════════
    if (WiFi.status() == WL_CONNECTED) {
        firebaseConfig.api_key = API_KEY;
        firebaseConfig.database_url = DATABASE_URL;

        // ★ Set SSL buffer sizes — prevents memory exhaustion
        fbdo.setBSSLBufferSize(2048, 1024);
        fbdoRead.setBSSLBufferSize(2048, 512);

        // ★ Set response size limits
        fbdo.setResponseSize(1024);
        fbdoRead.setResponseSize(512);

        Serial.print("[Firebase] Signing in...");
        if (Firebase.signUp(&firebaseConfig, &auth, "", "")) {
            Serial.println(" ✅ Success!");
            firebaseReady = true;
        } else {
            Serial.print(" ❌ Failed: ");
            Serial.println(firebaseConfig.signer.signupError.message.c_str());
        }

        firebaseConfig.token_status_callback = tokenStatusCallback;
        firebaseConfig.signer.preRefreshSeconds = 60;

        Firebase.begin(&firebaseConfig, &auth);
        Firebase.reconnectWiFi(true);

        // Print memory status
        Serial.print("[Memory] Free heap: ");
        Serial.print(ESP.getFreeHeap());
        Serial.println(" bytes");

        if (ESP.getFreeHeap() < 40000) {
            Serial.println("[Memory] ⚠️ LOW MEMORY! SSL may fail.");
        }
    }

    // ═══════════════════════════════════════
    // STEP 5: Calibrate Baseline
    // ═══════════════════════════════════════
    Serial.println("[CALIBRATION] Reading baseline...");
    float sum = 0;
    int validCount = 0;
    for (int i = 0; i < 20; i++) {
        float d = readUltrasonicRaw();
        if (d > 0) { sum += d; validCount++; }
        delay(50);
    }
    if (validCount > 10) {
        baselineDistance = sum / validCount;
        baselineCalibrated = true;
    }
    Serial.print("[CALIBRATION] Baseline: ");
    Serial.print(baselineDistance, 1);
    Serial.println(" cm");

    // Fill distance buffer
    for (int i = 0; i < 7; i++) {
        float d = readUltrasonicRaw();
        distanceBuffer[i] = (d > 0) ? d : baselineDistance;
        delay(30);
    }

    // Startup beeps
    for (int i = 0; i < 3; i++) {
        setStreetLightBrightness(255);
        digitalWrite(BUZZER_PIN, HIGH);
        delay(100);
        setStreetLightBrightness(0);
        digitalWrite(BUZZER_PIN, LOW);
        delay(100);
    }

    Serial.print("[SYSTEM] Free heap after init: ");
    Serial.println(ESP.getFreeHeap());
    Serial.println("[SYSTEM] ESP32-1 Ready! 🚀\n");
}

// ==================== MAIN LOOP ====================

void loop() {
    unsigned long now = millis();

    // --- Connection watchdog ---
    checkConnections();

    // --- GPS feed ---
    while (gpsSerial.available() > 0) {
        gps.encode(gpsSerial.read());
    }

    // --- Ultrasonic ---
    if (now - lastUltrasonicRead >= ULTRASONIC_INTERVAL) {
        lastUltrasonicRead = now;
        readAndFilterDistance();
        detectPothole();
    }

    // --- GPS parse ---
    if (now - lastGPSParse >= GPS_PARSE_INTERVAL) {
        lastGPSParse = now;
        parseGPSData();
    }

    // --- LDR + Street Lights ---
    if (now - lastLDRRead >= LDR_INTERVAL) {
        lastLDRRead = now;
        readLDR();
        controlStreetLights();
    }

    // --- Buzzer ---
    handleBuzzer();

    // --- ESP-NOW Send ---
    if (now - lastESPNowSend >= ESPNOW_SEND_INTERVAL) {
        lastESPNowSend = now;
        sendDataToESP2();
    }

    // --- FIREBASE: Upload ---
    if (now - lastFirebaseSend >= FIREBASE_SEND_INTERVAL) {
        lastFirebaseSend = now;
        uploadToFirebase();
    }

    // --- FIREBASE: Read Controls ---
    if (now - lastFirebaseRead >= FIREBASE_READ_INTERVAL) {
        lastFirebaseRead = now;
        readFirebaseControls();
    }

    // --- Serial Display ---
    if (now - lastDisplayTime >= DISPLAY_INTERVAL) {
        lastDisplayTime = now;
        printDashboard();
    }
}

// ════════════════════════════════════════════════════════════
// FIREBASE UPLOAD — JSON batch write (1 write instead of 15+)
// ════════════════════════════════════════════════════════════

void uploadToFirebase() {
    if (!firebaseReady || !Firebase.ready()) return;
    if (WiFi.status() != WL_CONNECTED) return;
    if (ESP.getFreeHeap() < 30000) {
        Serial.println("[Firebase] ⚠️ Low memory, skipping upload");
        return;
    }

    // ═══ BATCH 1: All ESP1 sensor data in ONE write ═══
    FirebaseJson json;

    // Pothole data
    json.set("pothole/detected", potholeDetected);
    json.set("pothole/depth", (double)(filteredDistance - baselineDistance));
    json.set("pothole/totalCount", totalPotholeCount);
    json.set("pothole/currentDistance", (double)filteredDistance);
    json.set("pothole/baseline", (double)baselineDistance);

    // Street lights
    json.set("streetLights/isOn", streetLightsOn);
    json.set("streetLights/brightness", brightnessLevel);
    json.set("streetLights/ldrValue", ldrValue);

    // Control mode
    String controlMode = "auto";
    if (gpioOverride[0] || gpioOverride[1] || gpioOverride[2]) {
        controlMode = "gpio";
    } else if (dashboardLEDOverride) {
        controlMode = "manual";
    }
    json.set("streetLights/controlMode", controlMode);

    // GPS
    json.set("gps/lat", (double)currentLat);
    json.set("gps/lng", (double)currentLng);
    json.set("gps/speed", (double)gpsSpeed);
    json.set("gps/altitude", (double)gpsAltitude);
    json.set("gps/satellites", satellites);
    json.set("gps/fixed", gpsFixed);

    // Status
    json.set("status/online", true);
    json.set("status/lastUpdate", (int)(millis() / 1000));
    json.set("status/freeHeap", (int)ESP.getFreeHeap());
    json.set("status/wifiRSSI", (int)WiFi.RSSI());

    // ★ Single write instead of ~15 individual writes!
    if (Firebase.RTDB.updateNode(&fbdo, "/esp1", &json)) {
        // Success — silent
    } else {
        Serial.print("[Firebase] ❌ Upload failed: ");
        Serial.println(fbdo.errorReason().c_str());
    }

    // ═══ BATCH 2: Upload new potholes (only when detected) ═══
    for (int i = 0; i < MAX_POTHOLES; i++) {
        if (potholeLog[i].valid && !potholeLog[i].uploadedToFirebase) {
            FirebaseJson pJson;
            String id = "pothole_" + String(potholeLog[i].id) + "_" + String(millis());

            String severity = "minor";
            if (potholeLog[i].depth > 10) severity = "critical";
            else if (potholeLog[i].depth > 5) severity = "warning";

            pJson.set("lat", (double)potholeLog[i].latitude);
            pJson.set("lng", (double)potholeLog[i].longitude);
            pJson.set("depth", (double)potholeLog[i].depth);
            pJson.set("severity", severity);
            pJson.set("status", "pending");
            pJson.set("source", "sensor");
            pJson.set("timestamp", (int)(millis() / 1000));

            if (potholeLog[i].latitude != 0) {
                String mapUrl = "https://maps.google.com/?q=" +
                    String(potholeLog[i].latitude, 6) + "," +
                    String(potholeLog[i].longitude, 6);
                pJson.set("mapUrl", mapUrl);
            }

            if (Firebase.RTDB.set(&fbdo, "/potholes/" + id, &pJson)) {
                potholeLog[i].uploadedToFirebase = true;
                Serial.println("[Firebase] 🕳️ Pothole #" + String(potholeLog[i].id) + " uploaded!");
            } else {
                Serial.println("[Firebase] ❌ Pothole upload failed");
                break;  // Don't keep trying if connection is bad
            }
        }
    }
}

// ════════════════════════════════════════════════════════════
// FIREBASE READ CONTROLS — JSON batch reads (2 reads instead of 7+)
//
// CONTROL PRIORITY (highest to lowest):
//   1. Individual GPIO control (/gpio/esp1/gpio25, pwm25, etc.)
//   2. Master LED toggle (/controls/led)
//   3. Auto mode (LDR sensor)
// ════════════════════════════════════════════════════════════

void readFirebaseControls() {
    if (!firebaseReady || !Firebase.ready()) return;
    if (WiFi.status() != WL_CONNECTED) return;
    if (ESP.getFreeHeap() < 30000) return;

    // ═══════════════════════════════════════
    // READ 1: Get /controls as one JSON object
    // ═══════════════════════════════════════
    if (Firebase.RTDB.getJSON(&fbdoRead, "/controls")) {
        FirebaseJson *json = fbdoRead.jsonObjectPtr();
        FirebaseJsonData jsonData;

        // --- LED control ---
        if (json->get(jsonData, "led") && jsonData.type == "boolean") {
            bool ledCmd = jsonData.boolValue;

            if (ledCmd) {
                // Dashboard wants LEDs ON — override LDR
                dashboardLEDOverride = true;
                dashboardLEDState = true;

                // Apply to pins not under individual GPIO control
                if (!gpioOverride[0]) ledcWrite(0, 255);
                if (!gpioOverride[1]) ledcWrite(1, 255);
                if (!gpioOverride[2]) ledcWrite(2, 255);
                streetLightsOn = true;
                brightnessLevel = 3;

                if (ledCmd != lastDashLED) {
                    lastDashLED = ledCmd;
                    Serial.println("[Firebase] 📱 LED → ON (override LDR)");
                }
            } else {
                // Dashboard says OFF = return to auto LDR mode
                dashboardLEDOverride = false;
                dashboardLEDState = false;

                if (ledCmd != lastDashLED) {
                    lastDashLED = ledCmd;
                    Serial.println("[Firebase] 📱 LED → AUTO (LDR controls)");
                }
            }
        }
    } else {
        Serial.print("[Firebase] ⚠️ Read /controls failed: ");
        Serial.println(fbdoRead.errorReason().c_str());
        return;  // Don't try more reads if this failed
    }

    // ═══════════════════════════════════════
    // READ 2: Get /gpio/esp1 as one JSON object
    // ═══════════════════════════════════════
    if (Firebase.RTDB.getJSON(&fbdoRead, "/gpio/esp1")) {
        FirebaseJson *json = fbdoRead.jsonObjectPtr();
        FirebaseJsonData jd;

        // --- GPIO 25 (Street Light 1, PWM Channel 0) ---
        if (json->get(jd, "gpio25") && jd.type == "boolean") {
            gpioOverride[0] = true;
            gpioState[0] = jd.boolValue;

            // Check for PWM value
            FirebaseJsonData pwmData;
            if (json->get(pwmData, "pwm25") && pwmData.type == "int") {
                int pwm = constrain(pwmData.intValue, 0, 255);
                if (pwm != lastGpioPWM[0]) {
                    ledcWrite(0, pwm);
                    lastGpioPWM[0] = pwm;
                    Serial.printf("[GPIO] GPIO25 PWM→%d\n", pwm);
                }
            } else {
                ledcWrite(0, jd.boolValue ? 255 : 0);
            }

            if (jd.boolValue != lastGpioState[0]) {
                lastGpioState[0] = jd.boolValue;
                Serial.printf("[GPIO] GPIO25→%s\n", jd.boolValue ? "HIGH" : "LOW");
            }
        } else {
            gpioOverride[0] = false;
            lastGpioPWM[0] = -1;
        }

        // --- GPIO 26 (Street Light 2, PWM Channel 1) ---
        if (json->get(jd, "gpio26") && jd.type == "boolean") {
            gpioOverride[1] = true;
            gpioState[1] = jd.boolValue;

            FirebaseJsonData pwmData;
            if (json->get(pwmData, "pwm26") && pwmData.type == "int") {
                int pwm = constrain(pwmData.intValue, 0, 255);
                if (pwm != lastGpioPWM[1]) {
                    ledcWrite(1, pwm);
                    lastGpioPWM[1] = pwm;
                    Serial.printf("[GPIO] GPIO26 PWM→%d\n", pwm);
                }
            } else {
                ledcWrite(1, jd.boolValue ? 255 : 0);
            }

            if (jd.boolValue != lastGpioState[1]) {
                lastGpioState[1] = jd.boolValue;
                Serial.printf("[GPIO] GPIO26→%s\n", jd.boolValue ? "HIGH" : "LOW");
            }
        } else {
            gpioOverride[1] = false;
            lastGpioPWM[1] = -1;
        }

        // --- GPIO 27 (Street Light 3, PWM Channel 2) ---
        if (json->get(jd, "gpio27") && jd.type == "boolean") {
            gpioOverride[2] = true;
            gpioState[2] = jd.boolValue;

            FirebaseJsonData pwmData;
            if (json->get(pwmData, "pwm27") && pwmData.type == "int") {
                int pwm = constrain(pwmData.intValue, 0, 255);
                if (pwm != lastGpioPWM[2]) {
                    ledcWrite(2, pwm);
                    lastGpioPWM[2] = pwm;
                    Serial.printf("[GPIO] GPIO27 PWM→%d\n", pwm);
                }
            } else {
                ledcWrite(2, jd.boolValue ? 255 : 0);
            }

            if (jd.boolValue != lastGpioState[2]) {
                lastGpioState[2] = jd.boolValue;
                Serial.printf("[GPIO] GPIO27→%s\n", jd.boolValue ? "HIGH" : "LOW");
            }
        } else {
            gpioOverride[2] = false;
            lastGpioPWM[2] = -1;
        }

        // --- GPIO 13 (Buzzer) ---
        if (json->get(jd, "gpio13") && jd.type == "boolean") {
            gpioOverride[3] = true;
            gpioState[3] = jd.boolValue;
            digitalWrite(BUZZER_PIN, jd.boolValue ? HIGH : LOW);

            if (jd.boolValue != lastGpioState[3]) {
                lastGpioState[3] = jd.boolValue;
                Serial.printf("[GPIO] GPIO13 (Buzzer)→%s\n", jd.boolValue ? "HIGH" : "LOW");
            }
        } else {
            gpioOverride[3] = false;
        }
    }
    // If /gpio/esp1 path doesn't exist, that's fine — no GPIO override active
}

// ==================== SENSOR FUNCTIONS ====================

float readUltrasonicRaw() {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    long duration = pulseIn(ECHO_PIN, HIGH, 30000);
    if (duration == 0) return -1.0;

    float distance = (duration * 0.0343) / 2.0;
    if (distance < 2.0 || distance > 400.0) return -1.0;

    return distance;
}

void readAndFilterDistance() {
    float raw = readUltrasonicRaw();

    if (raw > 0) {
        distanceBuffer[bufferIndex] = raw;
        bufferIndex = (bufferIndex + 1) % 7;
    }

    // Median filter
    float sorted[7];
    memcpy(sorted, distanceBuffer, sizeof(sorted));

    for (int i = 0; i < 6; i++) {
        for (int j = i + 1; j < 7; j++) {
            if (sorted[i] > sorted[j]) {
                float temp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = temp;
            }
        }
    }

    filteredDistance = sorted[3];  // Median value
}

void detectPothole() {
    unsigned long now = millis();
    float depthChange = filteredDistance - baselineDistance;

    if (depthChange >= POTHOLE_DEPTH_CHANGE) {
        confirmCount++;

        if (confirmCount >= CONFIRM_COUNT && !potholeDetected) {
            if (now - lastPotholeTime >= POTHOLE_COOLDOWN) {

                // Check for duplicate by GPS distance
                bool isDuplicate = false;
                if (gpsFixed && totalPotholeCount > 0) {
                    int lastIdx = (potholeLogIndex - 1 + MAX_POTHOLES) % MAX_POTHOLES;
                    if (potholeLog[lastIdx].valid) {
                        float dist = haversineDistance(
                            currentLat, currentLng,
                            potholeLog[lastIdx].latitude,
                            potholeLog[lastIdx].longitude
                        );
                        if (dist < MIN_POTHOLE_DISTANCE_M) isDuplicate = true;
                    }
                }

                if (!isDuplicate) {
                    potholeDetected = true;
                    totalPotholeCount++;
                    lastPotholeTime = now;
                    lastPotholeDepth = depthChange;

                    logPothole(depthChange);

                    // Only buzz if buzzer isn't under GPIO control
                    if (!gpioOverride[3]) {
                        buzzerActive = true;
                        buzzerStartTime = now;
                        digitalWrite(BUZZER_PIN, HIGH);
                    }

                    Serial.println("\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
                    Serial.println("!!!   POTHOLE DETECTED !!!        !!");
                    Serial.print("  #");
                    Serial.print(totalPotholeCount);
                    Serial.print(" | Depth: ");
                    Serial.print(depthChange, 1);
                    Serial.println(" cm");
                    if (gpsFixed) {
                        Serial.print("  GPS: ");
                        Serial.print(currentLat, 6);
                        Serial.print(", ");
                        Serial.println(currentLng, 6);
                    }
                    Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n");
                }
            }
        }
    } else {
        confirmCount = 0;
        if (potholeDetected && (now - lastPotholeTime > POTHOLE_COOLDOWN)) {
            potholeDetected = false;
        }
    }
}

void logPothole(float depth) {
    PotholeRecord record;
    record.id = totalPotholeCount;
    record.depth = depth;
    record.timestamp = millis();
    record.valid = true;
    record.uploadedToFirebase = false;

    if (gpsFixed) {
        record.latitude = currentLat;
        record.longitude = currentLng;
    } else {
        record.latitude = 0.0;
        record.longitude = 0.0;
    }

    potholeLog[potholeLogIndex] = record;
    potholeLogIndex = (potholeLogIndex + 1) % MAX_POTHOLES;
}

void parseGPSData() {
    if (gps.location.isValid() && gps.location.isUpdated()) {
        currentLat = gps.location.lat();
        currentLng = gps.location.lng();
        gpsFixed = true;
    }
    if (gps.satellites.isValid()) satellites = gps.satellites.value();
    if (gps.speed.isValid()) gpsSpeed = gps.speed.kmph();
    if (gps.altitude.isValid()) gpsAltitude = gps.altitude.meters();

    if (gps.time.isValid()) {
        char buf[12];
        snprintf(buf, sizeof(buf), "%02d:%02d:%02d",
                 gps.time.hour(), gps.time.minute(), gps.time.second());
        gpsTime = String(buf);
    }
    if (gps.date.isValid()) {
        char buf[12];
        snprintf(buf, sizeof(buf), "%02d/%02d/%04d",
                 gps.date.day(), gps.date.month(), gps.date.year());
        gpsDate = String(buf);
    }
    if (gps.location.age() > 5000) gpsFixed = false;
}

float haversineDistance(float lat1, float lon1, float lat2, float lon2) {
    float R = 6371000.0;
    float dLat = radians(lat2 - lat1);
    float dLon = radians(lon2 - lon1);
    float a = sin(dLat / 2) * sin(dLat / 2) +
              cos(radians(lat1)) * cos(radians(lat2)) *
              sin(dLon / 2) * sin(dLon / 2);
    float c = 2 * atan2(sqrt(a), sqrt(1 - a));
    return R * c;
}

void readLDR() {
    long sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += analogRead(LDR_PIN);
        delayMicroseconds(100);
    }
    ldrValue = sum / 10;
}

// ════════════════════════════════════════════════════════════
// STREET LIGHT CONTROL — respects priority chain
// Priority: GPIO > Dashboard > LDR Auto
// ════════════════════════════════════════════════════════════

void controlStreetLights() {
    // PRIORITY 1: Individual GPIO pins handled in readFirebaseControls()
    // We only manage pins NOT under GPIO override here

    // PRIORITY 2: Dashboard master LED override
    if (dashboardLEDOverride) {
        streetLightsOn = true;
        brightnessLevel = 3;
        return;  // LEDs already set to 255 in readFirebaseControls()
    }

    // PRIORITY 3: Auto mode based on LDR
    if (ldrValue > LDR_DARK_THRESHOLD) {
        brightnessLevel = 3;
        streetLightsOn = true;
        setStreetLightBrightness(255);
    } else if (ldrValue > ((LDR_DARK_THRESHOLD + LDR_BRIGHT_THRESHOLD) / 2)) {
        brightnessLevel = 2;
        streetLightsOn = true;
        setStreetLightBrightness(150);
    } else if (ldrValue > LDR_BRIGHT_THRESHOLD) {
        brightnessLevel = 1;
        streetLightsOn = true;
        setStreetLightBrightness(60);
    } else {
        brightnessLevel = 0;
        streetLightsOn = false;
        setStreetLightBrightness(0);
    }
}

void handleBuzzer() {
    // Don't auto-stop if under GPIO control
    if (gpioOverride[3]) return;

    if (buzzerActive && (millis() - buzzerStartTime >= BUZZER_DURATION)) {
        buzzerActive = false;
        digitalWrite(BUZZER_PIN, LOW);
    }
}

void sendDataToESP2() {
    if (!espNowReady) return;

    outgoingData.currentLat = currentLat;
    outgoingData.currentLng = currentLng;
    outgoingData.potholeDepth = filteredDistance - baselineDistance;
    outgoingData.potholeDetected = potholeDetected;
    outgoingData.gpsFixed = gpsFixed;
    outgoingData.ldrValue = ldrValue;
    outgoingData.streetLightsOn = streetLightsOn;
    outgoingData.totalPotholeCount = totalPotholeCount;

    if (totalPotholeCount > 0) {
        int lastIdx = (potholeLogIndex - 1 + MAX_POTHOLES) % MAX_POTHOLES;
        outgoingData.lastPotholeLat = potholeLog[lastIdx].latitude;
        outgoingData.lastPotholeLng = potholeLog[lastIdx].longitude;
        outgoingData.lastPotholeDepth = potholeLog[lastIdx].depth;
        outgoingData.lastPotholeTime = potholeLog[lastIdx].timestamp;
    }

    esp_now_send(esp2Address, (uint8_t *)&outgoingData, sizeof(outgoingData));
}

// ==================== SERIAL DASHBOARD ====================

void printDashboard() {
    Serial.println("╔═══════════════════════════════════════════════════════╗");
    Serial.println("║  ESP32-1: POTHOLE + LIGHTS + GPS + FIREBASE          ║");
    Serial.println("╠═══════════════════════════════════════════════════════╣");

    // Firebase
    Serial.print("║  🔥 Firebase: ");
    Serial.print(firebaseReady && Firebase.ready() ? "CONNECTED ✅" : "DISCONNECTED ❌");
    Serial.print(" | Heap: ");
    Serial.print(ESP.getFreeHeap());
    Serial.println(" bytes");

    // WiFi
    Serial.print("║  📶 WiFi: ");
    Serial.print(WiFi.status() == WL_CONNECTED ? "OK" : "DOWN");
    Serial.print(" | RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");

    // GPS
    Serial.println("║                                                       ║");
    Serial.print("║  📡 GPS: ");
    if (gpsFixed) {
        Serial.print(currentLat, 6);
        Serial.print(", ");
        Serial.print(currentLng, 6);
        Serial.print(" | Sats: ");
        Serial.print(satellites);
        Serial.print(" | ");
        Serial.print(gpsSpeed, 1);
        Serial.println(" km/h");
    } else {
        Serial.print("Searching... | Sats: ");
        Serial.println(satellites);
    }

    // Pothole
    Serial.println("║                                                       ║");
    Serial.print("║  🕳️  Pothole: ");
    Serial.print(potholeDetected ? "⚠️ DETECTED!" : "✅ Road OK");
    Serial.print(" | Dist: ");
    Serial.print(filteredDistance, 1);
    Serial.print("cm | Total: ");
    Serial.println(totalPotholeCount);

    // Street Lights + control mode
    Serial.print("║  💡 Lights: ");
    Serial.print(streetLightsOn ? "ON" : "OFF");
    Serial.print(" (Lvl ");
    Serial.print(brightnessLevel);
    Serial.print(") | LDR: ");
    Serial.print(ldrValue);

    if (gpioOverride[0] || gpioOverride[1] || gpioOverride[2]) {
        Serial.print(" [GPIO]");
    } else if (dashboardLEDOverride) {
        Serial.print(" [DASHBOARD]");
    } else {
        Serial.print(" [AUTO]");
    }
    Serial.println();

    // Show individual GPIO states if active
    if (gpioOverride[0] || gpioOverride[1] || gpioOverride[2] || gpioOverride[3]) {
        Serial.print("║  🎛  GPIO: ");
        if (gpioOverride[0]) Serial.printf("25:%s ", gpioState[0] ? "ON" : "OFF");
        if (gpioOverride[1]) Serial.printf("26:%s ", gpioState[1] ? "ON" : "OFF");
        if (gpioOverride[2]) Serial.printf("27:%s ", gpioState[2] ? "ON" : "OFF");
        if (gpioOverride[3]) Serial.printf("13:%s ", gpioState[3] ? "ON" : "OFF");
        Serial.println();
    }  

    Serial.println("╚═══════════════════════════════════════════════════════╝\n");
} 
