// ================================================================
// ESP32-2: SMART DUSTBIN + WATER + GAS + FIREBASE
// ================================================================
// FIXED VERSION — Dashboard controls now work properly
// Non-blocking buzzer, proper relay control, GPIO support
// ================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <Firebase_ESP_Client.h>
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
#define IR_SENSOR_PIN      14
#define GAS_SENSOR_PIN     34
#define RELAY_PIN          26
#define LED_DUSTBIN_FULL   25
#define LED_WATER_ALERT    27
#define FLOAT_SENSOR_PIN   33

// ==================== CONFIG ====================

#define DUSTBIN_HEIGHT_CM       30.0
#define SENSOR_OFFSET_CM        2.0
#define DUSTBIN_FULL_THRESHOLD  80.0
#define DUSTBIN_WARN_THRESHOLD  60.0

#define GAS_NORMAL              500
#define GAS_WARNING             1500
#define GAS_DANGER              2500

// ==================== TIMING ====================

#define ULTRASONIC_INTERVAL     500
#define IR_CHECK_INTERVAL       100
#define GAS_READ_INTERVAL       2000
#define FLOAT_CHECK_INTERVAL    500
#define DISPLAY_INTERVAL        3000
#define FIREBASE_SEND_INTERVAL  2000
#define FIREBASE_READ_INTERVAL  1000
#define LID_OPEN_DURATION       5000
#define LID_COOLDOWN            2000
#define ALERT_FLASH_INTERVAL    150     // Non-blocking flash speed
#define ALERT_FLASH_DURATION    1500    // Total flash time

// ==================== FIREBASE ====================

FirebaseData fbdo;
FirebaseData fbdoRead;
FirebaseAuth auth;
FirebaseConfig firebaseConfig;
bool firebaseReady = false;

// ==================== ESP-NOW ====================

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

ESP1_Data_t esp1Data;
bool esp1DataReceived = false;
unsigned long lastESP1DataTime = 0;

// ==================== SENSOR VARIABLES ====================

float filteredDustDistance = 0.0;
float fillPercentage = 0.0;
float dustReadings[5] = {0};
int dustReadIndex = 0;

bool personDetected = false;
bool lastIRState = false;

int gasValue = 0;
int gasLevel = 0;
String gasStatus = "Normal";

bool lidOpen = false;
unsigned long lidOpenTime = 0;
unsigned long lastLidAction = 0;
bool lidAutoClose = false;

bool waterHigh = false;
bool lastWaterState = false;
int waterAlertCount = 0;

bool dustbinFull = false;
bool dustbinWarning = false;
String dustbinStatus = "Empty";

unsigned long lastBlinkTime = 0;
bool blinkState = false;

// ═══════════════════════════════════════════════════════
// ★★★ FIXED: Dashboard control state ★★★
// ═══════════════════════════════════════════════════════

// Dashboard relay override
bool dashboardRelayOverride = false;  // Is dashboard controlling the relay?
bool dashboardRelayState = false;     // What does dashboard want?
bool lastDashRelay = false;           // Track changes

// Non-blocking alert flash
bool alertFlashing = false;
unsigned long alertFlashStart = 0;
unsigned long lastAlertFlashToggle = 0;
bool alertFlashState = false;

// Individual GPIO override from /gpio/esp2/*
bool gpioOverride[3] = {false, false, false};   // gpio26, gpio25, gpio27
bool gpioState[3] = {false, false, false};
bool lastGpioState[3] = {false, false, false};

// ═══════════════════════════════════════════════════════

// Timing
unsigned long lastUltrasonicRead = 0;
unsigned long lastIRCheck = 0;
unsigned long lastGasRead = 0;
unsigned long lastFloatCheck = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastFirebaseSend = 0;
unsigned long lastFirebaseRead = 0;

// ==================== ESP-NOW CALLBACK ====================

void onDataReceived(const uint8_t *mac, const uint8_t *data, int len) {
    if (len == sizeof(ESP1_Data_t)) {
        memcpy(&esp1Data, data, sizeof(ESP1_Data_t));
        esp1DataReceived = true;
        lastESP1DataTime = millis();
        if (esp1Data.potholeDetected) {
            Serial.println("[ESP-NOW] ⚠️ Pothole from ESP32-1!");
        }
    }
}

// ==================== SETUP ====================

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("╔══════════════════════════════════════════════════════╗");
    Serial.println("║  ESP32-2: DUSTBIN + WATER + GAS + FIREBASE (FIXED)  ║");
    Serial.println("╚══════════════════════════════════════════════════════╝");
    Serial.println();

    // Pins
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    pinMode(IR_SENSOR_PIN, INPUT);
    pinMode(GAS_SENSOR_PIN, INPUT);
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(LED_DUSTBIN_FULL, OUTPUT);
    pinMode(LED_WATER_ALERT, OUTPUT);
    pinMode(FLOAT_SENSOR_PIN, INPUT_PULLUP);

    digitalWrite(RELAY_PIN, LOW);
    digitalWrite(LED_DUSTBIN_FULL, LOW);
    digitalWrite(LED_WATER_ALERT, LOW);

    // WiFi
    WiFi.mode(WIFI_STA);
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
    } else {
        Serial.println(" ❌");
    }

    // ESP-NOW
    if (esp_now_init() == ESP_OK) {
        Serial.println("[ESP-NOW] Initialized ✅");
        esp_now_register_recv_cb(onDataReceived);
    } else {
        Serial.println("[ESP-NOW] FAILED ❌");
    }

    // Firebase
    if (WiFi.status() == WL_CONNECTED) {
        firebaseConfig.api_key = API_KEY;
        firebaseConfig.database_url = DATABASE_URL;

        Serial.print("[Firebase] Signing in...");
        if (Firebase.signUp(&firebaseConfig, &auth, "", "")) {
            Serial.println(" ✅");
            firebaseReady = true;
        } else {
            Serial.print(" ❌ ");
            Serial.println(firebaseConfig.signer.signupError.message.c_str());
        }

        firebaseConfig.token_status_callback = tokenStatusCallback;
        Firebase.begin(&firebaseConfig, &auth);
        Firebase.reconnectWiFi(true);
    }

    // Init sensors
    for (int i = 0; i < 5; i++) {
        dustReadings[i] = readUltrasonic();
        delay(60);
    }

    Serial.println("[GAS] Warming up (5s)...");
    for (int i = 5; i > 0; i--) {
        Serial.print(i);
        Serial.print("..");
        delay(1000);
    }
    Serial.println(" Ready!");

    // Startup flash
    for (int i = 0; i < 3; i++) {
        digitalWrite(LED_DUSTBIN_FULL, HIGH);
        digitalWrite(LED_WATER_ALERT, HIGH);
        delay(100);
        digitalWrite(LED_DUSTBIN_FULL, LOW);
        digitalWrite(LED_WATER_ALERT, LOW);
        delay(100);
    }

    Serial.println("\n[SYSTEM] ESP32-2 Ready! 🚀\n");
}

// ==================== MAIN LOOP ====================

void loop() {
    unsigned long now = millis();

    if (now - lastUltrasonicRead >= ULTRASONIC_INTERVAL) {
        lastUltrasonicRead = now;
        filteredDustDistance = getFilteredDustDistance();
        checkDustbinLevel();
    }

    if (now - lastIRCheck >= IR_CHECK_INTERVAL) {
        lastIRCheck = now;
        checkIRSensor();
    }

    if (now - lastGasRead >= GAS_READ_INTERVAL) {
        lastGasRead = now;
        readGasSensor();
    }

    if (now - lastFloatCheck >= FLOAT_CHECK_INTERVAL) {
        lastFloatCheck = now;
        checkFloatSensor();
    }

    controlLid();
    controlWaterAlert();
    controlDustbinLED(now);
    handleAlertFlash(now);     // ★ Non-blocking flash handler

    // Firebase Upload
    if (now - lastFirebaseSend >= FIREBASE_SEND_INTERVAL) {
        lastFirebaseSend = now;
        uploadToFirebase();
    }

    // Firebase Read Controls
    if (now - lastFirebaseRead >= FIREBASE_READ_INTERVAL) {
        lastFirebaseRead = now;
        readFirebaseControls();
    }

    if (now - lastDisplayTime >= DISPLAY_INTERVAL) {
        lastDisplayTime = now;
        displayData();
    }
}

// ════════════════════════════════════════════════════════════
// ★★★ FIXED: readFirebaseControls() ★★★
//
// CONTROL PRIORITY:
//   1. Individual GPIO (/gpio/esp2/gpio26, gpio25, gpio27)
//   2. Dashboard controls (/controls/relay, /controls/buzzer)
//   3. Auto mode (IR sensor, dustbin level, water sensor)
// ════════════════════════════════════════════════════════════

void readFirebaseControls() {
    if (!firebaseReady || !Firebase.ready()) return;

    // ──────────────────────────────────────────────
    // LAYER 1: Individual GPIO control
    // ──────────────────────────────────────────────

    // GPIO 26 = Relay
    if (Firebase.RTDB.getBool(&fbdoRead, "/gpio/esp2/gpio26")) {
        bool state = fbdoRead.boolData();
        gpioOverride[0] = true;
        gpioState[0] = state;
        digitalWrite(RELAY_PIN, state ? HIGH : LOW);
        lidOpen = state;

        if (state != lastGpioState[0]) {
            lastGpioState[0] = state;
            Serial.printf("[GPIO] 📱 GPIO26 (Relay) → %s\n", state ? "HIGH" : "LOW");
        }
    } else {
        gpioOverride[0] = false;
    }

    // GPIO 25 = Dustbin Full LED
    if (Firebase.RTDB.getBool(&fbdoRead, "/gpio/esp2/gpio25")) {
        bool state = fbdoRead.boolData();
        gpioOverride[1] = true;
        gpioState[1] = state;
        digitalWrite(LED_DUSTBIN_FULL, state ? HIGH : LOW);

        if (state != lastGpioState[1]) {
            lastGpioState[1] = state;
            Serial.printf("[GPIO] 📱 GPIO25 (Dustbin LED) → %s\n", state ? "HIGH" : "LOW");
        }
    } else {
        gpioOverride[1] = false;
    }

    // GPIO 27 = Water Alert LED
    if (Firebase.RTDB.getBool(&fbdoRead, "/gpio/esp2/gpio27")) {
        bool state = fbdoRead.boolData();
        gpioOverride[2] = true;
        gpioState[2] = state;
        digitalWrite(LED_WATER_ALERT, state ? HIGH : LOW);

        if (state != lastGpioState[2]) {
            lastGpioState[2] = state;
            Serial.printf("[GPIO] 📱 GPIO27 (Water LED) → %s\n", state ? "HIGH" : "LOW");
        }
    } else {
        gpioOverride[2] = false;
    }

    // ──────────────────────────────────────────────
    // LAYER 2: Dashboard /controls/* commands
    // ──────────────────────────────────────────────

    // RELAY control — only if GPIO26 is NOT under individual control
    if (!gpioOverride[0]) {
        if (Firebase.RTDB.getBool(&fbdoRead, "/controls/relay")) {
            bool relayCmd = fbdoRead.boolData();

            if (relayCmd) {
                // Dashboard wants lid OPEN
                dashboardRelayOverride = true;
                dashboardRelayState = true;

                if (!lidOpen) {
                    openLid();
                    lidAutoClose = false;  // ★ DON'T auto-close when dashboard opened it
                    Serial.println("[Firebase] 📱 Dashboard → Lid OPEN (held)");
                }
            } else {
                // Dashboard says close / return to auto
                if (dashboardRelayOverride && lidOpen) {
                    closeLid();
                    Serial.println("[Firebase] 📱 Dashboard → Lid CLOSED");
                }
                dashboardRelayOverride = false;
                dashboardRelayState = false;
            }

            if (relayCmd != lastDashRelay) {
                lastDashRelay = relayCmd;
            }
        }
    }

    // BUZZER / Alert flash — NON-BLOCKING
    if (Firebase.RTDB.getBool(&fbdoRead, "/controls/buzzer")) {
        bool buzzerCmd = fbdoRead.boolData();

        if (buzzerCmd && !alertFlashing) {
            // Start non-blocking flash sequence
            alertFlashing = true;
            alertFlashStart = millis();
            lastAlertFlashToggle = millis();
            alertFlashState = true;
            Serial.println("[Firebase] 📱 Alert flash started (non-blocking)");

            // Clear the command so it doesn't re-trigger
            Firebase.RTDB.setBool(&fbdo, "/controls/buzzer", false);
        }
    }
}

// ════════════════════════════════════════════════════════════
// ★★★ NEW: Non-blocking alert flash handler ★★★
// Replaces the blocking delay() loop
// ════════════════════════════════════════════════════════════

void handleAlertFlash(unsigned long now) {
    if (!alertFlashing) return;

    // Check if total flash duration is over
    if (now - alertFlashStart >= ALERT_FLASH_DURATION) {
        alertFlashing = false;

        // Restore LEDs to their normal state (only if not GPIO-overridden)
        if (!gpioOverride[1]) {
            // controlDustbinLED will handle it next cycle
            digitalWrite(LED_DUSTBIN_FULL, LOW);
        }
        if (!gpioOverride[2]) {
            // controlWaterAlert will handle it next cycle
            digitalWrite(LED_WATER_ALERT, waterHigh ? HIGH : LOW);
        }
        Serial.println("[Alert] Flash complete");
        return;
    }

    // Toggle LEDs at ALERT_FLASH_INTERVAL
    if (now - lastAlertFlashToggle >= ALERT_FLASH_INTERVAL) {
        lastAlertFlashToggle = now;
        alertFlashState = !alertFlashState;

        // Only flash LEDs not under GPIO control
        if (!gpioOverride[1]) {
            digitalWrite(LED_DUSTBIN_FULL, alertFlashState ? HIGH : LOW);
        }
        if (!gpioOverride[2]) {
            digitalWrite(LED_WATER_ALERT, alertFlashState ? HIGH : LOW);
        }
    }
}

// ==================== FIREBASE UPLOAD ====================

void uploadToFirebase() {
    if (!firebaseReady || !Firebase.ready()) return;

    // Dustbin Data
    Firebase.RTDB.setFloat(&fbdo, "/esp2/dustbin/fillPercent", fillPercentage);
    Firebase.RTDB.setFloat(&fbdo, "/esp2/dustbin/distance", filteredDustDistance);
    Firebase.RTDB.setString(&fbdo, "/esp2/dustbin/status", dustbinStatus);
    Firebase.RTDB.setBool(&fbdo, "/esp2/dustbin/lidOpen", lidOpen);
    Firebase.RTDB.setBool(&fbdo, "/esp2/dustbin/personDetected", personDetected);

    // Report lid control mode
    String lidMode = "auto";
    if (gpioOverride[0]) lidMode = "gpio";
    else if (dashboardRelayOverride) lidMode = "dashboard";
    Firebase.RTDB.setString(&fbdo, "/esp2/dustbin/lidControlMode", lidMode);

    // Gas Data
    Firebase.RTDB.setInt(&fbdo, "/esp2/gas/value", gasValue);
    Firebase.RTDB.setInt(&fbdo, "/esp2/gas/level", gasLevel);
    Firebase.RTDB.setString(&fbdo, "/esp2/gas/status", gasStatus);

    // Water Data
    Firebase.RTDB.setBool(&fbdo, "/esp2/water/floatHigh", waterHigh);
    Firebase.RTDB.setInt(&fbdo, "/esp2/water/alertCount", waterAlertCount);

    // Status
    Firebase.RTDB.setBool(&fbdo, "/esp2/status/online", true);
    Firebase.RTDB.setInt(&fbdo, "/esp2/status/lastUpdate", (int)(millis() / 1000));
}

// ==================== SENSOR FUNCTIONS ====================

float readUltrasonic() {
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

float getFilteredDustDistance() {
    float reading = readUltrasonic();
    if (reading > 0) {
        dustReadings[dustReadIndex] = reading;
        dustReadIndex = (dustReadIndex + 1) % 5;
    }
    float sorted[5];
    memcpy(sorted, dustReadings, sizeof(sorted));
    for (int i = 0; i < 4; i++)
        for (int j = i + 1; j < 5; j++)
            if (sorted[i] > sorted[j]) {
                float t = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = t;
            }
    return sorted[2];
}

void checkDustbinLevel() {
    float eff = DUSTBIN_HEIGHT_CM - SENSOR_OFFSET_CM;
    if (filteredDustDistance <= 0 || filteredDustDistance > DUSTBIN_HEIGHT_CM)
        fillPercentage = 0.0;
    else
        fillPercentage = ((eff - filteredDustDistance) / eff) * 100.0;

    fillPercentage = constrain(fillPercentage, 0, 100);

    if (fillPercentage >= DUSTBIN_FULL_THRESHOLD) {
        dustbinFull = true; dustbinWarning = true; dustbinStatus = "FULL";
    } else if (fillPercentage >= DUSTBIN_WARN_THRESHOLD) {
        dustbinFull = false; dustbinWarning = true; dustbinStatus = "WARNING";
    } else if (fillPercentage >= 20) {
        dustbinFull = false; dustbinWarning = false; dustbinStatus = "Normal";
    } else {
        dustbinFull = false; dustbinWarning = false; dustbinStatus = "Empty";
    }
}

void checkIRSensor() {
    bool cur = !digitalRead(IR_SENSOR_PIN);

    if (cur && !lastIRState) {
        personDetected = true;
        Serial.println("[IR] 🧑 Person detected!");

        // ★ Only auto-open if NOT under dashboard or GPIO control
        if (!dashboardRelayOverride && !gpioOverride[0]) {
            if (!dustbinFull && (millis() - lastLidAction > LID_COOLDOWN)) {
                openLid();
            } else if (dustbinFull) {
                Serial.println("[DUSTBIN] Cannot open - FULL!");
            }
        }
    } else if (!cur && lastIRState) {
        personDetected = false;
    }
    lastIRState = cur;
}

void readGasSensor() {
    long sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += analogRead(GAS_SENSOR_PIN);
        delayMicroseconds(200);
    }
    gasValue = sum / 10;

    if (gasValue >= GAS_DANGER) { gasLevel = 2; gasStatus = "DANGER"; }
    else if (gasValue >= GAS_WARNING) { gasLevel = 1; gasStatus = "Warning"; }
    else { gasLevel = 0; gasStatus = "Normal"; }
}

void openLid() {
    if (!lidOpen) {
        Serial.println("[LID] 📂 Opening...");
        digitalWrite(RELAY_PIN, HIGH);
        lidOpen = true;
        lidOpenTime = millis();
        lastLidAction = millis();
        lidAutoClose = true;
    }
}

void closeLid() {
    if (lidOpen) {
        Serial.println("[LID] 📁 Closing...");
        digitalWrite(RELAY_PIN, LOW);
        lidOpen = false;
        lastLidAction = millis();
        lidAutoClose = false;
    }
}

// ════════════════════════════════════════════════════════════
// ★★★ FIXED: controlLid() respects dashboard override ★★★
// ════════════════════════════════════════════════════════════

void controlLid() {
    // Don't auto-close if under dashboard or GPIO control
    if (dashboardRelayOverride || gpioOverride[0]) return;

    if (lidOpen && lidAutoClose && (millis() - lidOpenTime >= LID_OPEN_DURATION)) {
        if (personDetected) {
            lidOpenTime = millis();  // Reset timer while person is present
        } else {
            closeLid();
        }
    }
}

void checkFloatSensor() {
    bool cur = !digitalRead(FLOAT_SENSOR_PIN);
    if (cur != lastWaterState) {
        if (cur) {
            waterHigh = true;
            waterAlertCount++;
            Serial.println("[WATER] ⚠️ HIGH!");
        } else {
            waterHigh = false;
            Serial.println("[WATER] ✅ Normal");
        }
        lastWaterState = cur;
    }
    waterHigh = cur;
}

// ════════════════════════════════════════════════════════════
// ★★★ FIXED: LED controls respect GPIO override ★★★
// ════════════════════════════════════════════════════════════

void controlDustbinLED(unsigned long now) {
    // Skip if under GPIO control OR alert is flashing
    if (gpioOverride[1] || alertFlashing) return;

    if (dustbinFull) {
        if (now - lastBlinkTime >= 250) {
            lastBlinkTime = now;
            blinkState = !blinkState;
            digitalWrite(LED_DUSTBIN_FULL, blinkState);
        }
    } else if (dustbinWarning) {
        if (now - lastBlinkTime >= 1000) {
            lastBlinkTime = now;
            blinkState = !blinkState;
            digitalWrite(LED_DUSTBIN_FULL, blinkState);
        }
    } else {
        digitalWrite(LED_DUSTBIN_FULL, LOW);
    }
}

void controlWaterAlert() {
    // Skip if under GPIO control OR alert is flashing
    if (gpioOverride[2] || alertFlashing) return;

    digitalWrite(LED_WATER_ALERT, waterHigh ? HIGH : LOW);
}

// ==================== SERIAL DISPLAY ====================

void displayData() {
    Serial.println("╔══════════════════════════════════════════════════════╗");
    Serial.println("║  ESP32-2: DUSTBIN + WATER + GAS + FIREBASE (FIXED)  ║");
    Serial.println("╠══════════════════════════════════════════════════════╣");

    Serial.print("║  🔥 Firebase: ");
    Serial.println(firebaseReady && Firebase.ready() ? "CONNECTED ✅" : "DISCONNECTED ❌");

    Serial.println("║                                                      ║");
    Serial.print("║  🗑️  Dustbin: ");
    Serial.print(fillPercentage, 1);
    Serial.print("% | ");
    Serial.print(dustbinStatus);
    Serial.print(" | Lid: ");
    Serial.print(lidOpen ? "OPEN" : "CLOSED");

    // ★ Show control mode
    if (gpioOverride[0]) Serial.print(" [GPIO]");
    else if (dashboardRelayOverride) Serial.print(" [DASHBOARD]");
    else Serial.print(" [AUTO]");
    Serial.println();

    Serial.print("║  [");
    int bars = (int)(fillPercentage / 5);
    for (int i = 0; i < 20; i++) Serial.print(i < bars ? "█" : "░");
    Serial.print("] ");
    Serial.print(fillPercentage, 0);
    Serial.println("%");

    Serial.print("║  🧑 Person: ");
    Serial.print(personDetected ? "YES" : "NO");
    Serial.print(" | 💨 Gas: ");
    Serial.print(gasValue);
    Serial.print(" (");
    Serial.print(gasStatus);
    Serial.println(")");

    Serial.print("║  💧 Water: ");
    Serial.print(waterHigh ? "HIGH ⚠️" : "Normal ✅");
    Serial.print(" | Alerts: ");
    Serial.println(waterAlertCount);

    // ★ Show GPIO states if active
    if (gpioOverride[0] || gpioOverride[1] || gpioOverride[2]) {
        Serial.print("║  🎛  GPIO: ");
        if (gpioOverride[0]) Serial.printf("26:%s ", gpioState[0] ? "ON" : "OFF");
        if (gpioOverride[1]) Serial.printf("25:%s ", gpioState[1] ? "ON" : "OFF");
        if (gpioOverride[2]) Serial.printf("27:%s ", gpioState[2] ? "ON" : "OFF");
        Serial.println();
    }

    if (esp1DataReceived) {
        Serial.println("║                                                      ║");
        Serial.println("║  📡 ESP32-1 (ESP-NOW):                               ║");
        Serial.print("║  Potholes: ");
        Serial.print(esp1Data.totalPotholeCount);
        Serial.print(" | Lights: ");
        Serial.print(esp1Data.streetLightsOn ? "ON" : "OFF");
        Serial.print(" | LDR: ");
        Serial.println(esp1Data.ldrValue);
    }

    Serial.println("╚══════════════════════════════════════════════════════╝\n");
}
