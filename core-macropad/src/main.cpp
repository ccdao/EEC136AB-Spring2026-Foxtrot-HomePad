#include <Arduino.h>
#include <Wire.h>
#include "Adafruit_seesaw.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_Fingerprint.h>
#include "driver/rtc_io.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>

// ================= SETTINGS & PINS =================
#define I2C_SDA 1
#define I2C_SCL 2

#define ENC1_A 1 
#define ENC1_B 0 
#define ENC2_A 2 
#define ENC2_B 3 
#define ENC1_SW 4 
#define ENC2_SW 5 
#define SW_3 11 
#define SW_4 12 

const int uiPins[] = {9, 10, 11, 12, 13, 14, 21, 47, 48};
#define ENC_A 42
#define ENC_B 41

#define STATUS_LED_PIN 5

HardwareSerial fpSerial(2);
Adafruit_Fingerprint finger = Adafruit_Fingerprint(&fpSerial);

#define WAKE_PIN GPIO_NUM_40  // R503 WAKE signal
#define LOCK_PIN 9            // Pin 9 for locking

#define TASK_DELAY(x) vTaskDelay(pdMS_TO_TICKS(x))

// ================= WLED MATRIX (16x16) =================
// Plain HTTP client to a WLED device broadcasting its default AP.
// Update if the WLED AP creds were changed in settings.
const char* WLED_SSID     = "WLED-AP";
const char* WLED_PASSWORD = "";        // WLED default AP password
const char* WLED_HOST     = "http://4.3.2.1";  // WLED default AP gateway IP
#define WLED_POWER_BTN  11                      // uiPins entry that toggles the screen

volatile bool wledConnected = false;
volatile bool wledPowerReq  = false;            // set by UI button, cleared by wledTask
volatile bool wledPowerOn   = false;            // current screen state
volatile int  wledBriReq    = -1;               // 0-255 brightness request, -1 = none
volatile bool wledNextPresetReq = false;        // step to next preset
volatile bool wledRandPresetReq = false;        // jump to random preset
volatile int  wledPresetReq = -1;               // apply specific preset, -1 = none
int wledCurPreset = 1;                           // last applied preset
#define WLED_MAX_PRESET 16

// --- WLED clock ---
// The WLED AP has no internet, so it can't NTP. The core keeps the time and
// pushes "HH:MM" to WLED's Scrolling Text effect. Set the clock via /api/time.
volatile int  wledClockH = 12;                   // 24h hour, last set
volatile int  wledClockM = 0;                    // minute, last set
uint32_t      wledClockAnchorMs = 0;             // millis() when H:M were set
volatile bool wledClockOn  = false;              // show clock on the matrix
volatile bool wledClockReq = false;              // force a re-push
#define WLED_SCROLLTEXT_FX 122                    // WLED "Scrolling Text" effect id

// --- Home WiFi + NTP time ---
// Optional: on boot the net task first joins this network to NTP-sync the ESP32
// RTC, then disconnects and joins the WLED AP. RTC keeps time after disconnect.
// Empty SSID = skip NTP entirely. Configured via /api/wifi (persisted in NVS).
char homeSsid[33] = "";
char homePass[65] = "";
int  tzOffsetMin  = 0;                            // minutes from UTC (e.g. -300 = EST)
volatile bool timeSynced = false;                 // true once NTP set the RTC

// ================= CONFIG AP / WEB UI =================
const char* AP_SSID = "MIDI-Core-Setup";
const char* AP_PASS = "configure";      // >= 8 chars required by softAP

WebServer webServer(80);
Preferences prefs;

enum UiAction : uint8_t {
    // Actions a front-panel button (uiPins) can be mapped to from the web UI.
    ACT_NONE        = 0,
    ACT_SELECT      = 1,   // menu select / enter
    ACT_LOCK        = 2,   // toggle systemLocked
    ACT_WLED_TOGGLE = 3,   // toggle WLED screen power
    ACT_FEATURE     = 4,   // send a feature command (device/param below)
    ACT_OLED_MODE   = 5    // cycle the OLED display mode
};

struct UiBtnMap {
    uint8_t action;   // UiAction
    uint8_t device;   // feature device when action == ACT_FEATURE
    uint8_t param;    // feature param  when action == ACT_FEATURE
};

// --- Feature-link types (declared early: Arduino inserts auto-generated
//     function prototypes before the first function, so any type used in a
//     signature must be defined above that point). ---
struct FeatureCmd { uint8_t device, param, value; };

// Mappable control sources. SRC_NAVENC (the front-panel navigation rotary,
// push = GPIO9) is appended last so existing NVS ctrlmap blobs still load.
enum CtrlSrc : uint8_t { SRC_ENC1, SRC_ENC2, SRC_SLI1, SRC_SLI2,
                         SRC_SW1, SRC_SW2, SRC_SW3, SRC_SW4, SRC_NAVENC, SRC_COUNT };
struct FeatureMap { uint8_t device, param; };

// One mapping per entry in uiPins[]. Defaults preserve the original behaviour.
UiBtnMap uiActions[9];

void initDefaultButtonMap() {
    for (int i = 0; i < 9; i++) { uiActions[i] = { ACT_NONE, 0, 0 }; }
    for (int i = 0; i < 9; i++) {
        if (uiPins[i] == 9)              uiActions[i] = { ACT_SELECT, 0, 0 };       // GPIO9: lock/deep-sleep, fixed
        else if (uiPins[i] == 48)        uiActions[i] = { ACT_LOCK, 0, 0 };
        else if (uiPins[i] == WLED_POWER_BTN) uiActions[i] = { ACT_WLED_TOGGLE, 0, 0 };
    }
}

// ================= FEATURE BOARD LINK (WiFi) =================
// The core is the WiFi AP + HTTP server. The feature board joins this AP and
// POLLS /api/poll for queued commands, then POSTs its sensor state to
// /api/fstatus. No IP discovery needed; works whether or not feature is present.

// Feature command codes (must match feature.ino).
#define DEVICE_LIGHTS      0x01
#define PARAM_TOGGLE       0x01
#define PARAM_BRIGHTNESS   0x02
#define PARAM_RANDOM_RGB   0x03
#define PARAM_POWER_SET    0x04
#define DEVICE_LOCK        0x02
#define PARAM_LOCK         0x01
#define PARAM_UNLOCK       0x02
#define DEVICE_FAN         0x03
#define PARAM_FAN_SPEED    0x01
#define DEVICE_THERMOSTAT  0x04
#define PARAM_SETPOINT     0x01
#define PARAM_AUTO_MODE    0x02
#define DEVICE_SECURITY    0x05
#define PARAM_CLEAR_ALARM  0x01
// Pseudo-device handled locally on the core (not sent to feature): WLED matrix.
#define DEVICE_WLED        0x06
#define PARAM_WLED_BRI     0x01   // continuous 0-100 -> 0-255
#define PARAM_WLED_NEXT    0x02   // step preset
#define PARAM_WLED_RANDOM  0x03   // random preset
#define PARAM_WLED_POWER   0x04   // toggle power

// Command queue: control tasks / web enqueue, feature drains via /api/poll.
// (FeatureCmd type is declared earlier, near the UI button types.)
#define CMD_QUEUE_LEN 24
FeatureCmd cmdQueue[CMD_QUEUE_LEN];
volatile uint8_t cmdHead = 0, cmdTail = 0;   // tail = next write, head = next read
SemaphoreHandle_t cmdMutex = nullptr;

// Non-blocking enqueue. Drops the command if the queue is full (no feature
// connected / not polling) so producers never stall.
// coalesce=true (continuous controls): if the newest queued command targets the
// same device+param, overwrite its value instead of adding a new entry. This
// keeps fast slider/encoder sweeps from flooding the queue and guarantees the
// latest position is always delivered.
void featureEnqueue(uint8_t device, uint8_t param, uint8_t value, bool coalesce) {
    if (!cmdMutex) return;
    if (xSemaphoreTake(cmdMutex, 0) != pdTRUE) return;   // never block a control task
    if (coalesce && cmdHead != cmdTail) {                // queue non-empty
        uint8_t last = (cmdTail + CMD_QUEUE_LEN - 1) % CMD_QUEUE_LEN;
        if (cmdQueue[last].device == device && cmdQueue[last].param == param) {
            cmdQueue[last].value = value;                // collapse into latest
            xSemaphoreGive(cmdMutex);
            return;
        }
    }
    uint8_t next = (cmdTail + 1) % CMD_QUEUE_LEN;
    if (next != cmdHead) {                                // space available
        cmdQueue[cmdTail] = { device, param, value };
        cmdTail = next;
    }
    xSemaphoreGive(cmdMutex);
}

// Per-control routing to a feature device/param. device==0 means "unmapped".
// (CtrlSrc / FeatureMap types are declared earlier, near the UI button types.)
FeatureMap ctrlMap[SRC_COUNT];

void initDefaultCtrlMap() {
    ctrlMap[SRC_ENC1] = { DEVICE_LIGHTS,     PARAM_BRIGHTNESS };
    ctrlMap[SRC_ENC2] = { DEVICE_THERMOSTAT, PARAM_SETPOINT   };
    ctrlMap[SRC_SLI1] = { DEVICE_FAN,        PARAM_FAN_SPEED  };
    ctrlMap[SRC_SLI2] = { DEVICE_LIGHTS,     PARAM_BRIGHTNESS };
    ctrlMap[SRC_SW1]  = { DEVICE_LIGHTS,     PARAM_TOGGLE     };
    ctrlMap[SRC_SW2]  = { DEVICE_LOCK,       PARAM_LOCK       };
    ctrlMap[SRC_SW3]  = { DEVICE_SECURITY,   PARAM_CLEAR_ALARM};
    ctrlMap[SRC_SW4]  = { DEVICE_LIGHTS,     PARAM_RANDOM_RGB };
    ctrlMap[SRC_NAVENC] = { DEVICE_WLED,     PARAM_WLED_BRI   };  // nav rotary -> WLED brightness
}

// Route a (device,param) target: WLED is handled locally on the core, anything
// else is queued for the feature board. Used by both control tasks and buttons.
void sendTarget(uint8_t device, uint8_t param, uint8_t value, bool continuous) {
    if (device == DEVICE_WLED) {
        switch (param) {
            case PARAM_WLED_BRI:    wledBriReq = constrain(map(value, 0, 100, 0, 255), 0, 255); break;
            case PARAM_WLED_NEXT:   if (value) wledNextPresetReq = true; break;
            case PARAM_WLED_RANDOM: if (value) wledRandPresetReq = true; break;
            case PARAM_WLED_POWER:  if (value) wledPowerReq = true; break;
        }
        return;
    }
    featureEnqueue(device, param, value, continuous);
}

// Single emit point used by the control tasks: routes a control event via the
// configured map (to the feature board or WLED).
void emitControl(CtrlSrc src, uint8_t value, bool continuous) {
    if (controlsLocked()) return;        // intrusion: freeze all controls
    FeatureMap m = ctrlMap[src];
    if (!m.device) return;
    if (continuous) sendTarget(m.device, m.param, value, true);    // coalesce sweeps
    else if (value) sendTarget(m.device, m.param, value, false);   // discrete: press only
}

// Latest feature-board sensor state (reported via /api/fstatus).
volatile int  feat_tempF    = -1000;   // sentinel: unknown
volatile int  feat_setpoint = -1000;   // thermostat setpoint F (sentinel: unknown)
volatile int  feat_fan      = 0;
volatile bool feat_lock     = false;
volatile bool feat_light    = false;
volatile bool feat_auto     = true;
volatile bool feat_alarm    = false;
volatile uint32_t feat_lastSeen = 0;   // millis() of last contact

// ================= GLOBALS =================
// OLED display modes, cycled by a front-panel button mapped to ACT_OLED_MODE.
enum OledMode : uint8_t { OLED_TIME, OLED_THERMO, OLED_SECURITY, OLED_MODE_COUNT };
volatile uint8_t oledMode = OLED_TIME;   // default: clock

#define OLED_W 128
#define OLED_H 32
#define OLED_ADDR 0x3C
Adafruit_SSD1306 u8g2(OLED_W, OLED_H, &Wire, -1);
Adafruit_seesaw ss;       
Adafruit_seesaw ssSlider; 

SemaphoreHandle_t i2cMutex;
volatile bool ssEncoderFound = false;
volatile bool ssSliderFound  = false;
volatile bool ssEncoderNeedsInit = false;
volatile bool ssSliderNeedsInit  = false;
// A hotswap disturbs the shared I2C bus, which can desync the OLED's command
// state and leave random artifacts. Set on any (re)appearance to force a full
// OLED re-init in oledTask.
volatile bool oledNeedsReinit = false;
volatile bool systemLocked = false;
RTC_DATA_ATTR bool isLocked = true; // Stored in RTC memory during sleep

int encoderValues[2] = {0, 0};
String lastMessage = "System Ready";

// --- Global Activity Tracking ---
int lastEncoderValues[3] = {0, 0, 0};
uint16_t globalV1 = 0;  // We'll use these to share slider data
uint16_t globalV2 = 0;
uint16_t lastGlobalV1 = 0;
uint16_t lastGlobalV2 = 0;

// Feature board link status: online if it polled/reported within 4s.
bool featureLinked() {
    return (feat_lastSeen != 0) && (millis() - feat_lastSeen < 4000);
}

// True while an unacknowledged intrusion alarm is active. All user controls
// (encoders, sliders, switches, front-panel buttons, web) are frozen until a
// fingerprint clears it. The fingerprint CLEAR_ALARM command bypasses this by
// calling featureEnqueue() directly, not through these gated paths.
bool controlsLocked() {
    return feat_alarm && featureLinked();
}

void enterDeepSleep();
void updateFingerprintLED(uint8_t mode);

void fingerprintTask(void *pv) {
    fpSerial.begin(57600, SERIAL_8N1, 39, 38);
    
    if (!finger.verifyPassword()) {
        Serial.println("Fingerprint sensor NOT found");
        vTaskDelete(NULL);
    }

    unsigned long lockStartTime = millis();
    const unsigned long lockTimeout = 300000; // 30 seconds to sleep if locked

    while (1) {
        // --- LOCK LOGIC (Button Pin 9) ---
        if (digitalRead(LOCK_PIN) == LOW) {
            isLocked = true;
            Serial.println("[SECURITY] Manual Lock Triggered.");
            updateFingerprintLED(FINGERPRINT_LED_RED);
            TASK_DELAY(1000); 
            enterDeepSleep(); // Immediately go to sleep after locking
        }

        // --- INTRUSION (reported by feature board via /api/fstatus) ---
        // Feature LIS3DH tamper -> feat_alarm. Show breathing-red FP light and
        // hold here (OLED shows the alert). The alarm can ONLY be dismissed by
        // a valid enrolled fingerprint; on match we tell the feature to clear.
        static bool lastFeatAlarm = false;
        if (feat_alarm && featureLinked()) {
            if (!lastFeatAlarm) {
                Serial.println("[SECURITY] Intrusion! Scan enrolled finger to clear.");
                updateFingerprintLED(FINGERPRINT_LED_RED);   // breathing red
                lastFeatAlarm = true;
            }

            // Require a valid enrolled fingerprint to clear the alarm.
            if (finger.getImage() == FINGERPRINT_OK &&
                finger.image2Tz() == FINGERPRINT_OK &&
                finger.fingerSearch() == FINGERPRINT_OK &&
                finger.fingerID >= 1) {
                Serial.printf("[SECURITY] Alarm cleared by finger ID %d\n", finger.fingerID);
                featureEnqueue(DEVICE_SECURITY, PARAM_CLEAR_ALARM, 0, false);
                updateFingerprintLED(FINGERPRINT_LED_BLUE);
                // feat_alarm will drop on the feature's next status report.
            }

            TASK_DELAY(100);
            continue;
        }
        if (lastFeatAlarm) {           // alarm just cleared: drop the override
            lastFeatAlarm = false;
            if (isLocked) updateFingerprintLED(FINGERPRINT_LED_FLASHING);
        }

        // --- UNLOCK LOGIC ---
        if (isLocked) {
            finger.LEDcontrol(FINGERPRINT_LED_FLASHING, 25, FINGERPRINT_LED_PURPLE);  

            int p = finger.getImage();
            
            if (p == FINGERPRINT_OK) {
                Serial.println("[SCAN] Image taken...");
                p = finger.image2Tz();
                
                if (p == FINGERPRINT_OK) {
                    // Use standard search instead of fast search for better accuracy
                    p = finger.fingerSearch(); 
                    
                    if (p == FINGERPRINT_OK) {
                        // WE HAVE A MATCH!
                        Serial.printf("[AUTH] Match Found! ID: %d | Confidence: %d\n", finger.fingerID, finger.confidence);
                        
                        // Accept ANY of your 3 enrolled fingers
                        if (finger.fingerID >= 1) {
                            isLocked = false;
                            updateFingerprintLED(FINGERPRINT_LED_BLUE);
                            Serial.println("[AUTH] Unlocked.");
                        }
                    } else if (p == FINGERPRINT_NOTFOUND) {
                        Serial.println("[AUTH] Denied: Finger not recognized.");
                        updateFingerprintLED(FINGERPRINT_LED_RED);
                    } else {
                        Serial.printf("[AUTH] Error: %d\n", p);
                    }
                }
            }
            else if (millis() - lockStartTime > lockTimeout) {
                Serial.println("[POWER] Lock timeout reached. Deep Sleep to save battery.");
                enterDeepSleep();
            }
        } else {
            // --- AUTO-SLEEP LOGIC ---
            static unsigned long lastActivityTime = millis();
            const unsigned long idleTimeout = 30000; // 5 minutes

            bool isActive = false;

            // Check Encoders for movement
            for(int i=0; i<3; i++) {
                if(encoderValues[i] != lastEncoderValues[i]) {
                    isActive = true;
                    lastEncoderValues[i] = encoderValues[i];
                }
            }

            // Check Sliders for movement
            if(abs((int)globalV1 - (int)lastGlobalV1) > 10 || abs((int)globalV2 - (int)lastGlobalV2) > 10) {
                isActive = true;
                lastGlobalV1 = globalV1;
                lastGlobalV2 = globalV2;
            }

            if (isActive) {
                lastActivityTime = millis();
                Serial.println("[TIMER] Activity detected, resetting idle clock.");
            }

            // Sleep if idle

            /*
            if (millis() - lastActivityTime > idleTimeout) {
                Serial.println("[POWER] Idle timeout. Sleeping...");
                isLocked = true;
                updateFingerprintLED(FINGERPRINT_LED_RED);
                vTaskDelay(pdMS_TO_TICKS(500));
                enterDeepSleep();
            }*/
        }

        TASK_DELAY(100); 
    }
}

// ================= POWER MANAGEMENT =================

void enterDeepSleep() {
    Serial.println("[POWER] Entering Deep Sleep...");

    finger.LEDcontrol(FINGERPRINT_LED_OFF, 0, 0);
    TASK_DELAY(50);

    // Power the OLED off (charge pump + panel) so it goes dark in deep sleep.
    u8g2.clearDisplay();
    u8g2.display();
    u8g2.ssd1306_command(SSD1306_DISPLAYOFF);

    // GPIO40 is not valid RTC pin
    // rtc_gpio_init(WAKE_PIN);
    // rtc_gpio_set_direction(WAKE_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    // rtc_gpio_pulldown_dis(WAKE_PIN);
    // rtc_gpio_pullup_dis(WAKE_PIN);

    rtc_gpio_init(GPIO_NUM_9);
    rtc_gpio_set_direction(GPIO_NUM_9, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(GPIO_NUM_9);

    // EXT0 for the Fingerprint (HIGH)
    //esp_sleep_enable_ext0_wakeup(WAKE_PIN, 1); 
    
    // EXT1 for Pin 9 (LOW)
    esp_sleep_enable_ext1_wakeup(1ULL << LOCK_PIN, ESP_EXT1_WAKEUP_ALL_LOW);

    Serial.flush();
    esp_deep_sleep_start();
}

void checkWakeupReason() {
    esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
    if (wakeup_reason == ESP_SLEEP_WAKEUP_EXT0) {
        Serial.println("[POWER] Woke up by Fingerprint Touch");
    } else {
        Serial.println("[POWER] Normal Power On");
    }
}

void updateFingerprintLED(uint8_t mode) {
    if (mode == FINGERPRINT_LED_RED) {
        finger.LEDcontrol(FINGERPRINT_LED_BREATHING, 100, FINGERPRINT_LED_RED);
    } else if (mode == FINGERPRINT_LED_BLUE) {
        finger.LEDcontrol(FINGERPRINT_LED_BREATHING, 100, FINGERPRINT_LED_BLUE);
    } else if (mode == FINGERPRINT_LED_FLASHING) {
        finger.LEDcontrol(FINGERPRINT_LED_FLASHING, 25, FINGERPRINT_LED_PURPLE);
    }
}


void uiTask(void*) {
    // 1. Setup
    for (int i = 0; i < 9; i++) {
        pinMode(uiPins[i], INPUT_PULLUP);
    }
    pinMode(ENC_A, INPUT_PULLUP);
    pinMode(ENC_B, INPUT_PULLUP);
    
    static bool lastPinStates[9] = {true};
    static int lastEncA = HIGH;
    static int menuIndex = 0;

    Serial.println("[UI] Navigation Task Started.");

    while (1) {

        if (isLocked) {
            TASK_DELAY(100);
            continue;
        }

        static unsigned long lastActivityTime = millis();
        const unsigned long idleTimeout = 30000; // 5 minutes

        bool isActive = false;

        // --- A. ROTARY ENCODER (Navigation + mappable knob) ---
        // Rotation drives menuIndex and also a 0-100 value routed via SRC_NAVENC
        // (configurable in the web UI; defaults to WLED brightness).
        static int navValue = 0;
        int currentA = digitalRead(ENC_A);
        if (currentA != lastEncA && currentA == LOW) {
            int dir = (digitalRead(ENC_B) != currentA) ? +1 : -1;
            menuIndex += dir;
            navValue = constrain(navValue + dir * 3, 0, 100);   // step 3 per detent
            emitControl(SRC_NAVENC, navValue, true);
            Serial.printf("[UI] Nav %s -> idx %d, val %d\n", dir > 0 ? "Down" : "Up", menuIndex, navValue);
            isActive = true;
        }
        lastEncA = currentA;

        // --- 9 SWITCHES (Assignments & Actions) ---
        for (int i = 0; i < 9; i++) {
            bool currentState = digitalRead(uiPins[i]);
            
            if (currentState != lastPinStates[i]) {
                if (currentState == LOW) { // Button Pressed
                    Serial.printf("[UI] Button Pin %d Clicked!\n", uiPins[i]);
                    isActive = true;

                    if (controlsLocked()) {            // intrusion: ignore controls
                        Serial.println("[SECURITY] Controls locked (intrusion) - scan finger");
                        lastPinStates[i] = currentState;
                        TASK_DELAY(20);
                        continue;
                    }

                    switch (uiActions[i].action) {
                        case ACT_SELECT:
                            Serial.println("Action: Select/Enter");
                            break;
                        case ACT_LOCK:
                            systemLocked = !systemLocked;
                            Serial.printf("Action: System %s\n", systemLocked ? "LOCKED" : "UNLOCKED");
                            break;
                        case ACT_WLED_TOGGLE:
                            wledPowerReq = true;  // wledTask handles the HTTP
                            Serial.println("Action: WLED screen toggle");
                            break;
                        case ACT_FEATURE:
                            sendTarget(uiActions[i].device, uiActions[i].param, 127, false);
                            Serial.printf("Action: target dev %d param %d\n", uiActions[i].device, uiActions[i].param);
                            break;
                        case ACT_OLED_MODE:
                            oledMode = (oledMode + 1) % OLED_MODE_COUNT;
                            Serial.printf("Action: OLED mode -> %d\n", oledMode);
                            break;
                        default:
                            Serial.println("Action: (unmapped)");
                            break;
                    }
                }
                lastPinStates[i] = currentState;
                TASK_DELAY(20); // Debounce
            }
        }

        if (isActive) {
            lastActivityTime = millis();
            Serial.println("[TIMER] Activity detected, resetting idle clock.");
        }

        TASK_DELAY(5); 
    }
}

// ================= TASK: MULTI-CONTROL (0x49) =================
void multiControlTask(void*) {
    static int lastEnc1State = 0;
    static bool lastEnc1Btn = false;
    static int lastEnc2State = 0;
    static bool lastEnc2Btn = false;
    static bool lastSw3 = false;
    static bool lastSw4 = false;
    static uint32_t tSw1 = 0, tSw2 = 0, tSw3 = 0, tSw4 = 0;   // debounce timestamps
    const uint32_t SW_DEBOUNCE = 60;                          // ms lockout per switch

    static const int8_t encTable[16] = {0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};

    const uint32_t mask = (1UL << ENC1_A) | (1UL << ENC1_B) | (1UL << ENC1_SW) | 
                           (1UL << ENC2_A) | (1UL << ENC2_B) | (1UL << ENC2_SW) | 
                           (1UL << SW_3) | (1UL << SW_4);

    while (1) {
        if (!ssEncoderFound || isLocked) {
            TASK_DELAY(100);
            continue;
        }

        static unsigned long lastActivityTime = millis();
        const unsigned long idleTimeout = 30000; // 5 minutes

        bool isActive = false;

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            if (ssEncoderNeedsInit) {
                if (ss.begin(0x49)) {
                    ss.pinModeBulk(mask, INPUT_PULLUP);
                    uint32_t startupVals = ss.digitalReadBulk(mask);
                    
                    lastEnc1State = ((startupVals >> ENC1_A) & 0x1) << 1 | ((startupVals >> ENC1_B) & 0x1);
                    lastEnc2State = ((startupVals >> ENC2_A) & 0x1) << 1 | ((startupVals >> ENC2_B) & 0x1);
                    lastEnc1Btn = !((startupVals >> ENC1_SW) & 0x1);
                    lastEnc2Btn = !((startupVals >> ENC2_SW) & 0x1);
                    lastSw3 = !((startupVals >> SW_3) & 0x1);
                    lastSw4 = !((startupVals >> SW_4) & 0x1);
                    
                    ssEncoderNeedsInit = false;
                    Serial.println("[Hotswap] 0x49 Initialized & States Primed");

                    isActive = true;
                }
            }

            uint32_t pinValues = ss.digitalReadBulk(mask);
            xSemaphoreGive(i2cMutex);

            if (pinValues == 0xFFFFFFFF || pinValues == 0) {
                ssEncoderFound = false;
                continue; 
            }

            bool enc1A = (pinValues >> ENC1_A) & 0x1;
            bool enc1B = (pinValues >> ENC1_B) & 0x1;
            bool enc1Btn = !((pinValues >> ENC1_SW) & 0x1);
            bool enc2A = (pinValues >> ENC2_A) & 0x1;
            bool enc2B = (pinValues >> ENC2_B) & 0x1;
            bool enc2Btn = !((pinValues >> ENC2_SW) & 0x1);
            bool sw3 = !((pinValues >> SW_3) & 0x1);
            bool sw4 = !((pinValues >> SW_4) & 0x1);

            // Encoder 1 (Scaled 0-127)
            int state1 = (enc1A << 1) | enc1B;
            if (state1 != lastEnc1State) {
                int delta = encTable[(lastEnc1State << 2) | state1];
                if (delta) {
                    encoderValues[0] = constrain(encoderValues[0] + delta, 0, 100);
                    emitControl(SRC_ENC1, encoderValues[0], true);
                    Serial.printf("Enc 1: %d\n", encoderValues[0]);
                }
                lastEnc1State = state1;
                isActive = true;
            }

            // Encoder 2 (Scaled 0-127)
            int state2 = (enc2A << 1) | enc2B;
            if (state2 != lastEnc2State) {
                int delta = encTable[(lastEnc2State << 2) | state2];
                if (delta) {
                    encoderValues[1] = constrain(encoderValues[1] + delta, 0, 100);
                    emitControl(SRC_ENC2, encoderValues[1], true);
                    Serial.printf("Enc 2: %d\n", encoderValues[1]);
                }
                lastEnc2State = state2;
                isActive = true;
            }

            // Switches: fire only on the press edge, with a per-switch debounce
            // lockout so contact bounce can't trigger multiple times per tap.
            uint32_t now = millis();
            if (enc1Btn != lastEnc1Btn && now - tSw1 > SW_DEBOUNCE) {
                tSw1 = now; lastEnc1Btn = enc1Btn;
                if (enc1Btn) { emitControl(SRC_SW1, 127, false); Serial.println("Btn 1 Press"); isActive = true;}
            }
            if (enc2Btn != lastEnc2Btn && now - tSw2 > SW_DEBOUNCE) {
                tSw2 = now; lastEnc2Btn = enc2Btn;
                if (enc2Btn) { emitControl(SRC_SW2, 127, false); Serial.println("Btn 2 Press"); isActive = true;}
            }
            if (sw3 != lastSw3 && now - tSw3 > SW_DEBOUNCE) {
                tSw3 = now; lastSw3 = sw3;
                if (sw3) { emitControl(SRC_SW3, 127, false); Serial.println("Sw 3 Press"); isActive = true;}
            }
            if (sw4 != lastSw4 && now - tSw4 > SW_DEBOUNCE) {
                tSw4 = now; lastSw4 = sw4;
                if (sw4) { emitControl(SRC_SW4, 127, false); Serial.println("Sw 4 Press"); isActive = true;}
            }
        }
        if (isActive) {
            lastActivityTime = millis();
            Serial.println("[TIMER] Activity detected, resetting idle clock.");
        }

        TASK_DELAY(10); 
    }
}

// ================= TASK: SLIDER (0x67) =================
void sliderTask(void*) {
    static uint16_t lastV1 = 0, lastV2 = 0;
    static int lastSent1 = -1, lastSent2 = -1;   // last 0-100 value emitted
    static unsigned long lastInitTime = 0;

    const uint16_t noiseThreshold = 6;
    const uint16_t jumpThreshold = 60;   // raw delta that *might* be crosstalk
    const uint16_t snapMargin = 15;
    const uint16_t settleTime = 500;

    while (1) {
        if (!ssSliderFound || isLocked) {
            TASK_DELAY(50);
            continue;
        }

        // NOTE: don't digitalRead(I2C_SDA/SCL) for disconnect detection — those
        // are the live I2C bus pins owned by Wire. They read LOW whenever any
        // device (incl. the OLED's frequent flush) is mid-transfer, which
        // false-trips a "disconnect" and stalls fader output. i2cScannerTask
        // already detects 0x67 presence via ACK, race-free.

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            if (ssSliderNeedsInit) {
                if (ssSlider.begin(0x67)) {
                    ssSlider.SWReset();
                    xSemaphoreGive(i2cMutex);
                    TASK_DELAY(150);
                    if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
                        lastV1 = ssSlider.analogRead(4);
                        lastV2 = ssSlider.analogRead(5);
                        lastInitTime = millis();
                        ssSliderNeedsInit = false;
                        Serial.println("[Hotswap] 0x67 Ready.");
                    }
                } else {
                    ssSliderFound = false;
                }
            }

            uint16_t v1 = ssSlider.analogRead(4);
            uint16_t v2 = ssSlider.analogRead(5);
            xSemaphoreGive(i2cMutex);

            globalV1 = v1; 
            globalV2 = v2;

            // Safety Guards
            if (v1 > 1023 || v2 > 1023) { ssSliderFound = false; continue; }
            if (v1 == 0 && v2 == 0 && (lastV1 > 100 || lastV2 > 100)) {
                ssSliderFound = false;
                Serial.println("[Hotswap] 0x67 Zero-Spike Detected.");
                continue;
            }
            if (millis() - lastInitTime < settleTime) { TASK_DELAY(20); continue; }

            // --- SLIDER 1 ---
            // Send on every movement above the noise floor. Reject only true
            // channel crosstalk (big jump that lands right on the other slider).
            // Emit each distinct 0-100 step so fast sweeps capture every value.
            if (abs((int)v1 - (int)lastV1) > noiseThreshold) {
                bool crosstalk = (abs((int)v1 - (int)lastV1) > jumpThreshold) && (abs((int)v1 - (int)v2) < snapMargin);
                if (!crosstalk) {
                    lastV1 = v1;
                    int val = constrain(map(v1, 10, 1010, 0, 100), 0, 100);
                    if (val != lastSent1) {
                        lastSent1 = val;
                        emitControl(SRC_SLI1, val, true);
                        Serial.printf("Slider 1 -> %d (Raw: %d)\n", val, v1);
                    }
                }
            }

            // --- SLIDER 2 ---
            if (abs((int)v2 - (int)lastV2) > noiseThreshold) {
                bool crosstalk = (abs((int)v2 - (int)lastV2) > jumpThreshold) && (abs((int)v2 - (int)v1) < snapMargin);
                if (!crosstalk) {
                    lastV2 = v2;
                    int val = constrain(map(v2, 10, 1010, 0, 100), 0, 100);
                    if (val != lastSent2) {
                        lastSent2 = val;
                        emitControl(SRC_SLI2, val, true);
                        Serial.printf("Slider 2 -> %d (Raw: %d)\n", val, v2);
                    }
                }
            }
        }
        TASK_DELAY(15);
    }
}

// ================= SCANNER & SYSTEM =================
void i2cScannerTask(void*) {
    static uint8_t encConfirmCount = 0;
    static uint8_t sliConfirmCount = 0;

    while (1) {
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            Wire.beginTransmission(0x49);
            if (Wire.endTransmission() == 0) {
                if (!ssEncoderFound) {
                    if (++encConfirmCount > 2) {
                        ssEncoderFound = true;
                        ssEncoderNeedsInit = true;
                        oledNeedsReinit = true;   // bus was disturbed by hotswap
                    }
                }
            } else {
                ssEncoderFound = false;
                encConfirmCount = 0;
            }

            Wire.beginTransmission(0x67);
            if (Wire.endTransmission() == 0) {
                if (!ssSliderFound) {
                    if (++sliConfirmCount > 2) {
                        ssSliderFound = true;
                        ssSliderNeedsInit = true;
                        oledNeedsReinit = true;   // bus was disturbed by hotswap
                    }
                }
            } else {
                ssSliderFound = false;
                sliConfirmCount = 0;
            }
            xSemaphoreGive(i2cMutex);
        }
        TASK_DELAY(500); 
    }
}

void statusLedTask(void* pv) {
    pinMode(STATUS_LED_PIN, OUTPUT);

    while (1) {
        if (featureLinked()) {
            // Solid when the feature board is connected
            digitalWrite(STATUS_LED_PIN, HIGH);
            TASK_DELAY(500);
        } else {
            // Slow blink when disconnected (1 second on, 1 second off)
            digitalWrite(STATUS_LED_PIN, HIGH);
            TASK_DELAY(1000);
            digitalWrite(STATUS_LED_PIN, LOW);
            TASK_DELAY(1000);
        }
    }
}

// ================= TASK: WLED MATRIX (16x16) =================
// Own task so blocking HTTP never stalls the UI tasks.

// POST a raw JSON body to WLED's state endpoint. Returns HTTP status or <0.
int wledSend(const String& json) {
    if (WiFi.status() != WL_CONNECTED) return -1;

    HTTPClient http;
    http.begin(String(WLED_HOST) + "/json/state");
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(json);
    if (code > 0) {
        Serial.printf("[wled] POST %s -> %d\n", json.c_str(), code);
    } else {
        Serial.printf("[wled] POST failed: %s\n", http.errorToString(code).c_str());
    }
    http.end();
    return code;
}

// Turn the WLED screen on or off.
void wledPower(bool on) {
    wledSend(on ? "{\"on\":true}" : "{\"on\":false}");
}

// Set master brightness (0-255). Also forces power on.
void wledSetBrightness(int bri) {
    if (bri < 0) bri = 0; if (bri > 255) bri = 255;
    wledSend("{\"on\":true,\"bri\":" + String(bri) + "}");
}

// Apply a preset by number.
void wledApplyPreset(int ps) {
    wledCurPreset = ps;
    wledSend("{\"on\":true,\"ps\":" + String(ps) + "}");
}

// Current time. Prefers the NTP-synced RTC; falls back to the manually-set
// H:M + elapsed millis when no network time is available.
void wledCurrentTime(int &h, int &m) {
    if (timeSynced) {
        struct tm ti;
        if (getLocalTime(&ti, 0)) {   // 0 = non-blocking
            h = ti.tm_hour; m = ti.tm_min;
            return;
        }
    }
    uint32_t elapsedMin = (millis() - wledClockAnchorMs) / 60000UL;
    int total = (wledClockH * 60 + wledClockM + (int)elapsedMin) % 1440;
    h = total / 60;
    m = total % 60;
}

// Push "HH:MM" to WLED's Scrolling Text effect on segment 0. WLED has no NTP on
// its AP, so we send the already-formatted string (not the #HHMM placeholder).
void wledShowClock() {
    int h, m; wledCurrentTime(h, m);
    char buf[6];
    snprintf(buf, sizeof(buf), "%02d:%02d", h, m);
    // pl:-1 stops any running WLED playlist so it can't overwrite the clock.
    wledSend("{\"on\":true,\"pl\":-1,\"seg\":[{\"id\":0,\"fx\":" + String(WLED_SCROLLTEXT_FX) +
             ",\"n\":\"" + String(buf) + "\"}]}");
    Serial.printf("[wled] clock %s\n", buf);
}

void netTask(void*) {
    // Single STA radio, time-shared. Phased, fully non-blocking state machine:
    //   1. (optional) join the home network, NTP-sync the RTC, then disconnect
    //   2. join the WLED AP and service matrix commands / push the clock
    // Periodically re-syncs the RTC from NTP if a home network is configured.
    enum { N_TIME_CONNECT, N_TIME_WAIT, N_WLED_IDLE, N_WLED_CONNECTING, N_WLED_ONLINE };
    int state = (homeSsid[0]) ? N_TIME_CONNECT : N_WLED_IDLE;
    uint32_t t0 = 0, lastRetry = 0, lastSync = 0;
    const uint32_t connectTimeout = 15000;          // give up on a join after 15s
    const uint32_t ntpTimeout     = 15000;          // give up waiting for NTP after 15s
    const uint32_t retryGap       = 2000;           // wait before re-attempting
    const uint32_t resyncEvery    = 6UL * 3600000UL;// re-NTP every 6h

    while (1) {
        wl_status_t st = WiFi.status();

        switch (state) {
            // ---- Phase 1: home network for NTP ----
            case N_TIME_CONNECT:
                Serial.printf("[net] joining home '%s' for time...\n", homeSsid);
                WiFi.mode(WIFI_AP_STA);             // keep config AP up
                WiFi.begin(homeSsid, homePass);
                configTime(tzOffsetMin * 60, 0, "pool.ntp.org", "time.nist.gov");
                t0 = millis();
                state = N_TIME_WAIT;
                break;

            case N_TIME_WAIT: {
                struct tm ti;
                if (st == WL_CONNECTED && getLocalTime(&ti, 0)) {
                    timeSynced = true;
                    lastSync = millis();
                    Serial.printf("[net] time synced %02d:%02d, leaving home net\n", ti.tm_hour, ti.tm_min);
                    WiFi.disconnect(false, false);  // keep STA mode, drop the home link
                    lastRetry = millis();
                    state = N_WLED_IDLE;
                } else if (millis() - t0 >= ntpTimeout) {
                    Serial.println("[net] NTP timeout, moving on to WLED");
                    WiFi.disconnect(false, false);
                    lastRetry = millis();
                    state = N_WLED_IDLE;
                }
                break;
            }

            // ---- Phase 2: WLED AP ----
            case N_WLED_IDLE:
                if (millis() - lastRetry >= retryGap) {
                    Serial.printf("[wled] connecting to %s ...\n", WLED_SSID);
                    WiFi.mode(WIFI_AP_STA);
                    WiFi.begin(WLED_SSID, WLED_PASSWORD);
                    t0 = millis();
                    state = N_WLED_CONNECTING;
                }
                break;

            case N_WLED_CONNECTING:
                if (st == WL_CONNECTED) {
                    wledConnected = true;
                    state = N_WLED_ONLINE;
                    Serial.printf("[wled] connected, IP %s\n", WiFi.localIP().toString().c_str());
                } else if (millis() - t0 >= connectTimeout) {
                    Serial.println("[wled] connect timeout, retrying");
                    lastRetry = millis();
                    state = N_WLED_IDLE;
                }
                break;

            case N_WLED_ONLINE:
                if (st != WL_CONNECTED) {
                    wledConnected = false;
                    lastRetry = millis();
                    state = N_WLED_IDLE;
                    break;
                }
                // Time to re-sync the RTC? Drop WLED, go back to the home net.
                if (homeSsid[0] && millis() - lastSync >= resyncEvery) {
                    Serial.println("[net] periodic re-sync, leaving WLED");
                    wledConnected = false;
                    WiFi.disconnect(false, false);
                    state = N_TIME_CONNECT;
                    break;
                }
                // Handle a pending power toggle request from the UI button.
                if (wledPowerReq) {
                    wledPowerReq = false;
                    wledPowerOn = !wledPowerOn;
                    wledPower(wledPowerOn);
                    Serial.printf("[wled] screen %s\n", wledPowerOn ? "ON" : "OFF");
                }
                if (wledBriReq >= 0) {
                    int b = wledBriReq; wledBriReq = -1;
                    wledPowerOn = true;
                    wledSetBrightness(b);
                    Serial.printf("[wled] brightness %d\n", b);
                }
                if (wledNextPresetReq) {
                    wledNextPresetReq = false;
                    int ps = wledCurPreset + 1; if (ps > WLED_MAX_PRESET) ps = 1;
                    wledApplyPreset(ps);
                    Serial.printf("[wled] next preset %d\n", ps);
                }
                if (wledRandPresetReq) {
                    wledRandPresetReq = false;
                    int ps = random(1, WLED_MAX_PRESET + 1);
                    wledApplyPreset(ps);
                    Serial.printf("[wled] random preset %d\n", ps);
                }
                if (wledPresetReq >= 0) {
                    int ps = wledPresetReq; wledPresetReq = -1;
                    wledApplyPreset(ps);
                    Serial.printf("[wled] preset %d\n", ps);
                }
                // Clock: while enabled, reassert the time every few seconds so the
                // core's display wins over manual changes / a running WLED preset
                // or playlist. wledClockReq forces an immediate push.
                if (wledClockOn) {
                    static uint32_t lastClockPush = 0;
                    const uint32_t clockRefreshMs = 3000;
                    if (wledClockReq || millis() - lastClockPush >= clockRefreshMs) {
                        lastClockPush = millis();
                        wledClockReq = false;
                        wledShowClock();
                    }
                }
                break;
        }

        TASK_DELAY(50);
    }
}

// ================= CONFIG PERSISTENCE (NVS) =================
void savePrefs() {
    prefs.begin("midicfg", false);
    prefs.putBytes("btnmap2", uiActions, sizeof(uiActions));   // v2: struct gained feature device/param
    prefs.putBytes("ctrlmap", ctrlMap, sizeof(ctrlMap));
    prefs.end();
}

// Home WiFi/timezone are saved separately so a config-map save doesn't touch them.
void saveWifiPrefs() {
    prefs.begin("midicfg", false);
    prefs.putString("hssid", homeSsid);
    prefs.putString("hpass", homePass);
    prefs.putInt("tzmin", tzOffsetMin);
    prefs.end();
}

void loadPrefs() {
    initDefaultButtonMap();           // sensible defaults first
    initDefaultCtrlMap();
    prefs.begin("midicfg", true);     // read-only
    if (prefs.isKey("btnmap2")) prefs.getBytes("btnmap2", uiActions, sizeof(uiActions));
    if (prefs.isKey("ctrlmap")) prefs.getBytes("ctrlmap", ctrlMap, sizeof(ctrlMap));
    if (prefs.isKey("hssid")) prefs.getString("hssid", homeSsid, sizeof(homeSsid));
    if (prefs.isKey("hpass")) prefs.getString("hpass", homePass, sizeof(homePass));
    tzOffsetMin = prefs.getInt("tzmin", 0);
    prefs.end();
}

// ================= WEB UI =================
static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MIDI Core Config</title>
<style>
 body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#eee}
 header{background:#1d1d28;padding:16px 20px;font-size:20px;font-weight:600}
 .wrap{max-width:760px;margin:0 auto;padding:20px}
 h2{margin:24px 0 8px;font-size:16px;color:#9ad}
 table{width:100%;border-collapse:collapse;margin-bottom:8px}
 td,th{padding:6px 8px;border-bottom:1px solid #2a2a38;text-align:left;font-size:14px}
 select,input{background:#22222e;color:#eee;border:1px solid #3a3a4a;border-radius:6px;padding:5px}
 input[type=number]{width:64px}
 button{background:#3a6df0;color:#fff;border:0;border-radius:8px;padding:10px 18px;font-size:15px;cursor:pointer}
 button:active{opacity:.8}
 .pill{display:inline-block;padding:2px 10px;border-radius:12px;font-size:13px}
 .on{background:#1c5e2a;color:#7fe39a}.off{background:#5e1c1c;color:#e37f7f}
 .grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
 .card{background:#1b1b26;border-radius:10px;padding:12px}
 #msg{margin-left:12px;color:#7fe39a}
 .pad{display:grid;grid-template-columns:repeat(4,1fr);gap:10px;max-width:460px;
      background:#15151e;border:1px solid #2a2a38;border-radius:14px;padding:14px}
 .key{background:#262633;border:1px solid #3a3a4a;border-radius:10px;padding:12px 8px;
      text-align:center;cursor:pointer;user-select:none;transition:.1s}
 .key:hover{border-color:#3a6df0;background:#2c2c3d}
 .key.sel{border-color:#3a6df0;box-shadow:0 0 0 2px #3a6df0 inset}
 .key.fixed{opacity:.55;cursor:default}
 .key.fixed:hover{border-color:#3a3a4a;background:#262633}
 .kp{font-size:12px;color:#9ad;letter-spacing:.5px}
 .kl{font-size:13px;margin-top:8px;min-height:34px;display:flex;align-items:center;justify-content:center;line-height:1.2}
 #keyedit{margin-top:12px;max-width:460px}
 .ctrl{background:#1b1b26;border:1px solid #2a2a38;border-radius:10px;padding:12px}
 .ctrl h4{margin:0 0 6px;font-size:14px;color:#cdd}
 .ctrl label{display:block;font-size:12px;color:#9ad;margin:8px 0 3px}
 .ctrl select,#navsel select{width:100%}
 .navrow{display:flex;align-items:center;gap:14px;margin-bottom:14px}
 .navrow .nx{flex:1}
 .knob{width:46px;height:46px;border-radius:50%;border:3px solid #3a6df0;background:#262633;
       display:flex;align-items:center;justify-content:center;font-size:11px;color:#9ad;flex:0 0 auto}
</style></head><body>
<header>MIDI Core &mdash; Configuration</header>
<div class="wrap">

 <h2>Connected Devices</h2>
 <div class="grid" id="status"></div>

 <h2>Macropad</h2>
 <p style="font-size:13px;color:#888;margin:0 0 8px">Rotary turn is mappable; its push (GPIO9) is Power. Tap a key to set its action.</p>
 <div class="card">
  <div class="navrow">
   <div class="knob">ROT</div>
   <div class="nx"><label>Nav rotary turn &rarr; target</label><span id="navsel"></span></div>
   <div style="font-size:12px;color:#888">Push:<br><b>Power</b></div>
  </div>
  <div id="pad" class="pad"></div>
 </div>
 <div id="keyedit" class="card" style="display:none"></div>
 <div id="btnstore" style="display:none"></div>

 <h2>2K2B &mdash; Encoders</h2>
 <div class="grid" id="encpanel"></div>

 <h2>Sliders</h2>
 <div class="grid" id="slipanel"></div>

 <p><button onclick="save()">Save</button><span id="msg"></span></p>

 <h2>Feature Board Controls</h2>
 <div id="featpanel" class="card">
  <div id="featstat" style="margin-bottom:10px"></div>
  <div class="grid">
   <div>Light:
    <button onclick="F(1,4,1)">On</button>
    <button onclick="F(1,4,0)">Off</button>
    <button onclick="F(1,3,0)">Color</button></div>
   <div>Lock:
    <button onclick="F(2,1,0)">Lock</button>
    <button onclick="F(2,2,0)">Unlock</button></div>
  </div>
  <p>Brightness <input type="range" min="0" max="100" value="50" onchange="F(1,2,this.value)"></p>
  <p>Fan <input type="range" min="0" max="100" value="0" onchange="F(3,1,this.value)"></p>
  <p>Setpoint <input type="range" min="50" max="90" value="72" oninput="this.nextElementSibling.textContent=this.value+'F'" onchange="F(4,1,this.value)"><span>72F</span></p>
  <div class="grid">
   <div>Auto fan:
    <button onclick="F(4,2,1)">On</button>
    <button onclick="F(4,2,0)">Off</button></div>
   <div>Alarm: <button onclick="F(5,1,0)">Clear</button></div>
  </div>
 </div>

 <h2>WLED Matrix</h2>
 <div class="card">
  <div class="grid">
   <div>Screen:
    <button onclick="W('pwr',1)">Power</button></div>
   <div>Preset:
    <button onclick="W('preset','next')">Next</button>
    <button onclick="W('preset','random')">Random</button></div>
  </div>
  <p>Brightness <input type="range" min="0" max="255" value="128" onchange="W('bri',this.value)"></p>
  <p>Clock <input type="time" id="clk">
   <button onclick="setClk()">Set</button>
   <button onclick="T({on:1})">Show</button>
   <button onclick="T({on:0})">Hide</button></p>
 </div>

 <h2>Network &amp; Time (NTP)</h2>
 <div class="card">
  <div id="timestat" style="margin-bottom:8px;font-size:13px;color:#9ad"></div>
  <p>Home WiFi <input id="hssid" placeholder="SSID"> <input id="hpass" type="password" placeholder="password"></p>
  <p>UTC offset (min) <input id="tz" type="number" value="0" style="width:90px">
   <button onclick="saveWifi()">Save</button></p>
  <p style="font-size:12px;color:#888">Joined once at boot to NTP-sync the clock (RTC keeps it after),
   then the module connects to WLED. Reboot to apply a new network. e.g. EST = -300, PST = -480.</p>
 </div>

</div>
<script>
// Core-local button actions (no feature target).
const COREACTS=[["0","None"],["1","Select/Enter"],["2","System Lock"],["3","WLED Toggle"],["5","OLED Mode"]];
// Targets: [packed device*16+param, label]. device 6 = WLED (handled on core).
const TARGETS=[[0,"None"],[18,"Light Brightness"],[17,"Light Toggle"],[19,"Light Color"],[20,"Light Power"],
               [33,"Lock"],[34,"Unlock"],[49,"Fan Speed"],[65,"Thermostat Setpoint"],[66,"Thermostat Auto"],[81,"Clear Alarm"],
               [97,"WLED Brightness"],[98,"WLED Next Preset"],[99,"WLED Random Preset"],[100,"WLED Power"]];
// Control-source indices (must match CtrlSrc in firmware).
const C={ENC1:0,ENC2:1,SLI1:2,SLI2:3,SW1:4,SW2:5,SW3:6,SW4:7,NAVENC:8};
let S={};
function dev(name,ok){return `<div class="card">${name} <span class="pill ${ok?'on':'off'}">${ok?'online':'offline'}</span></div>`}
function F(d,p,v){fetch('/api/feature',{method:'POST',body:new URLSearchParams({d,p,v})})}
function W(k,v){fetch('/api/wled',{method:'POST',body:new URLSearchParams({[k]:v})})}
function T(o){fetch('/api/time',{method:'POST',body:new URLSearchParams(o)})}
function setClk(){let t=document.getElementById('clk').value;if(!t)return;let p=t.split(':');T({h:p[0],m:p[1],on:1})}
function saveWifi(){
 let p=new URLSearchParams({ssid:document.getElementById('hssid').value,
   pass:document.getElementById('hpass').value,tz:document.getElementById('tz').value});
 fetch('/api/wifi',{method:'POST',body:p}).then(r=>r.text()).then(t=>{document.getElementById('msg').textContent=t});
}
// Macropad switches (2 rows x 4 cols). GPIO9 is the rotary push (Power), shown
// separately above. pin -> switch number for labels.
const PADLAYOUT=[10,11,12,13,14,21,47,48];
const SWNUM={10:1,11:2,12:3,13:4,14:5,21:6,47:7,48:8};
let built=false;
// A control->target dropdown (class "cm", read by save()). Preselects from
// S.cmap[i] (packed device*16+param).
function cmSelect(i){
 let v=S.cmap[i];
 let opts=TARGETS.map(t=>`<option value="${t[0]}"${t[0]==v?' selected':''}>${t[1]}</option>`).join('');
 return `<select class="cm" data-i="${i}">${opts}</select>`;
}
// A control card with one or more labelled target dropdowns. rows=[[label,idx],..]
function ctrlCard(title,rows){
 let b=rows.map(r=>`<label>${r[0]} &rarr; target</label>${cmSelect(r[1])}`).join('');
 return `<div class="ctrl"><h4>${title}</h4>${b}</div>`;
}
// Build the combined option list (core actions + feature/WLED targets) for a
// button, preselecting its current mapping. sel = "a<code>" or "t<packed>".
function btnOpts(sel){
 let o=COREACTS.map(a=>`<option value="a${a[0]}"${('a'+a[0])==sel?' selected':''}>${a[1]}</option>`).join('');
 o+=TARGETS.filter(t=>t[0]!=0).map(t=>`<option value="t${t[0]}"${('t'+t[0])==sel?' selected':''}>&rarr; ${t[1]}</option>`).join('');
 return o;
}
function valLabel(v){
 if(v[0]=='t'){let t=TARGETS.find(t=>t[0]==+v.substring(1));return t?t[1]:'?';}
 let a=COREACTS.find(a=>a[0]==v.substring(1));return a?a[1]:'None';
}
function btnSel(x){return (x.action==4)?('t'+x.ft):('a'+x.action);}
// Open the editor for one key (mirrors a hidden <select> used at save time).
function editKey(i){
 document.querySelectorAll('.key').forEach(k=>k.classList.toggle('sel',k.dataset.i==i));
 let hid=document.querySelector(`.bm[data-i="${i}"]`);
 let pin=document.querySelector(`.key[data-i="${i}"]`).dataset.pin;
 let e=document.getElementById('keyedit');
 e.innerHTML=`<b>GPIO ${pin}</b> action: <select id="ked">${hid.innerHTML}</select>`;
 let ked=document.getElementById('ked');ked.value=hid.value;
 ked.onchange=()=>{hid.value=ked.value;document.getElementById('kl'+i).textContent=valLabel(ked.value);};
 e.style.display='';
}
// Build all graphical config panels. Done once so the periodic status poll
// never clobbers unsaved edits.
function buildConfig(d){
 // Macropad: nav rotary turn target + 8 switch keys.
 document.getElementById('navsel').innerHTML=cmSelect(C.NAVENC);
 // Hidden selects (one per button) are the source of truth for save().
 let store='';d.btns.forEach((x,i)=>{store+=`<select class="bm" data-i="${i}">${btnOpts(btnSel(x))}</select>`});
 document.getElementById('btnstore').innerHTML=store;
 let pad='';PADLAYOUT.forEach(pin=>{
  let i=d.btns.findIndex(b=>b.pin==pin); if(i<0) return;
  let lbl=valLabel(btnSel(d.btns[i]));
  pad+=`<div class="key" data-i="${i}" data-pin="${pin}" onclick="editKey(${i})">`+
       `<div class="kp">SW${SWNUM[pin]} &middot; G${pin}</div><div class="kl" id="kl${i}">${lbl}</div></div>`});
 document.getElementById('pad').innerHTML=pad;
 // 2K2B: 2 encoders (turn + press) and 2 peripheral switches.
 document.getElementById('encpanel').innerHTML=
  ctrlCard('Encoder 1',[['Turn',C.ENC1],['Press',C.SW1]])+
  ctrlCard('Encoder 2',[['Turn',C.ENC2],['Press',C.SW2]])+
  ctrlCard('Switch 3 (peripheral)',[['Action',C.SW3]])+
  ctrlCard('Switch 4 (peripheral)',[['Action',C.SW4]]);
 // Sliders.
 document.getElementById('slipanel').innerHTML=
  ctrlCard('Slider 1',[['Position',C.SLI1]])+
  ctrlCard('Slider 2',[['Position',C.SLI2]]);
 built=true;
}
function load(){
 fetch('/api/status').then(r=>r.json()).then(d=>{S=d;
  document.getElementById('status').innerHTML=
   dev('2K2B Board',d.enc)+dev('Slider Board',d.slider)+
   dev('WLED Matrix',d.wled)+dev('Feature Board',d.feat.online);
  let f=d.feat,t=(f.temp>-1000)?f.temp+' F':'--';
  document.getElementById('featstat').innerHTML=
   `Temp <b>${t}</b> &nbsp; Fan <b>${f.fan}%</b> &nbsp; Light <b>${f.light?'on':'off'}</b> &nbsp; `+
   `Lock <b>${f.lock?'locked':'open'}</b> &nbsp; Auto <b>${f.auto?'on':'off'}</b>`+
   (f.alarm?` &nbsp; <span class="pill off">INTRUDER</span>`:'');
  document.getElementById('timestat').innerHTML=
   `Clock <b>${d.clock}</b> &nbsp; ${d.tsync?'<span class="pill on">NTP synced</span>':'<span class="pill off">not synced</span>'}`;
  if(!built){
   if(d.ssid) document.getElementById('hssid').value=d.ssid;
   document.getElementById('tz').value=d.tz;
   buildConfig(d);
  }
 })}
function save(){
 let p=new URLSearchParams();
 document.querySelectorAll('.bm').forEach(e=>p.append('m'+e.dataset.i,e.value));
 document.querySelectorAll('.cm').forEach(e=>p.append('c'+e.dataset.i,e.value));
 fetch('/api/save',{method:'POST',body:p}).then(r=>r.text()).then(t=>{
  document.getElementById('msg').textContent=t;
  document.getElementById('keyedit').style.display='none';
  built=false;setTimeout(load,300)})}   // rebuild pad from persisted state
load();setInterval(load,4000);
</script></body></html>
)HTML";

void handleRoot()   { webServer.send_P(200, "text/html", INDEX_HTML); }

void handleStatus() {
    String j = "{";
    j += "\"enc\":";    j += (ssEncoderFound ? "true" : "false");
    j += ",\"slider\":";j += (ssSliderFound ? "true" : "false");
    j += ",\"wled\":";  j += (wledConnected ? "true" : "false");
    j += ",\"btns\":[";
    for (int i = 0; i < 9; i++) {
        if (i) j += ",";
        j += "{\"pin\":" + String(uiPins[i]);
        j += ",\"action\":" + String(uiActions[i].action);
        j += ",\"ft\":" + String(uiActions[i].device * 16 + uiActions[i].param) + "}";  // packed feature target
    }
    j += "],\"cmap\":[";
    for (int i = 0; i < SRC_COUNT; i++) {
        if (i) j += ",";
        j += String(ctrlMap[i].device * 16 + ctrlMap[i].param);  // packed device<<4|param
    }
    // Feature board: online if seen within 4s.
    bool fOnline = (feat_lastSeen != 0) && (millis() - feat_lastSeen < 4000);
    j += "],\"feat\":{\"online\":";
    j += (fOnline ? "true" : "false");
    j += ",\"temp\":" + String(feat_tempF);
    j += ",\"fan\":"  + String(feat_fan);
    j += ",\"lock\":" + String(feat_lock ? 1 : 0);
    j += ",\"light\":" + String(feat_light ? 1 : 0);
    j += ",\"auto\":" + String(feat_auto ? 1 : 0);
    j += ",\"alarm\":" + String(feat_alarm ? 1 : 0);
    j += ",\"set\":" + String(feat_setpoint);
    j += "}";
    // Time/network status.
    int ch, cm; wledCurrentTime(ch, cm);
    char cbuf[6]; snprintf(cbuf, sizeof(cbuf), "%02d:%02d", ch, cm);
    j += ",\"tsync\":"; j += (timeSynced ? "true" : "false");
    j += ",\"clock\":\"" + String(cbuf) + "\"";
    j += ",\"ssid\":\"" + String(homeSsid) + "\"";
    j += ",\"tz\":" + String(tzOffsetMin);
    j += "}";
    webServer.send(200, "application/json", j);
}

// Feature board drains queued commands here. Response: "d,p,v;d,p,v;" (empty if none).
void handlePoll() {
    feat_lastSeen = millis();
    String out = "";
    if (cmdMutex && xSemaphoreTake(cmdMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        while (cmdHead != cmdTail) {
            FeatureCmd c = cmdQueue[cmdHead];
            cmdHead = (cmdHead + 1) % CMD_QUEUE_LEN;
            out += String(c.device) + "," + String(c.param) + "," + String(c.value) + ";";
        }
        xSemaphoreGive(cmdMutex);
    }
    webServer.send(200, "text/plain", out);
}

// Direct device control from the web UI: args d, p, v.
void handleFeature() {
    if (controlsLocked()) { webServer.send(423, "text/plain", "locked: intrusion"); return; }
    if (webServer.hasArg("d") && webServer.hasArg("p")) {
        uint8_t d = (uint8_t) webServer.arg("d").toInt();
        uint8_t p = (uint8_t) webServer.arg("p").toInt();
        uint8_t v = webServer.hasArg("v") ? (uint8_t) webServer.arg("v").toInt() : 0;
        featureEnqueue(d, p, v, false);
        webServer.send(200, "text/plain", "queued");
    } else {
        webServer.send(400, "text/plain", "need d,p");
    }
}

// Feature board reports its sensor/actuator state here: args temp,fan,lock,light,auto,alarm.
void handleFStatus() {
    feat_lastSeen = millis();
    if (webServer.hasArg("temp"))  feat_tempF = webServer.arg("temp").toInt();
    if (webServer.hasArg("set"))   feat_setpoint = webServer.arg("set").toInt();
    if (webServer.hasArg("fan"))   feat_fan   = webServer.arg("fan").toInt();
    if (webServer.hasArg("lock"))  feat_lock  = webServer.arg("lock").toInt() != 0;
    if (webServer.hasArg("light")) feat_light = webServer.arg("light").toInt() != 0;
    if (webServer.hasArg("auto"))  feat_auto  = webServer.arg("auto").toInt() != 0;
    if (webServer.hasArg("alarm")) feat_alarm = webServer.arg("alarm").toInt() != 0;
    webServer.send(200, "text/plain", "ok");
}

// WLED control from the web UI. args: pwr (toggle), bri (0-255),
// preset = "next" | "random" | <number>.
void handleWled() {
    if (controlsLocked()) { webServer.send(423, "text/plain", "locked: intrusion"); return; }
    if (webServer.hasArg("pwr"))  wledPowerReq = true;
    if (webServer.hasArg("bri"))  wledBriReq = webServer.arg("bri").toInt();
    if (webServer.hasArg("preset")) {
        String ps = webServer.arg("preset");
        if (ps == "next")        wledNextPresetReq = true;
        else if (ps == "random") wledRandPresetReq = true;
        else                     wledPresetReq = ps.toInt();
    }
    webServer.send(200, "text/plain", "ok");
}

// Clock control. args: h (0-23), m (0-59) to set the time; on=0|1 to show/hide
// the clock on the WLED matrix.
void handleTime() {
    if (webServer.hasArg("h") && webServer.hasArg("m")) {
        wledClockH = constrain(webServer.arg("h").toInt(), 0, 23);
        wledClockM = constrain(webServer.arg("m").toInt(), 0, 59);
        wledClockAnchorMs = millis();
        wledClockReq = true;
    }
    if (webServer.hasArg("on")) {
        wledClockOn = webServer.arg("on").toInt() != 0;
        wledClockReq = true;   // push immediately when toggled on
    }
    webServer.send(200, "text/plain", "ok");
}

// Home WiFi + timezone for NTP. args: ssid, pass, tz (minutes from UTC).
// Saved to NVS; the net task re-syncs on its next cycle. A reboot applies the
// new network cleanly (the STA radio is busy with WLED otherwise).
void handleWifi() {
    if (webServer.hasArg("ssid")) strlcpy(homeSsid, webServer.arg("ssid").c_str(), sizeof(homeSsid));
    if (webServer.hasArg("pass")) strlcpy(homePass, webServer.arg("pass").c_str(), sizeof(homePass));
    if (webServer.hasArg("tz"))   tzOffsetMin = webServer.arg("tz").toInt();
    saveWifiPrefs();
    webServer.send(200, "text/plain", "Saved - reboot to apply");
}

void handleSave() {
    // Button map: m<i> = combined menu value. "a<code>" = core action,
    // "t<packed>" = feature/WLED target. GPIO9 (lock/deep-sleep) untouched.
    for (int i = 0; i < 9; i++) {
        if (uiPins[i] == 9) continue;                 // never remap the deep-sleep button
        String mk = "m" + String(i);
        if (!webServer.hasArg(mk)) continue;
        String v = webServer.arg(mk);
        if (v.startsWith("t")) {                      // feature/WLED target
            int packed = v.substring(1).toInt();
            uiActions[i].action = ACT_FEATURE;
            uiActions[i].device = packed / 16;
            uiActions[i].param  = packed % 16;
        } else {                                      // core action ("a<code>")
            uiActions[i].action = (uint8_t) v.substring(1).toInt();
            uiActions[i].device = 0;
            uiActions[i].param  = 0;
        }
    }

    // Control->feature map: c<i> packed as device*16+param.
    for (int i = 0; i < SRC_COUNT; i++) {
        String ck = "c" + String(i);
        if (webServer.hasArg(ck)) {
            int packed = webServer.arg(ck).toInt();
            ctrlMap[i].device = packed / 16;
            ctrlMap[i].param  = packed % 16;
        }
    }

    savePrefs();
    webServer.send(200, "text/plain", "Saved");
}

void webTask(void*) {
    webServer.on("/", handleRoot);
    webServer.on("/api/status", handleStatus);
    webServer.on("/api/save", HTTP_POST, handleSave);
    webServer.on("/api/poll", handlePoll);                 // feature drains commands
    webServer.on("/api/feature", HTTP_POST, handleFeature);// web direct control
    webServer.on("/api/fstatus", HTTP_POST, handleFStatus);// feature reports state
    webServer.on("/api/wled", HTTP_POST, handleWled);      // WLED brightness/presets
    webServer.on("/api/time", HTTP_POST, handleTime);      // set clock / toggle matrix clock
    webServer.on("/api/wifi", HTTP_POST, handleWifi);      // home WiFi + timezone for NTP
    webServer.begin();
    Serial.println("[web] config server on http://192.168.4.1");
    while (1) {
        webServer.handleClient();
        TASK_DELAY(5);
    }
}

void oledTask(void *pv) {
    (void)pv;

    while (1) {
        u8g2.clearDisplay();

        if (feat_alarm && featureLinked()) {
            u8g2.setTextSize(2);
            u8g2.setCursor(0, 0);
            u8g2.print("INTRUDER");
            u8g2.setTextSize(1);
            u8g2.setCursor(0, 20);
            u8g2.print("ALERT - LOCKED");
        } else if (isLocked) {
            u8g2.setTextSize(1);
            u8g2.setCursor(0, 0);
            u8g2.print("SYSTEM LOCKED");
            u8g2.setCursor(0, 16);
            u8g2.print("Scan finger...");
        } else if (oledMode == OLED_THERMO) {
            bool ok = featureLinked();
            u8g2.setTextSize(1);
            u8g2.setCursor(0, 0);  u8g2.print("THERMOSTAT");
            u8g2.setCursor(92, 0); u8g2.print(feat_auto ? "AUTO" : "MAN");
            u8g2.setCursor(0, 12);
            if (!ok)                       u8g2.print("Feature offline");
            else if (feat_tempF <= -1000)  u8g2.print("T:--  Set:--");
            else {
                u8g2.print("T:"); u8g2.print(feat_tempF); u8g2.print("F  Set:");
                if (feat_setpoint <= -1000) u8g2.print("--"); else { u8g2.print(feat_setpoint); u8g2.print("F"); }
            }
            u8g2.setCursor(0, 24); u8g2.print("Fan:"); u8g2.print(feat_fan); u8g2.print("%");
        } else if (oledMode == OLED_SECURITY) {
            bool ok = featureLinked();
            u8g2.setTextSize(1);
            u8g2.setCursor(0, 0);  u8g2.print("SECURITY");
            u8g2.setCursor(86, 0); u8g2.print(isLocked ? "FP REQ" : "FP OK");
            u8g2.setCursor(0, 12); u8g2.print("Door: ");
            u8g2.print(!ok ? "?" : (feat_lock ? "LOCKED" : "OPEN"));
            u8g2.setCursor(0, 24); u8g2.print("Alarm: ");
            u8g2.print(!ok ? "?" : (feat_alarm ? "ALERT" : "CLEAR"));
        } else {  // OLED_TIME (default)
            int h, m; wledCurrentTime(h, m);
            char buf[6]; snprintf(buf, sizeof(buf), "%02d:%02d", h, m);
            u8g2.setTextSize(3);
            u8g2.setCursor(16, 5);
            u8g2.print(buf);
            if (!timeSynced) { u8g2.setTextSize(1); u8g2.setCursor(104, 0); u8g2.print("~"); }
        }

        // OLED shares the I2C bus with the seesaw encoder/slider. Only the
        // flush touches the wire (clearDisplay/print fill a RAM buffer), so
        // hold i2cMutex just around display() to serialize with the other
        // I2C tasks and avoid bus contention.
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY)) {
            // A hotswap can corrupt the SSD1306 command/addressing state, leaving
            // garbage that a normal buffer flush won't fix. Re-run init to resync.
            if (oledNeedsReinit) {
                oledNeedsReinit = false;
                u8g2.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false);
                u8g2.setTextSize(1);
                u8g2.setTextColor(SSD1306_WHITE);
            }
            u8g2.display();
            xSemaphoreGive(i2cMutex);
        }
        TASK_DELAY(50);
    }
}

void scanI2C() {

    Serial.println("Scanning I2C...");

    for (uint8_t addr = 1; addr < 127; addr++) {

        Wire.beginTransmission(addr);
        uint8_t error = Wire.endTransmission();

        if (error == 0) {
            Serial.print("FOUND DEVICE AT: 0x");
            Serial.println(addr, HEX);
        }
    }

    Serial.println("Scan done");
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    checkWakeupReason();

    loadPrefs();

    pinMode(LOCK_PIN, INPUT_PULLUP);

    // OLED init moved below, after Wire.begin() sets the custom I2C pins.

    fpSerial.begin(57600, SERIAL_8N1, 39, 38);

    finger.getTemplateCount();
    Serial.printf("Sensor contains %d templates.\n", finger.templateCount);

    if (finger.verifyPassword()) {
        finger.getParameters(); // Get current settings
        // Set Security Level to 3 (Standard) or 2 (More relaxed)
        // 1 is most relaxed, 5 is most strict
        finger.setSecurityLevel(3); 
        Serial.println("Security level set to 3");
    }

    pinMode(I2C_SCL, OUTPUT);
    pinMode(I2C_SDA, INPUT_PULLUP);
    for (int i = 0; i < 10; i++) {
        digitalWrite(I2C_SCL, LOW); delayMicroseconds(10);
        digitalWrite(I2C_SCL, HIGH); delayMicroseconds(10);
    }

    Wire.begin(I2C_SDA, I2C_SCL, 100000);
    Wire.setTimeOut(5);

    // periphBegin=false: Wire already started above with the custom SDA/SCL pins.
    if (!u8g2.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false)) {
        Serial.println("[OLED] SSD1306 init failed");
    }
    u8g2.setTextSize(1);
    u8g2.setTextColor(SSD1306_WHITE);
    i2cMutex = xSemaphoreCreateMutex();
    cmdMutex = xSemaphoreCreateMutex();

    scanI2C();

    // Config access point + web UI. AP_STA so WLED STA link still works.
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("[web] AP '%s' up, IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

    xTaskCreate(statusLedTask, "STATUS", 2048, NULL, 1, NULL);
    xTaskCreate(fingerprintTask, "security", 4096, NULL, 5, NULL);
    xTaskCreate(i2cScannerTask, "SCAN", 4096, NULL, 3, NULL);
    xTaskCreate(multiControlTask, "CTRL", 4096, NULL, 2, NULL);
    xTaskCreate(sliderTask, "SLIDER", 4096, NULL, 2, NULL);
    xTaskCreate(uiTask, "UI", 4096, NULL, 4, NULL);
    xTaskCreate(netTask, "NET", 6144, NULL, 1, NULL);
    xTaskCreate(webTask, "WEB", 8192, NULL, 1, NULL);
    xTaskCreate(oledTask, "oled", 4096, NULL, 1, NULL);
}

void loop() { vTaskDelete(NULL); }