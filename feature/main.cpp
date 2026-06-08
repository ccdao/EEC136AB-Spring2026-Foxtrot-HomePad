/* FEATURE ESP32 - Hue lights + servo lock + PWM fan + DHT11/OLED thermostat
 *                 + LIS3DH tamper/intruder detection
 * Libraries (Library Manager):
 *   NimBLE-Arduino (h2zero), ESP32Servo, Adafruit SH110X + GFX,
 *   DHT sensor library + Adafruit Unified Sensor,
 *   Adafruit LIS3DH (+ Adafruit BusIO)
 * ESP32 Arduino core 3.x (ledcAttach API).
 *
 * GPIO ASSIGNMENTS:
 *   Servo signal (white) -> GPIO 23
 *   Fan PWM (blue)       -> GPIO 18
 *   DHT11 data           -> GPIO 4
 *   I2C SDA (OLED+LIS3DH)-> GPIO 21
 *   I2C SCL (OLED+LIS3DH)-> GPIO 22
 *   RGB LED Red          -> GPIO 25  (220 ohm, common cathode to GND)
 *   RGB LED Green        -> GPIO 26  (220 ohm)
 *   RGB LED Blue         -> GPIO 27  (220 ohm)
 *
 * Serial (115200, Newline):
 *   b <0-100> | toggle | random | on | off    (lights)
 *   lock | unlock                              (servo; unlock also clears alarm)
 *   fan <0-100>                                (manual fan)
 *   set <temp F>                               (setpoint)
 *   auto on | auto off                         (fan auto-react)
 *   clear                                      (dismiss intruder alert early)
 *   alarm                                      (TEST: trigger intruder alert)
 *   colortest                                  (cycle random colors, prints xy)
 *   colortest off                              (exit color test mode)
 *   code <device> <param> <value>             (raw)
 *     device 1=lights 2=lock 3=fan 4=thermostat 5=security
 */

#include <NimBLEDevice.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <DHT.h>
#include <Adafruit_LIS3DH.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <WiFi.h>
#include <HTTPClient.h>

/* ---- Core link (WiFi) ----
 * Feature joins the core's AP and polls it for queued commands, then reports
 * its sensor state back. All non-blocking: short HTTP timeouts, interval-gated,
 * skipped entirely when WiFi is down so the rest of the loop keeps running. */
#define CORE_SSID   "MIDI-Core-Setup"
#define CORE_PASS   "configure"
#define CORE_URL    "http://192.168.4.1"
#define POLL_MS     100
#define REPORT_MS   1500
#define HTTP_TIMEOUT 350
bool wifiOnline = false;

/* ---- Hue UUIDs ---- */
#define HUE_SERVICE_UUID  "932c32bd-0000-47a2-835a-a8d455b859dd"
#define POWER_UUID        "932c32bd-0002-47a2-835a-a8d455b859dd"
#define BRIGHTNESS_UUID   "932c32bd-0003-47a2-835a-a8d455b859dd"
#define XY_COLOR_UUID     "932c32bd-0005-47a2-835a-a8d455b859dd"

/* ---- Command codes ---- */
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

/* ---- Servo ---- */
#define SERVO_PIN          23
#define LOCK_ANGLE         0
#define UNLOCK_ANGLE       38
Servo lockServo;
bool isLocked = false;

/* ---- Fan ---- */
#define FAN_PIN            18
#define FAN_PWM_FREQ       25000
#define FAN_PWM_RES        8
int  fanSpeed = 0;
bool fanAutoMode = true;

/* ---- DHT11 ---- */
#define DHT_PIN            4
#define DHT_TYPE           DHT11
DHT dht(DHT_PIN, DHT_TYPE);
float currentTempF = NAN;
unsigned long lastDhtRead = 0;
#define DHT_INTERVAL_MS    2000

/* ---- Thermostat ---- */
int   setpointF   = 72;
#define DEADBAND_F  1.0f
#define AUTO_FAN_SPEED 100

/* ---- OLED (1.3" SH1106 128x64) ---- */
#define SCREEN_W  128
#define SCREEN_H  64
#define OLED_ADDR 0x3C
Adafruit_SH1106G display(SCREEN_W, SCREEN_H, &Wire, -1);

/* ---- LIS3DH (SparkFun, addr 0x19) ---- */
#define LIS3DH_ADDR 0x19
Adafruit_LIS3DH lis = Adafruit_LIS3DH();
bool lisOK = false;
bool intruderAlert = false;
/* Vibration threshold: total acceleration deviation from gravity (m/s^2)
   that counts as a "hit". Tune this - print values to serial to dial in.
   ~2-4 = sensitive (light tap), ~8-12 = needs a real jolt. */
#define VIBRATION_THRESHOLD 3.5f

/* ---- RGB LED ---- */
#define LED_R_PIN 25
#define LED_G_PIN 26
#define LED_B_PIN 27

/* ---- Alarm state machine ---- */
#define ALARM_DURATION_MS 10000
#define ALARM_FLICKER_MS  500
static bool     alarmLedOn     = false;
static uint32_t alarmStartMs   = 0;
static uint32_t alarmLastFlick = 0;
static bool     alarmRunning   = false;
static bool     hueLightWasOn  = false;
static bool     hueFlashOn     = false;

/* ---- Color test mode ---- */
static bool colorTestMode = false;

/* ---- Idle RGB cycle ---- */
#define IDLE_CYCLE_MS 3000
static uint32_t idleLastCycle = 0;
static uint8_t  idleColorIdx  = 0;

void rgbSet(bool r, bool g, bool b) {
    digitalWrite(LED_R_PIN, r ? HIGH : LOW);
    digitalWrite(LED_G_PIN, g ? HIGH : LOW);
    digitalWrite(LED_B_PIN, b ? HIGH : LOW);
}
void rgbOff() { rgbSet(false, false, false); }

/* Cycle the RGB LED through colors when idle (no alarm active). */
void idleRgbTick()
{
    // Don't interfere while an alarm is flashing or holding red.
    if (intruderAlert || alarmRunning || alarmLedOn) return;

    uint32_t now = millis();
    if (now - idleLastCycle < IDLE_CYCLE_MS) return;
    idleLastCycle = now;

    // 7 states: R, G, B, RG(yellow), GB(cyan), RB(magenta), RGB(white)
    static const bool table[7][3] = {
        {true,false,false}, {false,true,false}, {false,false,true},
        {true,true,false},  {false,true,true},  {true,false,true},
        {true,true,true}
    };
    rgbSet(table[idleColorIdx][0], table[idleColorIdx][1], table[idleColorIdx][2]);
    idleColorIdx = (idleColorIdx + 1) % 7;
}

/* ---- Hue client state ---- */
static NimBLEAdvertisedDevice *advDevice = nullptr;
static NimBLEClient *pClient = nullptr;
static bool doConnect = false;
static bool isReady   = false;
static bool lightIsOn = false;

NimBLERemoteCharacteristic *pPower = nullptr;
NimBLERemoteCharacteristic *pBrightness = nullptr;
NimBLERemoteCharacteristic *pColor = nullptr;

/* =============== Fan =============== */
void fanSetRaw(int percent)
{
    if (percent < 0) percent = 0; if (percent > 100) percent = 100;
    fanSpeed = percent;
    uint32_t duty = (uint32_t)roundf((percent / 100.0f) * 255.0f);
    ledcWrite(FAN_PIN, duty);
    Serial.printf("[fan] Speed %d%% (duty %u)\n", percent, duty);
}

/* =============== Servo =============== */
void lockSet(bool locked)
{
    lockServo.write(locked ? LOCK_ANGLE : UNLOCK_ANGLE);
    isLocked = locked;
    Serial.printf("[lock] %s\n", locked ? "LOCKED" : "UNLOCKED");
}

/* =============== Hue writes =============== */
void hueSetPower(bool on)
{
    if (!pPower) return;
    uint8_t v = on ? 0x01 : 0x00;
    pPower->writeValue(&v, 1, true);
    lightIsOn = on;
    Serial.printf("[hue] Power %s\n", on ? "ON" : "OFF");
}

void hueSetBrightness(int percent)
{
    if (!pBrightness) return;
    if (percent < 0) percent = 0; if (percent > 100) percent = 100;
    uint8_t b = (uint8_t)roundf((percent / 100.0f) * 254.0f);
    if (b < 1) b = 1;
    pBrightness->writeValue(&b, 1, true);
    Serial.printf("[hue] Brightness %d%%\n", percent);
}

void hueSetRGB(int R, int G, int B)
{
    if (!pColor) { Serial.println("[hue] No color char"); return; }
    float r=R/255.0f, g=G/255.0f, b=B/255.0f;
    r=(r>0.04045f)?powf((r+0.055f)/1.055f,2.4f):(r/12.92f);
    g=(g>0.04045f)?powf((g+0.055f)/1.055f,2.4f):(g/12.92f);
    b=(b>0.04045f)?powf((b+0.055f)/1.055f,2.4f):(b/12.92f);
    float X=r*0.649926f+g*0.103455f+b*0.197109f;
    float Y=r*0.234327f+g*0.743075f+b*0.022598f;
    float Z=r*0.000000f+g*0.053077f+b*1.035763f;
    float sum=X+Y+Z; float cx=(sum>0)?X/sum:0, cy=(sum>0)?Y/sum:0;
    uint16_t xi=(uint16_t)roundf(cx*65535.0f), yi=(uint16_t)roundf(cy*65535.0f);
    uint8_t d[4]={(uint8_t)(xi&0xFF),(uint8_t)(xi>>8),(uint8_t)(yi&0xFF),(uint8_t)(yi>>8)};
    pColor->writeValue(d, 4, true);
    Serial.printf("[hue] RGB(%d,%d,%d)->xy(%.3f,%.3f)\n", R,G,B,cx,cy);
}

void hueSetXY(float cx, float cy)
{
    if (!pColor) { Serial.println("[hue] No color char"); return; }
    uint16_t xi = (uint16_t)roundf(cx * 65535.0f);
    uint16_t yi = (uint16_t)roundf(cy * 65535.0f);
    uint8_t d[4] = {(uint8_t)(xi&0xFF),(uint8_t)(xi>>8),(uint8_t)(yi&0xFF),(uint8_t)(yi>>8)};
    pColor->writeValue(d, 4, true);
    Serial.printf("[hue] xy(%.4f, %.4f)\n", cx, cy);
}

void hueRandomColor()
{
    float h=random(0,360)/60.0f; int i=(int)h; float f=h-i,q=1.0f-f,r,g,b;
    switch(i%6){case 0:r=1;g=f;b=0;break;case 1:r=q;g=1;b=0;break;case 2:r=0;g=1;b=f;break;
                case 3:r=0;g=q;b=1;break;case 4:r=f;g=0;b=1;break;default:r=1;g=0;b=q;break;}
    hueSetRGB((int)(r*255),(int)(g*255),(int)(b*255));
}

/* =============== OLED =============== */
void drawThermostat()
{
    display.clearDisplay();
    display.setTextColor(SH110X_WHITE);

    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("THERMOSTAT");
    display.setCursor(96, 0);
    display.print(fanAutoMode ? "AUTO" : "MAN");

    display.setTextSize(2);
    display.setCursor(0, 18);
    if (isnan(currentTempF)) display.print("--");
    else                     display.print(currentTempF, 0);
    display.setTextSize(1);
    display.print(" F");

    display.setTextSize(1);
    display.setCursor(0, 44);
    display.print("Set: ");
    display.print(setpointF);
    display.print("F");

    display.setCursor(0, 54);
    display.print("Fan: ");
    display.print(fanSpeed);
    display.print("%");

    display.display();
}

void drawIntruder()
{
    display.clearDisplay();
    display.setTextColor(SH110X_WHITE);
    display.setTextSize(2);
    display.setCursor(4, 8);
    display.print("INTRUDER");
    display.setCursor(28, 30);
    display.print("ALERT");
    display.setTextSize(1);
    display.setCursor(10, 54);
    display.print("Lock engaged");
    display.display();
}

void updateDisplay()
{
    if (intruderAlert) drawIntruder();
    else               drawThermostat();
}

/* =============== Security / tamper =============== */
void triggerIntruder()
{
    if (intruderAlert) return;
    intruderAlert = true;
    Serial.println("[security] INTRUDER DETECTED - locking");
    lockSet(true);
    drawIntruder();

    alarmRunning   = true;
    alarmStartMs   = millis();
    alarmLastFlick = millis();
    alarmLedOn     = true;
    hueFlashOn     = true;
    rgbSet(true, false, false);

    if (isReady) {
        hueLightWasOn = lightIsOn;
        hueSetPower(true);
        hueSetBrightness(100);
        hueSetXY(0.7170f, 0.2570f);   // RGB(255,0,42) - confirmed red
        Serial.println("[security] Hue set to red (xy)");
    }

    reportStatus();   // push alarm to core immediately (don't wait for interval)
}

void clearAlarm()
{
    if (!intruderAlert) return;
    intruderAlert = false;
    alarmRunning  = false;
    alarmLedOn    = false;
    hueFlashOn    = false;
    rgbOff();
    if (isReady) {
        hueSetPower(hueLightWasOn);
        Serial.printf("[security] Hue restored to %s\n", hueLightWasOn ? "ON" : "OFF");
    }
    Serial.println("[security] Alarm cleared");
    updateDisplay();
    reportStatus();   // push cleared state to core immediately
}

/* Non-blocking alarm LED + Hue flash tick */
void alarmLedTick()
{
    if (!alarmRunning) return;
    uint32_t now = millis();

    if (now - alarmStartMs >= ALARM_DURATION_MS) {
        // Flash window over, but DO NOT auto-clear: the alarm now requires a
        // valid fingerprint (core sends CLEAR_ALARM) to dismiss. Stop the loud
        // flashing and hold a steady red indicator; keep intruderAlert set.
        alarmRunning = false;
        alarmLedOn   = true;
        hueFlashOn   = false;
        rgbSet(true, false, false);
        if (isReady) { hueSetBrightness(100); hueSetXY(0.7170f, 0.2570f); }
        Serial.println("[security] Flash ended - holding alarm until fingerprint clear");
        updateDisplay();
        reportStatus();   // keep core's alarm state in sync
        return;
    }

    if (now - alarmLastFlick >= ALARM_FLICKER_MS) {
        alarmLastFlick = now;
        alarmLedOn = !alarmLedOn;
        hueFlashOn = alarmLedOn;
        rgbSet(alarmLedOn, false, false);
        if (isReady) {
            if (hueFlashOn) { hueSetBrightness(100); hueSetXY(0.7170f, 0.2570f); }   // RGB(255,0,42)
            else            { hueSetBrightness(1); }
        }
    }
}

void securityTick()
{
    if (!lisOK || intruderAlert) return;   // skip if no sensor or already alerted

    sensors_event_t event;
    lis.getEvent(&event);
    // Magnitude of acceleration vector
    float mag = sqrtf(event.acceleration.x * event.acceleration.x +
                      event.acceleration.y * event.acceleration.y +
                      event.acceleration.z * event.acceleration.z);
    // Deviation from gravity (~9.8). A jolt spikes this.
    float dev = fabsf(mag - 9.8f);

    if (dev > VIBRATION_THRESHOLD)
        triggerIntruder();
}

/* =============== Thermostat logic =============== */
void thermostatTick()
{
    unsigned long now = millis();
    if (now - lastDhtRead >= DHT_INTERVAL_MS)
    {
        lastDhtRead = now;
        float c = dht.readTemperature();
        if (!isnan(c)) currentTempF = c * 9.0f / 5.0f + 32.0f;
        else Serial.println("[dht] read failed");

        if (fanAutoMode && !isnan(currentTempF))
        {
            if (currentTempF > setpointF + DEADBAND_F && fanSpeed == 0)
                fanSetRaw(AUTO_FAN_SPEED);
            else if (currentTempF < setpointF - DEADBAND_F && fanSpeed > 0)
                fanSetRaw(0);
        }

        // Only repaint thermostat if no alert is showing
        if (!intruderAlert) drawThermostat();
    }
}

/* =============== Decode/dispatch =============== */
void handleCode(uint8_t device, uint8_t param, uint8_t value)
{
    Serial.printf("[code] dev=0x%02X param=0x%02X val=%u\n", device, param, value);

    if (device == DEVICE_LIGHTS)
    {
        if (!isReady) { Serial.println("[code] Hue not ready yet"); return; }
        switch (param)
        {
            case PARAM_TOGGLE:     hueSetPower(!lightIsOn);  break;
            case PARAM_BRIGHTNESS: hueSetBrightness(value);  break;
            case PARAM_RANDOM_RGB: hueRandomColor();         break;
            case PARAM_POWER_SET:  hueSetPower(value != 0);  break;
            default: Serial.println("[code] Unknown light param"); break;
        }
    }
    else if (device == DEVICE_LOCK)
    {
        switch (param)
        {
            case PARAM_LOCK:   lockSet(true);   break;
            case PARAM_UNLOCK: lockSet(false); clearAlarm(); break;  // unlock clears alarm too
            default: Serial.println("[code] Unknown lock param"); break;
        }
    }
    else if (device == DEVICE_FAN)
    {
        switch (param)
        {
            case PARAM_FAN_SPEED: fanAutoMode = false; fanSetRaw(value); break;
            default: Serial.println("[code] Unknown fan param"); break;
        }
    }
    else if (device == DEVICE_THERMOSTAT)
    {
        switch (param)
        {
            case PARAM_SETPOINT:  setpointF = value; Serial.printf("[thermo] Setpoint %dF\n", setpointF); updateDisplay(); break;
            case PARAM_AUTO_MODE: fanAutoMode = (value != 0); Serial.printf("[thermo] Auto %s\n", fanAutoMode?"ON":"OFF"); updateDisplay(); break;
            default: Serial.println("[code] Unknown thermo param"); break;
        }
    }
    else if (device == DEVICE_SECURITY)
    {
        switch (param)
        {
            case PARAM_CLEAR_ALARM: clearAlarm(); break;
            default: Serial.println("[code] Unknown security param"); break;
        }
    }
    else
        Serial.println("[code] Unknown device");
}

/* =============== Hue client callbacks =============== */
class ScanCallbacks : public NimBLEScanCallbacks
{
    void onResult(const NimBLEAdvertisedDevice *ad) override
    {
        if (ad->getName() == "Hue color lamp")
        {
            Serial.println("[scan] Found Hue");
            NimBLEDevice::getScan()->stop();
            advDevice = (NimBLEAdvertisedDevice *)ad;
            doConnect = true;
        }
    }
    void onScanEnd(const NimBLEScanResults &r, int reason) override
    { if (!doConnect && !isReady) NimBLEDevice::getScan()->start(0,false,true); }
};

class ClientCallbacks : public NimBLEClientCallbacks
{
    void onConnect(NimBLEClient *c) override { Serial.println("[hue] Connected"); }
    void onDisconnect(NimBLEClient *c, int reason) override
    {
        Serial.printf("[hue] Disconnected (%d)\n", reason);
        isReady=false; pPower=pBrightness=pColor=nullptr;
        NimBLEDevice::getScan()->start(0,false,true);
    }
    void onPassKeyEntry(NimBLEConnInfo &ci) override { NimBLEDevice::injectPassKey(ci,0); }
    void onConfirmPasskey(NimBLEConnInfo &ci, uint32_t pk) override { NimBLEDevice::injectConfirmPasskey(ci,true); }
    void onAuthenticationComplete(NimBLEConnInfo &ci) override
    { Serial.printf("[hue] Auth encrypted=%s\n", ci.isEncrypted()?"yes":"no"); }
};

static ScanCallbacks scanCallbacks;
static ClientCallbacks clientCallbacks;

bool resolveChars(NimBLEClient *c)
{
    NimBLERemoteService *svc = c->getService(HUE_SERVICE_UUID);
    if (!svc) { Serial.println("[hue] Service missing"); return false; }
    pPower = svc->getCharacteristic(POWER_UUID);
    pBrightness = svc->getCharacteristic(BRIGHTNESS_UUID);
    pColor = svc->getCharacteristic(XY_COLOR_UUID);
    if (!pPower || !pBrightness) { Serial.println("[hue] Required chars missing"); return false; }
    if (!pColor) Serial.println("[hue] Note: no color char");
    Serial.println("[hue] Characteristics resolved");
    return true;
}

bool connectToHue()
{
    if (!pClient)
    {
        pClient = NimBLEDevice::createClient();
        pClient->setClientCallbacks(&clientCallbacks, false);
        pClient->setConnectTimeout(10*1000);
    }
    Serial.println("[hue] Connecting...");
    if (!pClient->connect(advDevice)) { Serial.println("[hue] connect failed"); return false; }
    if (!pClient->secureConnection()) { Serial.println("[hue] secure failed"); pClient->disconnect(); return false; }
    if (!resolveChars(pClient)) { pClient->disconnect(); return false; }
    isReady = true;
    Serial.println("[hue] READY");
    return true;
}

/* =============== Serial parser =============== */
void handleLine(String line)
{
    line.trim(); if (!line.length()) return;
    if (line.startsWith("b ")||line.startsWith("B ")) handleCode(DEVICE_LIGHTS,PARAM_BRIGHTNESS,(uint8_t)line.substring(2).toInt());
    else if (line.equalsIgnoreCase("toggle")) handleCode(DEVICE_LIGHTS,PARAM_TOGGLE,0);
    else if (line.equalsIgnoreCase("random")) handleCode(DEVICE_LIGHTS,PARAM_RANDOM_RGB,0);
    else if (line.equalsIgnoreCase("on"))  handleCode(DEVICE_LIGHTS,PARAM_POWER_SET,1);
    else if (line.equalsIgnoreCase("off")) handleCode(DEVICE_LIGHTS,PARAM_POWER_SET,0);
    else if (line.equalsIgnoreCase("lock"))   handleCode(DEVICE_LOCK,PARAM_LOCK,0);
    else if (line.equalsIgnoreCase("unlock")) handleCode(DEVICE_LOCK,PARAM_UNLOCK,0);
    else if (line.startsWith("fan ")||line.startsWith("FAN ")) handleCode(DEVICE_FAN,PARAM_FAN_SPEED,(uint8_t)line.substring(4).toInt());
    else if (line.startsWith("set ")||line.startsWith("SET ")) handleCode(DEVICE_THERMOSTAT,PARAM_SETPOINT,(uint8_t)line.substring(4).toInt());
    else if (line.equalsIgnoreCase("auto on"))  handleCode(DEVICE_THERMOSTAT,PARAM_AUTO_MODE,1);
    else if (line.equalsIgnoreCase("auto off")) handleCode(DEVICE_THERMOSTAT,PARAM_AUTO_MODE,0);
    else if (line.equalsIgnoreCase("clear"))    handleCode(DEVICE_SECURITY,PARAM_CLEAR_ALARM,0);
    else if (line.equalsIgnoreCase("alarm"))    { Serial.println("[security] TEST: manual alarm trigger"); triggerIntruder(); }
    else if (line.equalsIgnoreCase("colortest")) {
        colorTestMode = true;
        Serial.println("[colortest] ON - type 'random' to cycle colors and see xy values");
        Serial.println("[colortest] Type 'colortest off' to exit");
    }
    else if (line.equalsIgnoreCase("colortest off")) {
        colorTestMode = false;
        Serial.println("[colortest] OFF");
    }
    else if (line.equalsIgnoreCase("random")) {
        if (colorTestMode) {
            if (!isReady) { Serial.println("[colortest] Hue not connected"); }
            else {
                int R = random(0, 256), G = random(0, 256), B = random(0, 256);
                float r=R/255.0f, g=G/255.0f, b=B/255.0f;
                r=(r>0.04045f)?powf((r+0.055f)/1.055f,2.4f):(r/12.92f);
                g=(g>0.04045f)?powf((g+0.055f)/1.055f,2.4f):(g/12.92f);
                b=(b>0.04045f)?powf((b+0.055f)/1.055f,2.4f):(b/12.92f);
                float X=r*0.649926f+g*0.103455f+b*0.197109f;
                float Y=r*0.234327f+g*0.743075f+b*0.022598f;
                float Z=r*0.000000f+g*0.053077f+b*1.035763f;
                float sum=X+Y+Z; float cx=(sum>0)?X/sum:0.0f, cy=(sum>0)?Y/sum:0.0f;
                hueSetBrightness(100);
                hueSetXY(cx, cy);
                Serial.printf("[colortest] RGB(%d,%d,%d) -> xy(%.4f, %.4f)\n", R, G, B, cx, cy);
                Serial.printf("[colortest] Hardcode: hueSetXY(%.4ff, %.4ff);\n", cx, cy);
            }
        } else {
            handleCode(DEVICE_LIGHTS, PARAM_RANDOM_RGB, 0);
        }
    }
    else if (line.startsWith("code ")) {
        String r=line.substring(5); r.trim();
        int s1=r.indexOf(' '), s2=r.indexOf(' ',s1+1);
        if (s1<0||s2<0){Serial.println("Usage: code <d> <p> <v>");return;}
        handleCode((uint8_t)r.substring(0,s1).toInt(),(uint8_t)r.substring(s1+1,s2).toInt(),(uint8_t)r.substring(s2+1).toInt());
    }
    else Serial.println("Unknown command");
}

String serialBuffer="";
void pollSerial(){ while(Serial.available()){char c=Serial.read(); if(c=='\n'||c=='\r'){if(serialBuffer.length()){handleLine(serialBuffer);serialBuffer="";}} else serialBuffer+=c;} }

/* =============== Core WiFi link =============== */
// Non-blocking connection manager. WiFi.begin() is async; we just watch status.
void wifiTick()
{
    static uint32_t lastTry = 0;
    bool up = (WiFi.status() == WL_CONNECTED);
    if (up != wifiOnline) {
        wifiOnline = up;
        if (up) Serial.printf("[wifi] core joined, IP %s\n", WiFi.localIP().toString().c_str());
        else    Serial.println("[wifi] core link lost");
    }
    if (!up && millis() - lastTry >= 3000) {   // retry every 3s, never blocks
        lastTry = millis();
        Serial.printf("[wifi] connecting to %s ...\n", CORE_SSID);
        WiFi.begin(CORE_SSID, CORE_PASS);
    }
}

// Drain queued commands from the core. Response: "d,p,v;d,p,v;".
void pollCore()
{
    if (!wifiOnline) return;
    HTTPClient http;
    http.setConnectTimeout(HTTP_TIMEOUT);
    http.setTimeout(HTTP_TIMEOUT);
    if (!http.begin(String(CORE_URL) + "/api/poll")) return;
    int code = http.GET();
    if (code == 200) {
        String body = http.getString();
        int i = 0, n = body.length();
        while (i < n) {
            int semi = body.indexOf(';', i);
            if (semi < 0) break;
            String trip = body.substring(i, semi);   // "d,p,v"
            i = semi + 1;
            int c1 = trip.indexOf(','), c2 = trip.indexOf(',', c1 + 1);
            if (c1 < 0 || c2 < 0) continue;
            uint8_t d = (uint8_t) trip.substring(0, c1).toInt();
            uint8_t p = (uint8_t) trip.substring(c1 + 1, c2).toInt();
            uint8_t v = (uint8_t) trip.substring(c2 + 1).toInt();
            handleCode(d, p, v);
        }
    }
    http.end();
}

// Report sensor/actuator state to the core for the web dashboard.
void reportStatus()
{
    if (!wifiOnline) return;
    int tF = isnan(currentTempF) ? -1000 : (int)roundf(currentTempF);
    String q = String(CORE_URL) + "/api/fstatus";
    String body = "temp=" + String(tF) + "&set=" + String(setpointF) + "&fan=" + String(fanSpeed) +
                  "&lock=" + String(isLocked ? 1 : 0) + "&light=" + String(lightIsOn ? 1 : 0) +
                  "&auto=" + String(fanAutoMode ? 1 : 0) + "&alarm=" + String(intruderAlert ? 1 : 0);
    HTTPClient http;
    http.setConnectTimeout(HTTP_TIMEOUT);
    http.setTimeout(HTTP_TIMEOUT);
    if (!http.begin(q)) return;
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    http.POST(body);
    http.end();
}

/* =============== Setup / Loop =============== */
void setup()
{
    Serial.begin(115200); delay(200);
    Serial.println("\n[boot] Feature ESP32 - full system");
    randomSeed(esp_random());

    lockServo.setPeriodHertz(50);
    lockServo.attach(SERVO_PIN, 500, 2400);
    lockSet(true);

    ledcAttach(FAN_PIN, FAN_PWM_FREQ, FAN_PWM_RES);
    fanSetRaw(0);

    dht.begin();

    pinMode(LED_R_PIN, OUTPUT);
    pinMode(LED_G_PIN, OUTPUT);
    pinMode(LED_B_PIN, OUTPUT);
    rgbOff();

    Wire.begin(21, 22);

    if (!display.begin(OLED_ADDR, true))
        Serial.println("[oled] init failed - check wiring/address");
    else { display.clearDisplay(); display.display(); }

    // LIS3DH (SparkFun default 0x19)
    if (lis.begin(LIS3DH_ADDR)) { lisOK = true; lis.setRange(LIS3DH_RANGE_4_G); Serial.println("[lis] ready"); }
    else Serial.println("[lis] init failed - check addr (try 0x18) / wiring");

    updateDisplay();

    NimBLEDevice::init("");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    NimBLEDevice::setSecurityAuth(true,false,true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

    NimBLEScan *s = NimBLEDevice::getScan();
    s->setScanCallbacks(&scanCallbacks,false);
    s->setActiveScan(true); s->setInterval(45); s->setWindow(15);
    s->start(0,false,true);

    // Join the core AP for commands (BLE+WiFi coexist). Async; never blocks boot.
    // Keep WiFi modem-sleep ON (default): the single radio is time-shared with
    // BLE, so starving it (setSleep(false)) would hurt the Hue link.
    WiFi.mode(WIFI_STA);
    WiFi.begin(CORE_SSID, CORE_PASS);
    Serial.println("[wifi] STA started");
}

void loop()
{
    static uint32_t lastPoll = 0, lastReport = 0;

    if (doConnect){ doConnect=false; if(!connectToHue()){delay(1000);NimBLEDevice::getScan()->start(0,false,true);} }
    pollSerial();
    alarmLedTick();
    securityTick();      // check for tamper first - highest priority
    thermostatTick();
    idleRgbTick();       // cycle RGB when nothing else owns the LED

    wifiTick();          // manage core link (non-blocking)
    if (millis() - lastPoll   >= POLL_MS)   { lastPoll   = millis(); pollCore(); }
    if (millis() - lastReport >= REPORT_MS) { lastReport = millis(); reportStatus(); }

    delay(10);
}
