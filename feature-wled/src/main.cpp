// main.cpp – Custom 16x16 matrix firmware: clock + Snake, controlled by the core.
//
// The core joins this AP and drives the matrix over plain HTTP GETs. No internet
// here, so the core pushes the time.
//
//   AP SSID : "WLED-AP"   (matches the core's WLED_SSID default)
//   Gateway : 4.3.2.1     (matches the core's WLED_HOST)
//
// HTTP API (all GET, all return "ok"):
//   /clock                 -> show clock
//   /time?h=H&m=M[&s=S]    -> set the clock (core pushes this; no NTP on an AP)
//   /snake                 -> start Snake
//   /snake/stop            -> stop Snake, back to clock
//   /snake/up|down|left|right -> steer  (map core buttons straight to these)
//   /bri?v=0..255          -> LED brightness
//   /power[?on=0|1]        -> screen off/on (no arg = toggle)
//   /state                 -> "snake" or "clock" (core polls to stay in sync)
#include <Arduino.h>
#include <FastLED.h>
#include <WiFi.h>
#include <WebServer.h>
#include <time.h>
#include <sys/time.h>
#include "clock.h"
#include "snake.h"

/* ---------- AP (matches the core's WLED defaults) ---------- */
#define AP_SSID "WLED-AP"
#define AP_PASS ""                       // open, like WLED's default AP

/* ---------- LED matrix ---------- */
#define NUM_LEDS    256                  // 16x16
#define DATA_PIN    33
#define BRIGHTNESS  32
CRGB leds[NUM_LEDS];

/* ---------- Globals shared with snake.cpp ---------- */
WebServer        server(80);
volatile uint8_t gDisplayMode = MODE_CLOCK;
bool             appRunning   = false;   // true while Snake is active
volatile bool    gPowerOn     = true;    // false = screen blanked

/* ---------- Time push (no NTP on an AP) ---------- */
// year 125 = 2025; any recent year so getLocalTime() accepts the clock as valid.
void setTime(int h, int m, int s){
  struct tm t = {};
  t.tm_year = 125; t.tm_mon = 0; t.tm_mday = 1;
  t.tm_hour = h; t.tm_min = m; t.tm_sec = s;
  time_t         tt = mktime(&t);
  struct timeval tv = { tt, 0 };
  settimeofday(&tv, nullptr);            // clock.h reads this via getLocalTime()
}

void handleTime(){
  if(server.hasArg("h") && server.hasArg("m"))
    setTime(server.arg("h").toInt(), server.arg("m").toInt(),
            server.hasArg("s") ? server.arg("s").toInt() : 0);
  server.send(200, "text/plain", "ok");
}

/* ---------- Setup / Loop ---------- */
void setup(){
  Serial.begin(115200);

  FastLED.addLeds<NEOPIXEL, DATA_PIN>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear(true);

  // AP with WLED's fixed gateway IP so the core reaches us unchanged. Channel 1
  // (the core's softAP default) + no modem-sleep keep the core's shared radio
  // from being disturbed by us, protecting the core <-> feature board link.
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(4,3,2,1), IPAddress(4,3,2,1), IPAddress(255,255,255,0));
  WiFi.softAP(AP_SSID, AP_PASS, 1);
  WiFi.setSleep(false);

  clockInit(leds);
  snakeInit(leds);
  setTime(12, 0, 0);                     // seed so the clock shows at boot (core overrides via /time)

  // Test harness: arrow keys -> snake endpoints (simulates the core's buttons).
  server.on("/", HTTP_GET, [](){
    server.send(200, "text/html",
      "<!DOCTYPE html><meta name=viewport content='width=device-width'>"
      "<body style='font-family:sans-serif;text-align:center'>"
      "<h3>Matrix test</h3>"
      "<p><button onclick=g('/snake')>Snake</button> "
      "<button onclick=g('/clock')>Clock</button> "
      "<button onclick=g('/power')>Power</button></p>"
      "<p><button onclick=g('/snake/up')>Up</button></p>"
      "<p><button onclick=g('/snake/left')>Left</button> "
      "<button onclick=g('/snake/down')>Down</button> "
      "<button onclick=g('/snake/right')>Right</button></p>"
      "<p>Arrow keys steer.</p>"
      "<script>"
      "function g(p){fetch(p)}"
      "onkeydown=e=>{var m={ArrowUp:'up',ArrowDown:'down',ArrowLeft:'left',ArrowRight:'right'}[e.key];"
      "if(m){g('/snake/'+m);e.preventDefault()}}"
      "</script></body>");
  });
  server.on("/time", HTTP_ANY, handleTime);
  server.on("/bri",  HTTP_ANY, [](){
    if(server.hasArg("v")) FastLED.setBrightness(constrain(server.arg("v").toInt(), 0, 255));
    server.send(200, "text/plain", "ok");
  });
  server.on("/power", HTTP_ANY, [](){
    gPowerOn = server.hasArg("on") ? (server.arg("on").toInt() != 0) : !gPowerOn;
    if(!gPowerOn) FastLED.clear(true);   // blank immediately
    server.send(200, "text/plain", "ok");
  });
  // Game state, so the core can sync (e.g. snake auto-ends on self-collision).
  server.on("/state", HTTP_ANY, [](){
    server.send(200, "text/plain", gDisplayMode == MODE_SNAKE ? "snake" : "clock");
  });
  snakeServe(server);                    // registers /clock, /snake, /snake/*
  server.begin();
}

void loop(){
  server.handleClient();
  if(!gPowerOn) return;                  // screen off: render nothing
  if(gDisplayMode == MODE_SNAKE) snakeLoop();
  else                          clockLoop();
}
