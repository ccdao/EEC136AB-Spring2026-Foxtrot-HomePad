#pragma once
#include <FastLED.h>
#include <WebServer.h>

// Display modes
#define MODE_CLOCK 0
#define MODE_SNAKE 3

// Initialize game state (call once in setup)
void snakeInit(CRGB *leds);

// Called repeatedly from loop() when MODE_SNAKE is active
void snakeLoop();

// Registers all HTTP endpoints (any method, reply "ok"):
//   /snake       → start
//   /snake/stop  → stop → clock
//   /clock       → clock
//   /snake/up | /down | /left | /right → steer
void snakeServe(WebServer& server);
