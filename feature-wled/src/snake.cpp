#include "snake.h"
#include "clock.h"        // for XY(x,y)
#include <Arduino.h>
#include <vector>

// Provided by main.cpp
extern bool        appRunning;
extern volatile uint8_t gDisplayMode;

// LED buffer
static CRGB *ledsPtr = nullptr;
static const uint16_t LED_COUNT = 16 * 16;

// Timing
static unsigned long lastMoveMs;
static const unsigned long moveInterval = 300;

// Direction
enum Dir { UP, DOWN, LEFT, RIGHT };
static Dir curDir;

// Food + Snake body
static struct { uint8_t x, y; } food;
static std::vector<std::pair<uint8_t,uint8_t>> snakeBody;

// Place food in an empty cell. Deterministic scan from a random start so it
// can never spin forever (a full board would hang a random-retry loop).
static void placeFood(){
  uint16_t start = random(LED_COUNT);
  for(uint16_t k=0; k<LED_COUNT; k++){
    uint16_t idx = (start + k) % LED_COUNT;
    uint8_t fx = idx % 16, fy = idx / 16;
    bool clash = false;
    for(auto &p: snakeBody){
      if(p.first==fx && p.second==fy){ clash=true; break; }
    }
    if(!clash){ food = {fx, fy}; return; }   // board full: leave food as-is
  }
}

void snakeInit(CRGB *leds){
  ledsPtr = leds;
  snakeBody.clear();
  snakeBody.push_back({7,8});
  snakeBody.push_back({8,8});
  snakeBody.push_back({9,8});
  curDir = RIGHT;
  placeFood();
  lastMoveMs = millis();
}

void snakeLoop(){
  if(gDisplayMode != MODE_SNAKE) return;
  unsigned long now = millis();
  if(now - lastMoveMs < moveInterval) return;
  lastMoveMs = now;

  // Move head
  auto head = snakeBody.back();
  switch(curDir){
    case UP:    head.second = (head.second+15)%16; break;
    case DOWN:  head.second = (head.second+1)%16;  break;
    case LEFT:  head.first  = (head.first+15)%16; break;
    case RIGHT: head.first  = (head.first+1)%16;  break;
  }

  // Self-collision → end game, back to clock
  for(auto &p: snakeBody){
    if(p.first==head.first && p.second==head.second){
      gDisplayMode = MODE_CLOCK;
      appRunning  = false;
      return;
    }
  }

  // Advance snake
  snakeBody.push_back(head);
  if(head.first==food.x && head.second==food.y){
    placeFood();  // grow
  } else {
    snakeBody.erase(snakeBody.begin());  // move
  }

  // Draw
  fill_solid(ledsPtr, LED_COUNT, CRGB::Black);
  for(auto &p: snakeBody){
    ledsPtr[ XY(p.first,p.second) ] = CRGB::Green;
  }
  ledsPtr[ XY(food.x,food.y) ] = CRGB::Red;
  FastLED.show();
}

// Set direction, ignoring a 180° reversal (would drive the head into the neck).
static void steer(Dir d){
  bool opposite = (d==UP&&curDir==DOWN)||(d==DOWN&&curDir==UP)||
                  (d==LEFT&&curDir==RIGHT)||(d==RIGHT&&curDir==LEFT);
  if(!opposite) curDir = d;
}

// All endpoints are plain GETs that reply "ok" so the core can fire them
// without parsing anything. They also work from a browser.
//
// Lambdas capture s (a pointer) BY VALUE — never the WebServer& parameter by
// reference, which dies when snakeServe() returns and would dangle on the next
// request (crash/reboot). s points at the long-lived global server.
void snakeServe(WebServer& server){
  WebServer* s = &server;

  // Start / restart Snake
  s->on("/snake", HTTP_ANY, [s](){
    snakeInit(ledsPtr);
    gDisplayMode = MODE_SNAKE;
    appRunning   = true;
    s->send(200,"text/plain","ok");
  });

  // Stop Snake -> clock
  s->on("/snake/stop", HTTP_ANY, [s](){
    gDisplayMode = MODE_CLOCK;
    appRunning   = false;
    s->send(200,"text/plain","ok");
  });

  // Back to clock (alias used by the core / web UI)
  s->on("/clock", HTTP_ANY, [s](){
    gDisplayMode = MODE_CLOCK;
    appRunning   = false;
    s->send(200,"text/plain","ok");
  });

  // Steering: map core button presses straight to these.
  s->on("/snake/up",    HTTP_ANY, [s](){ steer(UP);    s->send(200,"text/plain","ok"); });
  s->on("/snake/down",  HTTP_ANY, [s](){ steer(DOWN);  s->send(200,"text/plain","ok"); });
  s->on("/snake/left",  HTTP_ANY, [s](){ steer(LEFT);  s->send(200,"text/plain","ok"); });
  s->on("/snake/right", HTTP_ANY, [s](){ steer(RIGHT); s->send(200,"text/plain","ok"); });
}
