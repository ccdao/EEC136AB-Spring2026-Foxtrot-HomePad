#pragma once
/* clock.h – draws HH:MM (24 h) on a 16×16 serpentine matrix.
   call  clockInit(leds)  once in setup
   call  clockLoop()      every loop; updates once per second
*/

#include <Arduino.h>
#include <FastLED.h>
#include <time.h>

/* 5×7 font (digits 0-9 plus ':' in slot 10) – bits are left→right */
static const uint8_t FONT[11][7] = {
  {0b01110,0b10001,0b10011,0b10101,0b11001,0b10001,0b01110}, //0
  {0b00100,0b01100,0b00100,0b00100,0b00100,0b00100,0b01110}, //1
  {0b01110,0b10001,0b00001,0b00010,0b00100,0b01000,0b11111}, //2
  {0b11110,0b00001,0b00001,0b00110,0b00001,0b00001,0b11110}, //3
  {0b00010,0b00110,0b01010,0b10010,0b11111,0b00010,0b00010}, //4
  {0b11111,0b10000,0b11110,0b00001,0b00001,0b10001,0b01110}, //5
  {0b00110,0b01000,0b10000,0b11110,0b10001,0b10001,0b01110}, //6
  {0b11111,0b00001,0b00010,0b00100,0b01000,0b01000,0b01000}, //7
  {0b01110,0b10001,0b10001,0b01110,0b10001,0b10001,0b01110}, //8
  {0b01110,0b10001,0b10001,0b01111,0b00001,0b00010,0b01100}, //9
  {0b00000,0b00100,0b00100,0b00000,0b00100,0b00100,0b00000}  // ':'
};

/* ───── panel mapper ───────────────────────────────────────── */
/*  -------- serpentine mapper, rotated 90° clockwise ----------
   logical (x,y)         →  physical (xp,yp)

        y                      yp =  x
        |         ⇒           xp = 15-y     (x axis becomes columns,
        v                               and we mirror to keep 0 at the
   0,0 . . . . .                      left-hand side in code)
        .         . . .
        .                     even rows  (yp 0,2,4,…)  run  right→left
        .                     odd  rows  (yp 1,3,5,…)  run    left→right
------------------------------------------------------------------ */
static inline uint16_t XY(uint8_t x, uint8_t y)
{
  uint8_t yp =  x;          // rotate CW: new row  = old column
  uint8_t xp = 15 - y;      //           new col  = 15-old row (mirror)

  return (yp & 1)           // serpentine: odd rows normal, even rows reversed
           ? (yp * 16 + xp)               // odd  (L→R)
           : (yp * 16 + (15 - xp));       // even (R→L)
}


/* ───── API ────────────────────────────────────────────────── */
static CRGB *ledPtr = nullptr;
inline void  clockInit(CRGB *leds) { ledPtr = leds; }

/* draw a 5×7 glyph with its top-left corner at (x0,y0) */
static void drawGlyph(uint8_t g, uint8_t x0, uint8_t y0, CRGB col)
{
  for (uint8_t y = 0; y < 7; ++y) {
    uint8_t row = FONT[g][y];
    for (uint8_t x = 0; x < 5; ++x)
      if (row & (1 << (4 - x))) ledPtr[XY(x0 + x, y0 + y)] = col;
  }
}

inline void clockLoop()
{
  struct tm t;
  if (!getLocalTime(&t)) return;             // no valid time yet

  /* Only touch the LEDs when the displayed minute actually changes. WS2812
     writes briefly disable interrupts, which can glitch WiFi; refreshing once
     a minute (vs every second) keeps the AP/link stable. */
  static int lastShown = -1;
  int hm = t.tm_hour * 60 + t.tm_min;
  if (hm == lastShown) return;
  lastShown = hm;

  uint8_t hT = t.tm_hour / 10;
  uint8_t h1 = t.tm_hour % 10;
  uint8_t mT = t.tm_min  / 10;
  uint8_t m1 = t.tm_min  % 10;

  fill_solid(ledPtr, 256, CRGB::Black);

  /* Hours (blue) – top half (rows 0-6) */
  drawGlyph(hT,  0, 0, CRGB::Blue);          // tens
  drawGlyph(h1,  6, 0, CRGB::Blue);          // ones

  /* Colon (red) – rows 3 & 4, column 12 (steady; no per-second blink) */
  ledPtr[XY(12, 3)] = CRGB::Red;
  ledPtr[XY(12, 4)] = CRGB::Red;

  /* Minutes (green) – bottom half (rows 8-14) */
  drawGlyph(mT,  0, 8, CRGB::Green);         // tens
  drawGlyph(m1,  6, 8, CRGB::Green);         // ones

  FastLED.show();
}
