/* ==========================================================================
 * ui_assets.h — AK POWER MONITOR V2
 * Compact PROGMEM pixel-art assets (char-map sprites, rendered as RGB565).
 * '.' = transparent, any other char = palette color passed at draw time.
 * ~1.2 KB flash total, zero RAM cost until drawn.
 * ========================================================================== */
#pragma once
#include <Arduino.h>

struct Sprite {
  uint8_t     w, h;
  const char* art;   // flattened row-major pixel map in PROGMEM
};

// Charging bolt — 7x9 (scale 2 for hero usage)
const char BOLT_ART[] PROGMEM =
  "....###"
  "...###."
  "..###.."
  ".###..."
  "#######"
  "...###."
  "..###.."
  ".###..."
  "###....";
const Sprite SPR_BOLT = { 7, 9, BOLT_ART };

// Bluetooth rune — 5x9 (header link indicator)
const char BT_MINI_ART[] PROGMEM =
  "..#.."
  "..##."
  "#.#.#"
  ".#.#."
  "..#.."
  ".#.#."
  "#.#.#"
  "..##."
  "..#..";
const Sprite SPR_BT_MINI = { 5, 9, BT_MINI_ART };

// Warning triangle with punched-out "!" — 13x11 (alerts / protection faults)
const char WARN_ART[] PROGMEM =
  "......*......"
  ".....***....."
  "....**.**...."
  "....**.**...."
  "...***.***..."
  "...***.***..."
  "..****.****.."
  "..*********.."
  "..****.****.."
  ".***********."
  "*************";
const Sprite SPR_WARNING = { 13, 11, WARN_ART };

// Thermometer — 7x13 (NTC temperature panel)
const char THERMO_ART[] PROGMEM =
  "..###.."
  "..#.#.."
  "..#.#.."
  "..#.#.."
  "..#.#.."
  "..#.#.."
  "..#.#.."
  "..#.#.."
  ".##.##."
  ".#####."
  ".#####."
  ".#####."
  "..###..";
const Sprite SPR_THERMO = { 7, 13, THERMO_ART };