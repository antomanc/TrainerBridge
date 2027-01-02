#pragma once

#include <Arduino.h>

// Status shown by colour, for boards with one addressable RGB LED instead of a plain one
// (M5Stack ATOM Lite). Dim on purpose: these LEDs are very bright up close.
struct RgbColor {
  uint8_t r, g, b;
  bool operator==(const RgbColor &o) const { return r == o.r && g == o.g && b == o.b; }
};

class RgbStatusLed {
public:
  static constexpr RgbColor OFF       = {0, 0, 0};
  static constexpr RgbColor WHITE     = {10, 10, 10}; // starting up
  static constexpr RgbColor BLUE_DIM  = {0, 0, 4};    // searching (blinks with OFF)
  static constexpr RgbColor BLUE      = {0, 0, 22};   // trainer found, connecting
  static constexpr RgbColor YELLOW    = {17, 10, 0};  // trainer connected, no clients yet
  static constexpr RgbColor GREEN     = {0, 18, 0};   // trainer and at least one client
  static constexpr RgbColor MAGENTA   = {19, 0, 19};  // button action accepted
  static constexpr unsigned long BLINK_MS = 500;
  static constexpr unsigned long SLEEP_PERIOD_MS = 6000;
  static constexpr unsigned long SLEEP_FLASH_MS = 100;

  void begin(int8_t pin)
  {
    _pin = pin;
    show(WHITE);
  }

  // Non-blocking update called from loop()
  void update(bool realConnected, bool connecting, int clients, bool asleep)
  {
    const unsigned long now = millis();
    if (_confirming && (long)(now - _confirmUntilMs) >= 0) _confirming = false;
    show(asleep ? pickAsleep(_confirming, connecting, now)
                : pick(_confirming, realConnected, connecting, clients, now));
  }

  // Magenta for durationMs, over any other state (e.g. "trainer forgotten").
  void confirm(unsigned long durationMs)
  {
    _confirmUntilMs = millis() + durationMs;
    _confirming = true;
  }

  // Pure state -> colour mapping
  static RgbColor pick(bool confirming, bool realConnected, bool connecting, int clients, unsigned long now)
  {
    if (confirming) return MAGENTA;
    if (realConnected) return clients > 0 ? GREEN : YELLOW;
    if (connecting) return BLUE;
    return (now / BLINK_MS) % 2 == 0 ? BLUE_DIM : OFF;
  }

  // Asleep: a short flash, so a dark LED still means "no power". Dark while connecting,
  // because that blocks loop().
  static RgbColor pickAsleep(bool confirming, bool connecting, unsigned long now)
  {
    if (confirming) return MAGENTA;
    return !connecting && now % SLEEP_PERIOD_MS < SLEEP_FLASH_MS ? BLUE_DIM : OFF;
  }

private:
  int8_t _pin = -1;
  RgbColor _shown = OFF;
  unsigned long _confirmUntilMs = 0;
  bool _confirming = false;

  // Sends the colour only when it changes.
  void show(RgbColor c)
  {
    if (_pin < 0 || c == _shown) return;
    _shown = c;
    rgbLedWrite(_pin, c.r, c.g, c.b);
  }
};
