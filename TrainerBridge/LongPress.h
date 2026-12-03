#pragma once

#include <Arduino.h>

// Detects a button held down for a given time. Fires once per press, never on release.
class LongPress {
public:
  explicit LongPress(unsigned long holdMs) : _holdMs(holdMs) {}

  // Call from loop() with the current button state. True exactly once per long press.
  bool update(bool pressed, unsigned long nowMs)
  {
    if (!pressed)
    {
      _down = false;
      _fired = false;
      return false;
    }
    if (!_down)
    {
      _down = true;
      _since = nowMs;
    }
    if (!_fired && nowMs - _since >= _holdMs)
    {
      _fired = true;
      return true;
    }
    return false;
  }

private:
  unsigned long _holdMs;
  unsigned long _since = 0;
  bool _down = false;
  bool _fired = false;
};
