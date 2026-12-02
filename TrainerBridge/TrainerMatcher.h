#pragma once

#include <Arduino.h>

enum class TrainerMatch : uint8_t {
  IGNORE,     // not our trainer
  CONNECT,    // matches the pinned MAC or the name filter: connect right away
  CANDIDATE   // automatic mode: an FTMS trainer; the strongest one wins at scan end
};

class TrainerMatcher {
public:
  // Decides what to do with an advertised BLE device.
  // 1. Other TrainerBridges are always ignored (they advertise FTMS too).
  // 2. targetMac, when non-empty: exact, case-insensitive match.
  // 3. targetNameContains, when non-empty: case-insensitive substring of the name.
  // 4. Otherwise any device advertising the FTMS service is a candidate.
  static TrainerMatch classify(
    const String &name,
    const String &address,
    bool advertisesFtms,
    bool isBridge,
    const char *targetNameContains,
    const char *targetMac
  );

  // True for advertising data that carries the TrainerBridge marker
  // (manufacturer data 0xFFFF "TB"), or a name starting with "TrainerBridge".
  static bool isBridgeAdvert(const String &name, const uint8_t *mfrData, size_t mfrLen);

  // Manufacturer data every TrainerBridge advertises (company ID 0xFFFF, reserved for tests
  // and internal use, then "TB").
  static constexpr uint8_t BRIDGE_MFR_DATA[4] = {0xFF, 0xFF, 'T', 'B'};

  // Verifies the matcher logic at boot time.
  static bool selfCheck();

private:
  static bool addressesMatch(const String &a, const String &b);
  static bool stringContainsIgnoreCase(String source, String needle);
};
