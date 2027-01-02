#pragma once

#include <Arduino.h>

// Settings that can change without recompiling. Each one starts from its Config.h default
// and is overridden by a value saved in NVS (serial `set`, the web page, or a learned
// trainer). Precedence: saved value > Config.h > automatic behaviour.
struct BridgeSettings {
  char trainerMac[18];   // pinned or learned trainer MAC, lowercase; "" = none
  bool trainerPinned;    // trainerMac was set by the user (not learned automatically)
  char trainerName[33];  // trainer name filter (case-insensitive substring); "" = none
  char deviceName[21];   // Bluetooth name; "" = DEVICE_NAME plus a "-XXXX" suffix
  float powerScale;
  float massKg;          // rider + bike, for virtual speed
  uint16_t wheelMm;      // wheel circumference, must match the Garmin setting
  bool virtualSpeed;
  bool trainerSpeed;     // false = virtual model from power (default), true = trainer speed/distance with virtual fallback
  bool speedSensor;      // CSC service for Garmin
  uint16_t sleepMin;     // minutes without pedalling before sleeping; 0 = never
};

enum class SetResult : uint8_t {
  OK,             // applied now
  OK_REBOOT,      // saved, applied after a reboot
  UNKNOWN_KEY,
  INVALID_VALUE
};

class SettingsStore {
public:
  // Config.h values, nothing saved.
  static BridgeSettings defaults();

  // Defaults, then every key found in NVS.
  void load();

  const BridgeSettings &get() const { return _s; }

  // Validates, saves to NVS and updates the in-memory value. An empty value removes the
  // saved key, so the setting goes back to its Config.h default.
  SetResult set(const char *key, const char *value);

  // Saves the trainer chosen automatically, so later scans connect only to it.
  void learnTrainer(const char *mac);

  // Removes the saved trainer MAC and name filter: the next scan picks automatically
  // (or uses the Config.h target, if one is compiled in).
  void forgetTrainer();

  // Removes every saved setting.
  void resetAll();

  // True if this key's value has been saved (as opposed to the Config.h default).
  bool isSaved(const char *key) const;

  // "aa:bb:cc:dd:ee:ff", any case. Lowercased into out (18 bytes).
  static bool parseMac(const char *in, char *out);
  static bool parseBool(const char *in, bool &out);
  static bool parseSpeedSource(const char *in, bool &useTrainer);

  static bool selfCheck();

private:
  BridgeSettings _s = defaults();
};
