#include "Settings.h"
#include "Config.h"
#include <Preferences.h>
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static constexpr char NVS_NAMESPACE[] = "trainerbridge";

static constexpr char KEY_TRAINER_MAC[] = "trainer_mac";
static constexpr char KEY_TRAINER_NAME[] = "trainer_name";
static constexpr char KEY_NAME[] = "name";
static constexpr char KEY_POWER_SCALE[] = "power_scale";
static constexpr char KEY_MASS[] = "mass_kg";
static constexpr char KEY_WHEEL[] = "wheel_mm";
static constexpr char KEY_VIRTUAL_SPEED[] = "virtual_speed";
static constexpr char KEY_SPEED_SOURCE[] = "speed_source";
static constexpr char KEY_SPEED_SENSOR[] = "speed_sensor";
static constexpr char KEY_SLEEP[] = "sleep_min";
static constexpr char KEY_TRAINER_PINNED[] = "trainer_pinned"; // internal, not settable

static void copyString(char *dst, size_t size, const char *src)
{
  snprintf(dst, size, "%s", src != nullptr ? src : "");
}

// Printable ASCII only, so the value is safe in a BLE name and on the serial console.
static bool isPrintableText(const char *s, size_t maxLen)
{
  size_t n = strlen(s);
  if (n > maxLen) return false;
  for (size_t i = 0; i < n; i++)
  {
    if (s[i] < 0x20 || s[i] > 0x7E) return false;
  }
  return true;
}

static bool parseFloatInRange(const char *in, float lo, float hi, float &out)
{
  char *end = nullptr;
  float v = strtof(in, &end);
  if (end == in || *end != '\0' || !(v >= lo && v <= hi)) return false;
  out = v;
  return true;
}

BridgeSettings SettingsStore::defaults()
{
  BridgeSettings s{};
  copyString(s.trainerMac, sizeof(s.trainerMac), "");
  char mac[18];
  if (parseMac(TARGET_MAC, mac)) copyString(s.trainerMac, sizeof(s.trainerMac), mac);
  s.trainerPinned = s.trainerMac[0] != '\0';
  copyString(s.trainerName, sizeof(s.trainerName), TARGET_NAME_CONTAINS);
  s.deviceName[0] = '\0';
  s.powerScale = DEFAULT_POWER_SCALE;
  s.massKg = VIRTUAL_TOTAL_MASS_KG;
  s.wheelMm = (uint16_t)(VIRTUAL_WHEEL_CIRCUMFERENCE_M * 1000.0f + 0.5f);
  s.virtualSpeed = ENABLE_VIRTUAL_SPEED;
  s.trainerSpeed = USE_TRAINER_SPEED;
  s.speedSensor = ENABLE_CSC_SERVICE;
  s.sleepMin = DEFAULT_SLEEP_MIN;
  return s;
}

bool SettingsStore::parseMac(const char *in, char *out)
{
  if (in == nullptr || strlen(in) != 17) return false;
  for (size_t i = 0; i < 17; i++)
  {
    char c = in[i];
    if (i % 3 == 2)
    {
      if (c != ':') return false;
    }
    else if (!isxdigit((unsigned char)c))
    {
      return false;
    }
    out[i] = (char)tolower((unsigned char)c);
  }
  out[17] = '\0';
  return true;
}

bool SettingsStore::parseBool(const char *in, bool &out)
{
  if (!strcasecmp(in, "on") || !strcasecmp(in, "1") || !strcasecmp(in, "true") || !strcasecmp(in, "yes"))
  {
    out = true;
    return true;
  }
  if (!strcasecmp(in, "off") || !strcasecmp(in, "0") || !strcasecmp(in, "false") || !strcasecmp(in, "no"))
  {
    out = false;
    return true;
  }
  return false;
}

bool SettingsStore::parseSpeedSource(const char *in, bool &useTrainer)
{
  if (!strcasecmp(in, "virtual"))
  {
    useTrainer = false;
    return true;
  }
  if (!strcasecmp(in, "trainer"))
  {
    useTrainer = true;
    return true;
  }
  return false;
}

void SettingsStore::load()
{
  _s = defaults();

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) return; // Nothing saved yet.

  char buf[34];
  if (prefs.isKey(KEY_TRAINER_MAC))
  {
    char mac[18];
    prefs.getString(KEY_TRAINER_MAC, buf, sizeof(buf));
    if (parseMac(buf, mac)) copyString(_s.trainerMac, sizeof(_s.trainerMac), mac);
    else _s.trainerMac[0] = '\0';
    _s.trainerPinned = prefs.getBool(KEY_TRAINER_PINNED, false);
  }
  if (prefs.isKey(KEY_TRAINER_NAME))
  {
    prefs.getString(KEY_TRAINER_NAME, buf, sizeof(buf));
    copyString(_s.trainerName, sizeof(_s.trainerName), buf);
  }
  if (prefs.isKey(KEY_NAME))
  {
    prefs.getString(KEY_NAME, buf, sizeof(buf));
    copyString(_s.deviceName, sizeof(_s.deviceName), buf);
  }
  if (prefs.isKey(KEY_POWER_SCALE)) _s.powerScale = prefs.getFloat(KEY_POWER_SCALE, _s.powerScale);
  if (prefs.isKey(KEY_MASS)) _s.massKg = prefs.getFloat(KEY_MASS, _s.massKg);
  if (prefs.isKey(KEY_WHEEL)) _s.wheelMm = prefs.getUShort(KEY_WHEEL, _s.wheelMm);
  if (prefs.isKey(KEY_VIRTUAL_SPEED)) _s.virtualSpeed = prefs.getBool(KEY_VIRTUAL_SPEED, _s.virtualSpeed);
  if (prefs.isKey(KEY_SPEED_SOURCE)) _s.trainerSpeed = prefs.getBool(KEY_SPEED_SOURCE, _s.trainerSpeed);
  if (prefs.isKey(KEY_SPEED_SENSOR)) _s.speedSensor = prefs.getBool(KEY_SPEED_SENSOR, _s.speedSensor);
  if (prefs.isKey(KEY_SLEEP)) _s.sleepMin = prefs.getUShort(KEY_SLEEP, _s.sleepMin);
  prefs.end();
}

bool SettingsStore::isSaved(const char *key) const
{
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) return false;
  bool saved = prefs.isKey(key);
  prefs.end();
  return saved;
}

SetResult SettingsStore::set(const char *key, const char *value)
{
  const BridgeSettings def = defaults();
  const bool clear = value == nullptr || value[0] == '\0';
  if (value == nullptr) value = "";

  BridgeSettings next = _s;
  bool needsReboot = false;

  if (!strcmp(key, KEY_TRAINER_MAC))
  {
    char mac[18];
    if (clear) copyString(next.trainerMac, sizeof(next.trainerMac), def.trainerMac);
    else if (parseMac(value, mac)) copyString(next.trainerMac, sizeof(next.trainerMac), mac);
    else return SetResult::INVALID_VALUE;
    next.trainerPinned = clear ? def.trainerPinned : true;
  }
  else if (!strcmp(key, KEY_TRAINER_NAME))
  {
    if (!isPrintableText(value, sizeof(next.trainerName) - 1)) return SetResult::INVALID_VALUE;
    copyString(next.trainerName, sizeof(next.trainerName), clear ? def.trainerName : value);
  }
  else if (!strcmp(key, KEY_NAME))
  {
    if (!isPrintableText(value, sizeof(next.deviceName) - 1)) return SetResult::INVALID_VALUE;
    copyString(next.deviceName, sizeof(next.deviceName), clear ? def.deviceName : value);
    needsReboot = true;
  }
  else if (!strcmp(key, KEY_POWER_SCALE))
  {
    if (clear) next.powerScale = def.powerScale;
    else if (!parseFloatInRange(value, 0.5f, 2.0f, next.powerScale)) return SetResult::INVALID_VALUE;
  }
  else if (!strcmp(key, KEY_MASS))
  {
    if (clear) next.massKg = def.massKg;
    else if (!parseFloatInRange(value, 30.0f, 250.0f, next.massKg)) return SetResult::INVALID_VALUE;
  }
  else if (!strcmp(key, KEY_WHEEL))
  {
    float mm = 0;
    if (clear) next.wheelMm = def.wheelMm;
    else if (parseFloatInRange(value, 1000.0f, 2500.0f, mm)) next.wheelMm = (uint16_t)(mm + 0.5f);
    else return SetResult::INVALID_VALUE;
  }
  else if (!strcmp(key, KEY_VIRTUAL_SPEED))
  {
    if (clear) next.virtualSpeed = def.virtualSpeed;
    else if (!parseBool(value, next.virtualSpeed)) return SetResult::INVALID_VALUE;
    needsReboot = true;
  }
  else if (!strcmp(key, KEY_SPEED_SOURCE))
  {
    if (clear) next.trainerSpeed = def.trainerSpeed;
    else if (!parseSpeedSource(value, next.trainerSpeed)) return SetResult::INVALID_VALUE;
  }
  else if (!strcmp(key, KEY_SPEED_SENSOR))
  {
    if (clear) next.speedSensor = def.speedSensor;
    else if (!parseBool(value, next.speedSensor)) return SetResult::INVALID_VALUE;
    needsReboot = true;
  }
  else if (!strcmp(key, KEY_SLEEP))
  {
    float minutes = 0;
    if (clear) next.sleepMin = def.sleepMin;
    else if (parseFloatInRange(value, 0.0f, SLEEP_MIN_MAX, minutes) && minutes == (uint16_t)minutes)
      next.sleepMin = (uint16_t)minutes;
    else return SetResult::INVALID_VALUE;
  }
  else
  {
    return SetResult::UNKNOWN_KEY;
  }

  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false))
  {
    if (!strcmp(key, KEY_TRAINER_MAC))
    {
      if (clear) prefs.remove(KEY_TRAINER_PINNED);
      else prefs.putBool(KEY_TRAINER_PINNED, true);
    }
    if (clear) prefs.remove(key);
    else if (!strcmp(key, KEY_TRAINER_MAC)) prefs.putString(key, next.trainerMac);
    else if (!strcmp(key, KEY_TRAINER_NAME)) prefs.putString(key, next.trainerName);
    else if (!strcmp(key, KEY_NAME)) prefs.putString(key, next.deviceName);
    else if (!strcmp(key, KEY_POWER_SCALE)) prefs.putFloat(key, next.powerScale);
    else if (!strcmp(key, KEY_MASS)) prefs.putFloat(key, next.massKg);
    else if (!strcmp(key, KEY_WHEEL)) prefs.putUShort(key, next.wheelMm);
    else if (!strcmp(key, KEY_VIRTUAL_SPEED)) prefs.putBool(key, next.virtualSpeed);
    else if (!strcmp(key, KEY_SPEED_SOURCE)) prefs.putBool(key, next.trainerSpeed);
    else if (!strcmp(key, KEY_SPEED_SENSOR)) prefs.putBool(key, next.speedSensor);
    else if (!strcmp(key, KEY_SLEEP)) prefs.putUShort(key, next.sleepMin);
    prefs.end();
  }

  _s = next;
  return needsReboot ? SetResult::OK_REBOOT : SetResult::OK;
}

void SettingsStore::learnTrainer(const char *mac)
{
  char parsed[18];
  if (!parseMac(mac, parsed)) return;
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false))
  {
    prefs.putString(KEY_TRAINER_MAC, parsed);
    prefs.putBool(KEY_TRAINER_PINNED, false);
    prefs.end();
  }
  copyString(_s.trainerMac, sizeof(_s.trainerMac), parsed);
  _s.trainerPinned = false;
}

void SettingsStore::forgetTrainer()
{
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false))
  {
    prefs.remove(KEY_TRAINER_MAC);
    prefs.remove(KEY_TRAINER_PINNED);
    prefs.remove(KEY_TRAINER_NAME);
    prefs.end();
  }
  const BridgeSettings def = defaults();
  copyString(_s.trainerMac, sizeof(_s.trainerMac), def.trainerMac);
  copyString(_s.trainerName, sizeof(_s.trainerName), def.trainerName);
  _s.trainerPinned = def.trainerPinned;
}

void SettingsStore::resetAll()
{
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false))
  {
    prefs.clear();
    prefs.end();
  }
  _s = defaults();
}

bool SettingsStore::selfCheck()
{
  char mac[18];
  bool b = false;
  bool useTrainer = false;
  return parseMac("AA:bb:0C:dd:EE:ff", mac) && !strcmp(mac, "aa:bb:0c:dd:ee:ff") &&
         !parseMac("aa:bb:cc:dd:ee", mac) && !parseMac("aa-bb-cc-dd-ee-ff", mac) &&
         !parseMac("gg:bb:cc:dd:ee:ff", mac) &&
         parseBool("ON", b) && b && parseBool("off", b) && !b && !parseBool("maybe", b) &&
         parseSpeedSource("trainer", useTrainer) && useTrainer &&
         parseSpeedSource("virtual", useTrainer) && !useTrainer &&
         !parseSpeedSource("other", useTrainer);
}
