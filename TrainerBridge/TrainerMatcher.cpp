#include "TrainerMatcher.h"

bool TrainerMatcher::stringContainsIgnoreCase(String source, String needle)
{
  if (needle.length() == 0) return false;

  source.toLowerCase();
  needle.toLowerCase();

  return source.indexOf(needle) >= 0;
}

bool TrainerMatcher::addressesMatch(const String &a, const String &b)
{
  String lowerA = a;
  String lowerB = b;
  lowerA.toLowerCase();
  lowerB.toLowerCase();
  return lowerA == lowerB;
}

bool TrainerMatcher::isBridgeAdvert(const String &name, const uint8_t *mfrData, size_t mfrLen)
{
  if (mfrData != nullptr && mfrLen >= sizeof(BRIDGE_MFR_DATA) &&
      memcmp(mfrData, BRIDGE_MFR_DATA, sizeof(BRIDGE_MFR_DATA)) == 0)
  {
    return true;
  }
  String lower = name;
  lower.toLowerCase();
  return lower.startsWith("trainerbridge");
}

TrainerMatch TrainerMatcher::classify(
  const String &name,
  const String &address,
  bool advertisesFtms,
  bool isBridge,
  const char *targetNameContains,
  const char *targetMac
)
{
  if (isBridge) return TrainerMatch::IGNORE;

  if (targetMac != nullptr && strlen(targetMac) > 0)
  {
    return addressesMatch(address, String(targetMac)) ? TrainerMatch::CONNECT : TrainerMatch::IGNORE;
  }

  if (targetNameContains != nullptr && strlen(targetNameContains) > 0)
  {
    return stringContainsIgnoreCase(name, String(targetNameContains)) ? TrainerMatch::CONNECT : TrainerMatch::IGNORE;
  }

  return advertisesFtms ? TrainerMatch::CANDIDATE : TrainerMatch::IGNORE;
}

bool TrainerMatcher::selfCheck()
{
  const uint8_t marker[] = {0xFF, 0xFF, 'T', 'B', 0x01};
  const uint8_t other[] = {0x59, 0x00, 'T', 'B'};
  return classify("VanRysel D500", "AA:BB", false, false, "RYSEL", "") == TrainerMatch::CONNECT &&
         classify("Varysel D500", "AA:BB", false, false, "RYSEL", "") == TrainerMatch::CONNECT &&
         classify("Other trainer", "AA:BB", true, false, "RYSEL", "") == TrainerMatch::IGNORE &&
         classify("Other", "AA:BB", false, false, "VANRYSEL", "aa:bb") == TrainerMatch::CONNECT &&
         classify("VanRysel D500", "CC:DD", true, false, "VANRYSEL", "aa:bb") == TrainerMatch::IGNORE &&
         classify("Other", "AA:BB", true, false, "", "") == TrainerMatch::CANDIDATE &&
         classify("Other", "AA:BB", false, false, "", "") == TrainerMatch::IGNORE &&
         classify("Other", "AA:BB", true, true, "", "") == TrainerMatch::IGNORE &&
         classify("Other", "AA:BB", true, true, "", "aa:bb") == TrainerMatch::IGNORE &&
         isBridgeAdvert("Anything", marker, sizeof(marker)) &&
         !isBridgeAdvert("Anything", other, sizeof(other)) &&
         !isBridgeAdvert("Anything", nullptr, 0) &&
         isBridgeAdvert("TrainerBridge-A1B2", nullptr, 0) &&
         !isBridgeAdvert("Van Rysel D100", nullptr, 0);
}
