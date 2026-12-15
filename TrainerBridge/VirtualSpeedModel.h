#pragma once

#include <Arduino.h>
#include "Config.h"

class VirtualSpeedModel {
public:
  VirtualSpeedModel();

  // Uses trainer-reported speed and distance when available, otherwise models them from watts.
  void update(
    int16_t watts,
    unsigned long nowMs,
    bool hasTrainerSpeed = false,
    uint16_t trainerSpeed001Kmh = 0,
    bool hasTrainerDistance = false,
    uint32_t trainerDistanceM = 0
  );

  // Brings the virtual wheel to an immediate stop.
  void stop(unsigned long nowMs);

  // Integrates trainer cadence for CSC crank revolution notifications.
  void updateCadence(uint16_t cadence05Rpm, unsigned long nowMs);

  // Resets revolutions, speed, and distance to zero.
  void reset();

  // Getters
  float getSpeedMps() const { return _speedMps; }
  float getSpeedKmh() const { return _speedMps * 3.6f; }
  uint32_t getCumulativeRevs() const { return _cumulativeRevs; }
  uint16_t getCumulativeCrankRevs() const { return _cumulativeCrankRevs; }

  // CSC Service (0x1816) uses 1/1024 second resolution (Garmin Speed Sensor standard)
  uint16_t getLastWheelEventTime1024() const;
  uint16_t getLastCrankEventTime1024() const;

  // CPS Service (0x1818) uses 1/2048 second resolution
  uint16_t getLastWheelEventTime2048() const;

  float getDistanceKm() const;
  uint32_t getDistanceMeters() const;

  // Rider + bike mass and wheel circumference; Config.h values until set.
  static void configure(float totalMassKg, float wheelM);
  static float wheelCircumferenceM() { return s_wheelCircumferenceM; }

  // Solves flat-road steady-state speed using aerodynamic and rolling resistance formula.
  static float solveSteadyStateSpeed(int16_t watts);

  // Boot-time self-check
  static bool selfCheck();

private:
  static float s_totalMassKg;
  static float s_wheelCircumferenceM;

  float _speedMps;
  uint32_t _cumulativeRevs;
  unsigned long _lastEventMs;
  float _wheelRemainder;
  unsigned long _lastUpdateMs;
  uint16_t _cumulativeCrankRevs;
  unsigned long _lastCrankEventMs;
  unsigned long _lastCadenceUpdateMs;
  uint16_t _lastCadence05Rpm;
  float _crankRemainder;
  bool _hasCadenceSample;
  uint32_t _lastTrainerDistM;
  bool _hasLastTrainerDist;
};
