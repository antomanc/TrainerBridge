#include "VirtualSpeedModel.h"

float VirtualSpeedModel::s_totalMassKg = VIRTUAL_TOTAL_MASS_KG;
float VirtualSpeedModel::s_wheelCircumferenceM = VIRTUAL_WHEEL_CIRCUMFERENCE_M;

void VirtualSpeedModel::configure(float totalMassKg, float wheelM)
{
  if (totalMassKg > 0.0f) s_totalMassKg = totalMassKg;
  if (wheelM > 0.0f) s_wheelCircumferenceM = wheelM;
}

VirtualSpeedModel::VirtualSpeedModel()
  : _speedMps(0.0f),
    _cumulativeRevs(0),
    _lastEventMs(0),
    _wheelRemainder(0.0f),
    _lastUpdateMs(0),
    _cumulativeCrankRevs(0),
    _lastCrankEventMs(0),
    _lastCadenceUpdateMs(0),
    _lastCadence05Rpm(0),
    _crankRemainder(0.0f),
    _hasCadenceSample(false),
    _lastTrainerDistM(0),
    _hasLastTrainerDist(false)
{
}

float VirtualSpeedModel::solveSteadyStateSpeed(int16_t watts)
{
  if (watts <= 0) return 0.0f;

  const float aeroFactor = 0.5f * VIRTUAL_AIR_DENSITY_KG_M3 * VIRTUAL_CDA;
  const float rollingForce = VIRTUAL_CRR * s_totalMassKg * 9.80665f;
  const float wheelPower = (float)watts * VIRTUAL_DRIVETRAIN_EFFICIENCY;

  // Initial estimate
  float speed = 8.0f;

  // Newton-Raphson iterations to solve: aeroFactor * v^3 + rollingForce * v - wheelPower = 0
  for (uint8_t i = 0; i < 6; i++)
  {
    float speedSquared = speed * speed;
    float error = aeroFactor * speedSquared * speed + rollingForce * speed - wheelPower;
    float derivative = 3.0f * aeroFactor * speedSquared + rollingForce;

    speed -= error / derivative;
  }

  return (speed > 0.0f) ? speed : 0.0f;
}

void VirtualSpeedModel::update(
  int16_t watts,
  unsigned long nowMs,
  bool hasTrainerSpeed,
  uint16_t trainerSpeed001Kmh,
  bool hasTrainerDistance,
  uint32_t trainerDistanceM
)
{
  const bool useTrainerSpeed = hasTrainerSpeed && (trainerSpeed001Kmh > 0 || watts <= 0);
  const bool firstUpdate = _lastUpdateMs == 0;
  float dt = 0.0f;
  if (firstUpdate)
  {
    _lastUpdateMs = nowMs;
    if (!useTrainerSpeed) _speedMps = solveSteadyStateSpeed(watts);
  }
  else
  {
    dt = (float)(nowMs - _lastUpdateMs) / 1000.0f;
    _lastUpdateMs = nowMs;
    if (dt > 3.0f) dt = 0.25f; // Clamp anomalous gaps
  }

  if (useTrainerSpeed)
  {
    _speedMps = (float)trainerSpeed001Kmh / 360.0f;
  }
  else if (!firstUpdate && dt > 0.0f)
  {
    const float targetSpeed = solveSteadyStateSpeed(watts);

    // Inertia and flywheel deceleration model
    if (targetSpeed > _speedMps)
    {
      const float maxAccelDelta = 2.5f * dt; // max 2.5 m/s^2 acceleration
      if (targetSpeed - _speedMps > maxAccelDelta)
      {
        _speedMps += maxAccelDelta;
      }
      else
      {
        _speedMps = targetSpeed;
      }
    }
    else if (targetSpeed < _speedMps)
    {
      const float maxDecelDelta = VIRTUAL_COASTING_DECEL_RATE * dt;
      if (_speedMps - targetSpeed > maxDecelDelta)
      {
        _speedMps -= maxDecelDelta;
      }
      else
      {
        _speedMps = targetSpeed;
      }
    }

    if (_speedMps < 0.2f)
    {
      _speedMps = 0.0f;
    }
  }

  // Distance advance for this sample (always non-negative so wheel counters stay monotonic).
  float deltaDistM = 0.0f;
  if (hasTrainerDistance)
  {
    const uint32_t rawDistM = trainerDistanceM & 0x00FFFFFF;
    if (!_hasLastTrainerDist)
    {
      if (_cumulativeRevs == 0 && _wheelRemainder == 0.0f)
      {
        deltaDistM = (float)rawDistM;
      }
      _hasLastTrainerDist = true;
    }
    else if (rawDistM >= _lastTrainerDistM)
    {
      deltaDistM = (float)(rawDistM - _lastTrainerDistM);
    }
    else if ((_lastTrainerDistM - rawDistM) > 0x00800000UL)
    {
      // 24-bit FTMS total distance rollover.
      deltaDistM = (float)((rawDistM + 0x01000000UL) - _lastTrainerDistM);
    }
    else
    {
      // Trainer reset its session odometer: count forward from 0 without moving counters backward.
      deltaDistM = (float)rawDistM;
    }
    _lastTrainerDistM = rawDistM;
  }
  else
  {
    _hasLastTrainerDist = false;
    if (!firstUpdate && dt > 0.0f)
    {
      deltaDistM = _speedMps * dt;
    }
  }

  if (deltaDistM > 0.0f)
  {
    const float deltaRevs = deltaDistM / s_wheelCircumferenceM;
    const float startingRemainder = _wheelRemainder;
    const float accumulatedRevs = startingRemainder + deltaRevs;
    const uint32_t completedRevs = (uint32_t)accumulatedRevs;
    _wheelRemainder = accumulatedRevs - (float)completedRevs;
    if (completedRevs > 0)
    {
      _cumulativeRevs += completedRevs;
      if (!firstUpdate && dt > 0.0f)
      {
        const float crossingFraction = ((float)completedRevs - startingRemainder) / deltaRevs;
        const unsigned long elapsedMs = (unsigned long)(dt * 1000.0f);
        unsigned long elapsedAtCrossing = (unsigned long)(crossingFraction * (float)elapsedMs + 0.5f);
        if (elapsedAtCrossing > elapsedMs) elapsedAtCrossing = elapsedMs;
        const unsigned long candidateMs = nowMs - (elapsedMs - elapsedAtCrossing);
        if (candidateMs >= _lastEventMs) _lastEventMs = candidateMs;
      }
      else
      {
        _lastEventMs = nowMs;
      }
    }
  }
}

uint16_t VirtualSpeedModel::getLastWheelEventTime1024() const
{
  return (uint16_t)(((uint64_t)_lastEventMs * 1024ULL) / 1000ULL);
}

uint16_t VirtualSpeedModel::getLastWheelEventTime2048() const
{
  return (uint16_t)(((uint64_t)_lastEventMs * 2048ULL) / 1000ULL);
}

uint16_t VirtualSpeedModel::getLastCrankEventTime1024() const
{
  return (uint16_t)(((uint64_t)_lastCrankEventMs * 1024ULL) / 1000ULL);
}

void VirtualSpeedModel::updateCadence(uint16_t cadence05Rpm, unsigned long nowMs)
{
  if (!_hasCadenceSample)
  {
    _hasCadenceSample = true;
    _lastCadenceUpdateMs = nowMs;
    _lastCadence05Rpm = cadence05Rpm;
    return;
  }

  const unsigned long elapsedMs = nowMs - _lastCadenceUpdateMs;
  _lastCadenceUpdateMs = nowMs;
  const uint16_t previousCadence05Rpm = _lastCadence05Rpm;
  _lastCadence05Rpm = cadence05Rpm;

  if (elapsedMs == 0 || elapsedMs >= POWER_STALE_TIMEOUT_MS) return;

  const float averageRpm = (float)(previousCadence05Rpm + cadence05Rpm) / 4.0f;
  const float deltaRevs = averageRpm * (float)elapsedMs / 60000.0f;
  if (deltaRevs <= 0.0f) return;

  const float startingRemainder = _crankRemainder;
  const float accumulatedRevs = startingRemainder + deltaRevs;
  const uint32_t completedRevs = (uint32_t)accumulatedRevs;
  if (completedRevs > 0)
  {
    const float crossingFraction = ((float)completedRevs - startingRemainder) / deltaRevs;
    const unsigned long elapsedAtCrossing = (unsigned long)(crossingFraction * (float)elapsedMs + 0.5f);
    _lastCrankEventMs = nowMs - (elapsedMs - elapsedAtCrossing);
    _cumulativeCrankRevs = (uint16_t)(_cumulativeCrankRevs + completedRevs);
  }
  _crankRemainder = accumulatedRevs - (float)completedRevs;
}

void VirtualSpeedModel::stop(unsigned long nowMs)
{
  _speedMps = 0.0f;
  _lastUpdateMs = nowMs;
  // Preserve cumulative counters, but never integrate across a disconnect.
  _hasCadenceSample = false;
  _crankRemainder = 0.0f;
  _hasLastTrainerDist = false;
}

void VirtualSpeedModel::reset()
{
  _speedMps = 0.0f;
  _cumulativeRevs = 0;
  _lastEventMs = 0;
  _wheelRemainder = 0.0f;
  _lastUpdateMs = 0;
  _cumulativeCrankRevs = 0;
  _lastCrankEventMs = 0;
  _lastCadenceUpdateMs = 0;
  _lastCadence05Rpm = 0;
  _crankRemainder = 0.0f;
  _hasCadenceSample = false;
  _lastTrainerDistM = 0;
  _hasLastTrainerDist = false;
}

float VirtualSpeedModel::getDistanceKm() const
{
  return ((float)_cumulativeRevs + _wheelRemainder) * s_wheelCircumferenceM / 1000.0f;
}

uint32_t VirtualSpeedModel::getDistanceMeters() const
{
  float dist = ((float)_cumulativeRevs + _wheelRemainder) * s_wheelCircumferenceM;
  if (dist < 0.0f) dist = 0.0f;
  uint32_t distM = (uint32_t)(dist + 1e-3f);
  return distM & 0x00FFFFFF; // Clamped to 24-bit for FTMS compatibility
}

bool VirtualSpeedModel::selfCheck()
{
  float speedAt0W = solveSteadyStateSpeed(0);
  float speedAt150W = solveSteadyStateSpeed(150) * 3.6f;

  return (speedAt0W == 0.0f) &&
         (speedAt150W >= 30.0f) &&
         (speedAt150W <= 31.0f);
}
