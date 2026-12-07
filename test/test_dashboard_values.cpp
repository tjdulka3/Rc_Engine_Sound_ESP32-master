#include <cassert>
#include <cstdint>

enum { OFF, STARTING, RUNNING, STOPPING };
const int8_t DASHBOARD_GEAR_FORWARD = -3;
const int8_t DASHBOARD_GEAR_REVERSE = -4;
const int RPM_MAX = 500;
const int SPEED_MAX = 120;
const int MAX_REAL_SPEED = 110;

#if defined DASHBOARD_CALIBRATION_TEST
#define DASHBOARD_RPM_OBSERVED_FULL 240
#define DASHBOARD_SPEED_OBSERVED_FULL 45
#define DASHBOARD_RPM_FULL_PERCENT 80
#define DASHBOARD_SPEED_FULL_PERCENT 60
#define DASHBOARD_RPM_LIMIT_PERCENT 80
#endif

int engineState = OFF;
int driveState = 0;
int32_t currentRpm = 0;
uint16_t currentSpeed = 0;
uint8_t selectedGear = 1;
uint8_t selectedAutomaticGear = 2;
bool automatic = false;
bool neutralGear = false;
bool escInReverse = false;
bool indicatorSoundOn = false;
bool indicatorLon = false;
bool indicatorRon = false;
bool liveLightOutputsReady = false;
uint32_t roofLightDuty = 0;
int ledcReadCalls = 0;
uint32_t ledcRead(uint8_t channel)
{
  assert(channel == 7);
  ++ledcReadCalls;
  return roofLightDuty;
}
bool hazard = false;
bool batteryProtection = false;
bool hazardsWhile5thWheelUnlocked = false;
bool unlock5thWheel = false;
bool lightsOn = false;
bool headLightsHighBeamOn = false;
bool headLightsFlasherOn = false;
bool fogLightOn = false;
int manualGearRatios[3] = {305, 165, 100};

long map(long value, long inMin, long inMax, long outMin, long outMax)
{
  return (value - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

long constrain(long value, long minimum, long maximum)
{
  return value < minimum ? minimum : (value > maximum ? maximum : value);
}

#include "dashboardValues.h"

int main()
{
  roofLightDuty = 128;
  assert(!calculateDashboardValues().roofLightAvailable);
  assert(!calculateDashboardValues().roofLightIndicator);
  assert(ledcReadCalls == 0);
  liveLightOutputsReady = true;
  assert(calculateDashboardValues().roofLightAvailable);
  assert(calculateDashboardValues().roofLightIndicator);
  roofLightDuty = 0;
  assert(!calculateDashboardValues().roofLightIndicator);
#if defined DASHBOARD_CALIBRATION_TEST
  engineState = RUNNING;
  assert(calculateDashboardValues().rpm == 50);
  assert(calculateDashboardValues().speed == 0);
  currentRpm = 106;
  assert(calculateDashboardValues().rpm == 225);
  assert(calculateDashboardValues().speed == 0);
  currentRpm = 212;
  currentSpeed = 205;
  assert(calculateDashboardValues().rpm == 400);
  assert(calculateDashboardValues().speed == 72);
  currentRpm = 500;
  currentSpeed = 500;
  assert(calculateDashboardValues().rpm == 400);
  assert(calculateDashboardValues().speed == 120);
  engineState = OFF;
  assert(calculateDashboardValues().rpm == 400);
  currentRpm = 100;
  assert(calculateDashboardValues().rpm == 100);
  currentRpm = 0;
  currentSpeed = 0;
#endif
#if defined SINGLE_SPEED_TRANSMISSION
  assert(calculateDashboardValues().gear == 0);
  engineState = STARTING;
  assert(calculateDashboardValues().gear == 0);
  engineState = RUNNING;
  driveState = 1;
  currentSpeed = 250;
  selectedGear = 3;
  neutralGear = true;
  escInReverse = true;
  assert(calculateDashboardValues().gear == DASHBOARD_GEAR_FORWARD);
#if defined DASHBOARD_CALIBRATION_TEST
  assert(calculateDashboardValues().speed == 88);
#else
  assert(calculateDashboardValues().speed == 55);
#endif
  driveState = 2;
  assert(calculateDashboardValues().gear == DASHBOARD_GEAR_FORWARD);
  driveState = 3;
  assert(calculateDashboardValues().gear == DASHBOARD_GEAR_REVERSE);
  driveState = 4;
  assert(calculateDashboardValues().gear == DASHBOARD_GEAR_REVERSE);
  driveState = 0;
  assert(calculateDashboardValues().gear == 0);
  driveState = 1;
  engineState = OFF;
  assert(calculateDashboardValues().gear == 0);
#else
  engineState = RUNNING;
  assert(calculateDashboardValues().gear == 1);
  automatic = true;
  assert(calculateDashboardValues().gear == 2);
  escInReverse = true;
  assert(calculateDashboardValues().gear == -1);
  neutralGear = true;
  assert(calculateDashboardValues().gear == 0);
#endif
}
