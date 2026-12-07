#pragma once

#if defined DASHBOARD_RPM_OBSERVED_FULL
static_assert(DASHBOARD_RPM_OBSERVED_FULL > 50 && DASHBOARD_RPM_FULL_PERCENT >= 10 &&
                  DASHBOARD_RPM_FULL_PERCENT <= 100,
              "Invalid dashboard RPM calibration");
#endif
#if defined DASHBOARD_SPEED_OBSERVED_FULL
static_assert(DASHBOARD_SPEED_OBSERVED_FULL > 0 && DASHBOARD_SPEED_FULL_PERCENT >= 0 &&
                  DASHBOARD_SPEED_FULL_PERCENT <= 100,
              "Invalid dashboard speed calibration");
#endif
#if defined DASHBOARD_RPM_LIMIT_PERCENT
static_assert(DASHBOARD_RPM_LIMIT_PERCENT >= 10 && DASHBOARD_RPM_LIMIT_PERCENT <= 100,
              "Invalid dashboard RPM limit");
#if defined DASHBOARD_RPM_OBSERVED_FULL
static_assert(DASHBOARD_RPM_LIMIT_PERCENT >= DASHBOARD_RPM_FULL_PERCENT,
              "Dashboard RPM limit is below the calibrated full-trigger value");
#endif
#endif

struct DashboardValues
{
  uint16_t rpm;
  uint16_t speed;
  uint16_t fuel;
  uint16_t adblue;
  int8_t gear;
  bool speedAvailable;
  bool fuelAvailable;
  bool leftIndicator;
  bool rightIndicator;
  bool roofLightAvailable;
  bool roofLightIndicator;
  bool lowBeam;
  bool highBeam;
  bool fogLight;
};

DashboardValues calculateDashboardValues()
{
  DashboardValues values = {};
  const bool engineActive = engineState == STARTING || engineState == RUNNING;
  values.rpm = engineActive ? currentRpm * 450 / 500 + 50 : currentRpm;
#if defined DASHBOARD_RPM_OBSERVED_FULL
  if (engineActive)
    values.rpm = constrain(map(values.rpm, 50, DASHBOARD_RPM_OBSERVED_FULL, 50,
                               RPM_MAX * DASHBOARD_RPM_FULL_PERCENT / 100), 0, RPM_MAX);
#endif
#if defined DASHBOARD_RPM_LIMIT_PERCENT
  if (values.rpm > RPM_MAX * DASHBOARD_RPM_LIMIT_PERCENT / 100)
    values.rpm = RPM_MAX * DASHBOARD_RPM_LIMIT_PERCENT / 100;
#endif
  values.fuelAvailable = true;
  if (engineActive)
  {
#if defined BATTERY_PROTECTION
    values.fuelAvailable = numberOfCells != 0;
    if (values.fuelAvailable)
    {
      const float cellVoltage = batteryVoltage / numberOfCells;
      const int16_t fuel = map_Generic<float, float, float, int16_t, int16_t>(
          cellVoltage, CUTOFF_VOLTAGE, FULLY_CHARGED_VOLTAGE, 0, 100);
      values.fuel = constrain(fuel, 0, 100);
    }
#else
    values.fuel = 90;
#endif
    values.adblue = 80;
  }

  values.speedAvailable = true;
  uint16_t speed = currentSpeed;
#if !defined SINGLE_SPEED_TRANSMISSION && !defined VIRTUAL_3_SPEED && !defined VIRTUAL_16_SPEED_SEQUENTIAL && !defined STEAM_LOCOMOTIVE_MODE
  if (!automatic)
  {
    values.speedAvailable = selectedGear >= 1 && selectedGear <= 3;
    if (values.speedAvailable)
      speed = currentSpeed * 100 / manualGearRatios[selectedGear - 1];
  }
#endif
  if (values.speedAvailable)
  {
    values.speed = map(speed, 0, RPM_MAX, 0, MAX_REAL_SPEED);
#if defined DASHBOARD_SPEED_OBSERVED_FULL
    values.speed = constrain(map(values.speed, 0, DASHBOARD_SPEED_OBSERVED_FULL, 0,
                                 SPEED_MAX * DASHBOARD_SPEED_FULL_PERCENT / 100), 0, SPEED_MAX);
#endif
  }

#if defined SINGLE_SPEED_TRANSMISSION
  const int8_t dashboardDriveState = driveState;
  values.gear = engineState == OFF || dashboardDriveState == 0 ? 0 :
                (dashboardDriveState == 3 || dashboardDriveState == 4 ? DASHBOARD_GEAR_REVERSE : DASHBOARD_GEAR_FORWARD);
#else
  values.gear = neutralGear ? 0 : (escInReverse ? -1 : (automatic ? selectedAutomaticGear : selectedGear));
#endif
  const bool commonIndicator = hazard || batteryProtection || (hazardsWhile5thWheelUnlocked && unlock5thWheel);
  values.leftIndicator = indicatorSoundOn && (indicatorLon || commonIndicator);
  values.rightIndicator = indicatorSoundOn && (indicatorRon || commonIndicator);
  values.roofLightAvailable = liveLightOutputsReady;
  values.roofLightIndicator = values.roofLightAvailable && ledcRead(7) != 0;
  values.lowBeam = lightsOn;
  values.highBeam = headLightsHighBeamOn || headLightsFlasherOn;
  values.fogLight = fogLightOn;
  return values;
}
