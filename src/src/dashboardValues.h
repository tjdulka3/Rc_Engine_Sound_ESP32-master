#pragma once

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
  bool lowBeam;
  bool highBeam;
  bool fogLight;
};

DashboardValues calculateDashboardValues()
{
  DashboardValues values = {};
  const bool engineActive = engineState == STARTING || engineState == RUNNING;
  values.rpm = engineActive ? currentRpm * 450 / 500 + 50 : currentRpm;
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
#if !defined VIRTUAL_3_SPEED && !defined VIRTUAL_16_SPEED_SEQUENTIAL && !defined STEAM_LOCOMOTIVE_MODE
  if (!automatic)
  {
    values.speedAvailable = selectedGear >= 1 && selectedGear <= 3;
    if (values.speedAvailable)
      speed = currentSpeed * 100 / manualGearRatios[selectedGear - 1];
  }
#endif
  if (values.speedAvailable)
    values.speed = map(speed, 0, RPM_MAX, 0, MAX_REAL_SPEED);

  values.gear = neutralGear ? 0 : (escInReverse ? -1 : (automatic ? selectedAutomaticGear : selectedGear));
  const bool commonIndicator = hazard || batteryProtection || (hazardsWhile5thWheelUnlocked && unlock5thWheel);
  values.leftIndicator = indicatorSoundOn && (indicatorLon || commonIndicator);
  values.rightIndicator = indicatorSoundOn && (indicatorRon || commonIndicator);
  values.lowBeam = lightsOn;
  values.highBeam = headLightsHighBeamOn || headLightsFlasherOn;
  values.fogLight = fogLightOn;
  return values;
}
