
#include <Arduino.h>
#include <Update.h>
#include <esp_ota_ops.h>

// Keep the order stable: the import request sends these values in this order.
#define CONFIG_FIELDS(X) \
  X(useTrailer1, 0, 1) X(useTrailer2, 0, 1) X(useTrailer3, 0, 1) \
  X(broadcastAddress1[0], 0, 255) X(broadcastAddress1[1], 0, 255) X(broadcastAddress1[2], 0, 255) \
  X(broadcastAddress1[3], 0, 255) X(broadcastAddress1[4], 0, 255) X(broadcastAddress1[5], 0, 255) \
  X(broadcastAddress2[0], 0, 255) X(broadcastAddress2[1], 0, 255) X(broadcastAddress2[2], 0, 255) \
  X(broadcastAddress2[3], 0, 255) X(broadcastAddress2[4], 0, 255) X(broadcastAddress2[5], 0, 255) \
  X(broadcastAddress3[0], 0, 255) X(broadcastAddress3[1], 0, 255) X(broadcastAddress3[2], 0, 255) \
  X(broadcastAddress3[3], 0, 255) X(broadcastAddress3[4], 0, 255) X(broadcastAddress3[5], 0, 255) \
  X(hazardsWhile5thWheelUnlocked, 0, 1) X(xenonLights, 0, 1) X(separateFullBeam, 0, 1) \
  X(indicatorsAsSidemarkers, 0, 1) X(flickeringWileCranking, 0, 1) X(swap_L_R_indicators, 0, 1) \
  X(noCabLights, 0, 1) X(noFogLights, 0, 1) X(ledIndicators, 0, 1) X(flashingBlueLight, 0, 1) \
  X(neopixelMode, 1, 5) \
  X(cabLightsBrightness, 0, 255) X(rearlightDimmedBrightness, 0, 255) \
  X(rearlightParkingBrightness, 0, 255) X(headlightParkingBrightness, 0, 255) \
  X(sideLightsBrightness, 0, 255) X(reversingLightBrightness, 0, 255) X(fogLightBrightness, 0, 255) \
  X(escPulseSpan, 500, 1200) X(escTakeoffPunch, 0, 150) X(escReversePlus, 0, 220) \
  X(crawlerEscRampTime, 0, 20) X(globalAccelerationPercentage, 1, 200) \
  X(brakeMargin, 0, 20) X(RZ7886_FREQUENCY, 200, 1000) X(RZ7886_DRAGBRAKE_DUTY, 0, 100) \
  X(CH1L, 600, 2200) X(CH1C, 600, 2200) X(CH1R, 600, 2200) \
  X(CH2L, 600, 2200) X(CH2C, 600, 2200) X(CH2R, 600, 2200) X(CH4L, 600, 2200) X(CH4R, 600, 2200) \
  X(idleShutdownSeconds, 1, maxIdleTimeoutSeconds) X(lightShutdownSeconds, 1, maxIdleTimeoutSeconds)

#define CONFIG_COUNT_FIELD(field, minimum, maximum) + 1
const size_t configFieldCount = 0 CONFIG_FIELDS(CONFIG_COUNT_FIELD);
#undef CONFIG_COUNT_FIELD

// Reads one decimal value and its separator; the last value ends at the end of the string.
bool readConfigValue(const String &data, size_t &position, uint32_t maximum, uint32_t &value)
{
  value = 0;
  size_t start = position;
  while (position < data.length() && data[position] >= '0' && data[position] <= '9')
  {
    uint32_t digit = data[position++] - '0';
    if (value > maximum / 10 || (value == maximum / 10 && digit > maximum % 10))
      return false;
    value = value * 10 + digit;
  }
  if (position == start)
    return false;
  if (position < data.length() && data[position] != ',')
    return false;
  position++;
  return true;
}

void printConfigJsonString(WiFiClient &client, const char *text)
{
  client.print('"');
  while (*text)
  {
    unsigned char c = *text++;
    if (c == '"' || c == '\\')
      client.print('\\');
    if (c < 0x20)
      client.printf("\\u%04x", c);
    else
      client.print((char)c);
  }
  client.print('"');
}

void sendConfigJson(WiFiClient &client)
{
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();
  client.print("{\"version\":1,\"settings\":{");
#define CONFIG_PRINT_FIELD(field, minimum, maximum) client.printf("\"%s\":%lu,", #field, (unsigned long)(field));
  CONFIG_FIELDS(CONFIG_PRINT_FIELD)
#undef CONFIG_PRINT_FIELD
  client.print("\"sounds\":{");
  for (int i = 0; i < soundVolumeCount; ++i)
  {
    if (i) client.print(',');
    printConfigJsonString(client, soundVolumeTable[i].name);
    client.printf(":%d", *soundVolumeTable[i].value);
  }
  client.print("}}}");
}

void printLiveLight(WiFiClient &client, const char *name, uint8_t channel, bool available)
{
  client.print(',');
  printConfigJsonString(client, name);
  client.print(':');
  if (!liveLightOutputsReady || !available)
    client.print("null");
  else
    client.print(ledcRead(channel) ? "true" : "false");
}

void printLiveSound(WiFiClient &client, const char *name, bool active, bool &first)
{
  if (!active)
    return;
  if (!first)
    client.print(',');
  printConfigJsonString(client, name);
  first = false;
}

void sendLiveValues(WiFiClient &client)
{
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();
  client.printf("{\"failsafe\":%s,\"channels\":[", failSafe ? "true" : "false");
  for (int i = 1; i <= 4; ++i)
  {
    if (i > 1) client.print(',');
    const uint16_t value = pulseWidthRaw[i];
    if (value)
      client.print(value);
    else
      client.print("null");
  }
  const DashboardValues dashboardValues = calculateDashboardValues();
#if defined SPI_DASHBOARD
  client.print("],\"dashboard\":{\"enabled\":true");
#else
  client.print("],\"dashboard\":{\"enabled\":false");
#endif
  client.printf(",\"rpm\":%u,\"speed\":", dashboardValues.rpm);
  if (dashboardValues.speedAvailable)
    client.print(dashboardValues.speed);
  else
    client.print("null");
  client.print(",\"fuel\":");
  if (dashboardValues.fuelAvailable)
    client.print(dashboardValues.fuel);
  else
    client.print("null");
#if defined BATTERY_PROTECTION
  client.print(",\"fuelSource\":\"battery estimate\",\"voltage\":");
  if (numberOfCells)
    client.printf("%.2f", batteryVoltage);
  else
    client.print("null");
#else
  client.print(",\"fuelSource\":\"simulated\",\"voltage\":null");
#endif
  client.printf(",\"adblue\":%u,\"gear\":%d,\"leftIndicator\":%s,\"rightIndicator\":%s,\"roofLightIndicator\":",
                dashboardValues.adblue, dashboardValues.gear,
                dashboardValues.leftIndicator ? "true" : "false",
                dashboardValues.rightIndicator ? "true" : "false");
  if (!dashboardValues.roofLightAvailable)
    client.print("null");
  else
    client.print(dashboardValues.roofLightIndicator ? "true" : "false");
  client.printf(",\"lowBeam\":%s,\"highBeam\":%s,\"fogLight\":%s},\"lights\":{",
                dashboardValues.lowBeam ? "true" : "false",
                dashboardValues.highBeam ? "true" : "false",
                dashboardValues.fogLight ? "true" : "false");
  client.print("\"Headlights\":");
  if (liveLightOutputsReady)
    client.print(ledcRead(15) ? "true" : "false");
  else
    client.print("null");
  printLiveLight(client, "Tail / brake lights", 2, true);
  printLiveLight(client, "Left indicator", 3, true);
  printLiveLight(client, "Right indicator", 4, true);
  printLiveLight(client, "Fog lights", 5, true);
  printLiveLight(client, "Reversing lights", 6, true);
  printLiveLight(client, "Roof lights", 7, true);
#if defined SPI_DASHBOARD
  printLiveLight(client, "Side lights", 8, false);
  printLiveLight(client, "Beacon 1", 9, false);
  printLiveLight(client, "Beacon 2", 10, false);
#else
  printLiveLight(client, "Side lights", 8, true);
  printLiveLight(client, "Beacon 1", 9, true);
  printLiveLight(client, "Beacon 2", 10, true);
#endif
#if defined THIRD_BRAKELIGHT && !defined RZ7886_DRIVER_MODE && !defined SERVOS_HYDRAULIC_EXCAVATOR && !defined SERVOS_KABOLITE_K336_EXCAVATOR
  printLiveLight(client, "Third brake light", 11, true);
#else
  printLiveLight(client, "Third brake light", 11, false);
#endif
  printLiveLight(client, "Cab light", 12, CABLIGHT_PIN >= 0);
#if defined NEOPIXEL_ENABLED
  for (int i = 0; i < NEOPIXEL_COUNT; ++i)
  {
    client.printf(",\"NeoPixel %d\":", i + 1);
    if (!liveLightOutputsReady)
      client.print("null");
    else
      client.print(NEOPIXEL_BRIGHTNESS && (rgbLEDs[i].r || rgbLEDs[i].g || rgbLEDs[i].b) ? "true" : "false");
  }
#endif
  const bool variableActive = variableTimer && timerStarted(variableTimer);
  const bool fixedActive = fixedTimer && timerStarted(fixedTimer);
  client.printf("},\"audioReady\":%s,\"masterVolume\":%d,\"sounds\":[",
                variableActive && fixedActive ? "true" : "false", (int)masterVolume);
  bool first = true;
  if (variableActive)
  {
    const uint8_t state = engineState;
    printLiveSound(client, "Engine start", state == STARTING, first);
    printLiveSound(client, "Engine shutdown", state == STOPPING, first);
    if (state == RUNNING)
    {
#ifdef REV_SOUND
      const char *runningSound = "Engine idle / rev";
#else
      const char *runningSound = "Engine idle";
#endif
      const int8_t rpmDirection = liveEngineRpmDirection;
      if (rpmDirection > 0)
        runningSound = "Engine acceleration";
      else if (rpmDirection < 0)
        runningSound = "Engine deceleration";
#ifdef JAKE_BRAKE_SOUND
      const bool jake = engineJakeBraking || blowoffTrigger;
      printLiveSound(client, "Jake brake", jake, first);
      printLiveSound(client, runningSound, !jake, first);
#else
      printLiveSound(client, runningSound, true, first);
#endif
#ifdef RECORDED_ENGINE_TRANSITIONS
      const uint8_t transition = liveEngineTransition;
      printLiveSound(client, "Recorded acceleration", transition == 1, first);
      printLiveSound(client, "Recorded deceleration", transition == 2, first);
#endif
      printLiveSound(client, "Turbo", turboVolumePercentage && throttleDependentTurboVolume, first);
      printLiveSound(client, "Cooling fan", fanVolumePercentage && throttleDependentFanVolume
#ifdef GEARBOX_WHINING
                     && !neutralGear
#endif
                     , first);
      printLiveSound(client, "Supercharger", chargerVolumePercentage && throttleDependentChargerVolume, first);
#if defined EXCAVATOR_MODE || defined DUMP_BED || defined HOOK_LIFT || defined CRANE_MODE
      printLiveSound(client, "Hydraulic pump", hydraulicPumpVolumePercentage && hydraulicPumpVolume, first);
#endif
#ifdef STEAM_LOCOMOTIVE_MODE
      printLiveSound(client, "Track rattle", trackRattleVolumePercentage && trackRattleVolume, first);
#endif
    }
  }
  if (fixedActive)
  {
    printLiveSound(client, "Horn", hornTrigger || hornLatch, first);
#ifdef SIREN_STOP
    printLiveSound(client, "Siren", sirenTrigger, first);
#else
    printLiveSound(client, "Siren", sirenTrigger || sirenLatch, first);
#endif
    printLiveSound(client, "Sound 1", sound1trigger, first);
    printLiveSound(client, "Reversing beep", engineRunning && escInReverse, first);
#ifndef NO_INDICATOR_SOUND
    printLiveSound(client, "Indicator", indicatorSoundOn, first);
#endif
    printLiveSound(client, "Wastegate", wastegateTrigger, first);
    printLiveSound(client, "Air brake", airBrakeTrigger, first);
    printLiveSound(client, "Parking brake", parkingBrakeTrigger, first);
    printLiveSound(client, "Shifting", shiftingTrigger && engineRunning && !automatic && !doubleClutch, first);
    printLiveSound(client, "Diesel knock (periodic)", engineRunning && dieselKnockVolumePercentage && throttleDependentKnockVolume, first);
#if !defined EXCAVATOR_MODE && defined COUPLING_SOUND
    printLiveSound(client, "Coupling", couplingTrigger, first);
    printLiveSound(client, "Uncoupling", uncouplingTrigger, first);
#endif
#if defined EXCAVATOR_MODE || defined LOADER_MODE || defined CRANE_MODE || defined DUMP_BED || defined HOOK_LIFT
    printLiveSound(client, "Hydraulic flow", engineRunning && hydraulicFlowVolumePercentage && hydraulicFlowVolume, first);
    printLiveSound(client, "Track rattle", tracksAreRotating && trackRattleVolumePercentage && trackRattleVolume, first);
#ifdef TRACK_RATTLE_2
    printLiveSound(client, "Track rattle 2", trackRattle2Trigger, first);
#endif
    printLiveSound(client, "Bucket rattle", bucketRattleTrigger, first);
#endif
#ifdef TIRE_SQUEAL
    printLiveSound(client, "Tire squeal", tireSquealVolumePercentage && tireSquealVolume, first);
#endif
#ifdef BATTERY_PROTECTION
    printLiveSound(client, "Battery warning", outOfFuelMessageTrigger, first);
#endif
  }
  client.print("]}");
}

bool applyConfigValues(const String &data)
{
  const size_t maxSounds = 66;
  if (soundVolumeCount > maxSounds || data.length() > 2048)
    return false;
  uint32_t values[configFieldCount + maxSounds];
  size_t position = 0, index = 0;
#define CONFIG_READ_FIELD(field, minimum, maximum) \
  if (!readConfigValue(data, position, maximum, values[index]) || values[index] < minimum) return false; \
  ++index;
  CONFIG_FIELDS(CONFIG_READ_FIELD)
#undef CONFIG_READ_FIELD
  for (int i = 0; i < soundVolumeCount; ++i)
    if (!readConfigValue(data, position, 1000, values[index++]))
      return false;
  if (position != data.length() + 1)
    return false;
  index = 0;
  uint8_t previousNeopixelMode = neopixelMode;
#define CONFIG_APPLY_FIELD(field, minimum, maximum) field = values[index++];
  CONFIG_FIELDS(CONFIG_APPLY_FIELD)
#undef CONFIG_APPLY_FIELD
  for (int i = 0; i < soundVolumeCount; ++i)
    *soundVolumeTable[i].value = values[index++];
  if (neopixelMode != previousNeopixelMode)
    setupNeopixel();
  return true;
}

void sendFirmwareResponse(WiFiClient &client, const char *status, const String &message)
{
  Serial.println("Firmware update: " + message);
  client.println(String("HTTP/1.1 ") + status);
  client.println("Content-Type: text/plain; charset=utf-8");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.printf("Content-Length: %u\r\n", (unsigned)(message.length() + 2));
  client.println();
  client.println(message);
}

bool firmwareContentLength(const String &request, size_t &length)
{
  String lower = request;
  lower.toLowerCase();
  const String key = "\r\ncontent-length:";
  int start = lower.indexOf(key);
  if (start < 0 || lower.indexOf(key, start + key.length()) >= 0 ||
      lower.indexOf("\r\ntransfer-encoding:") >= 0)
    return false;
  start += key.length();
  int end = lower.indexOf("\r\n", start);
  if (end < 0)
    return false;
  String value = lower.substring(start, end);
  value.trim();
  if (!value.length())
    return false;
  length = 0;
  for (size_t i = 0; i < value.length(); ++i)
  {
    if (value[i] < '0' || value[i] > '9')
      return false;
    unsigned digit = value[i] - '0';
    if (length > (SIZE_MAX - digit) / 10)
      return false;
    length = length * 10 + digit;
  }
  return length > 0;
}

void handleFirmwareUpload(WiFiClient &client, const String &request)
{
  String lower = request;
  lower.toLowerCase();
  if (lower.indexOf("\r\nx-firmware-confirm: disconnected\r\n") < 0)
  {
    sendFirmwareResponse(client, "403 Forbidden", "Confirm motor power is disconnected before updating.");
    return;
  }

  size_t length;
  if (!firmwareContentLength(request, length))
  {
    sendFirmwareResponse(client, "400 Bad Request", "A valid firmware content length is required.");
    return;
  }
  if (length < 32)
  {
    sendFirmwareResponse(client, "400 Bad Request", "Firmware image is too small.");
    return;
  }
  const esp_partition_t *running = esp_ota_get_running_partition();
  const esp_partition_t *target = esp_ota_get_next_update_partition(nullptr);
  if (!running || !target || running->address == target->address ||
      (running->address < target->address + target->size &&
       target->address < running->address + running->size))
  {
    sendFirmwareResponse(client, "409 Conflict", "No separate OTA slot. Install the OTA partition table over USB first.");
    return;
  }
  if (length > target->size)
  {
    sendFirmwareResponse(client, "413 Payload Too Large", "Firmware is larger than the inactive OTA slot.");
    return;
  }

  // Sound playback interrupts access flash; pause them while writing it.
  bool variableWasRunning = variableTimer && timerStarted(variableTimer);
  bool fixedWasRunning = fixedTimer && timerStarted(fixedTimer);
  if (variableWasRunning) timerStop(variableTimer);
  if (fixedWasRunning) timerStop(fixedTimer);

  String error;
  if (!Update.begin(length, U_FLASH))
    error = String("Could not begin update: ") + Update.errorString();
  else
  {
    uint8_t buffer[1024];
    size_t received = 0;
    unsigned long started = millis(), lastData = started;
    while (received < length)
    {
      if (millis() - started > 300000)
      {
        error = "Firmware upload took too long.";
        break;
      }
      int available = client.available();
      if (available > 0)
      {
        size_t count = min((size_t)available, min(sizeof(buffer), length - received));
        int readCount = client.read(buffer, count);
        if (readCount <= 0)
        {
          error = "Failed to read firmware upload.";
          break;
        }
        lastData = millis();
        if (Update.write(buffer, readCount) != (size_t)readCount)
        {
          error = String("Firmware write failed: ") + Update.errorString();
          break;
        }
        received += readCount;
      }
      else if (!client.connected() || millis() - lastData > 15000)
      {
        error = "Firmware upload disconnected or timed out.";
        break;
      }
      else
        delay(1);
      rtc_wdt_feed();
    }

    if (!error.length() && !Update.end())
      error = String("Firmware verification failed: ") + Update.errorString();
    if (error.length() && Update.isRunning())
      Update.abort();
  }

  if (error.length())
  {
    if (variableWasRunning) timerStart(variableTimer);
    if (fixedWasRunning) timerStart(fixedTimer);
    sendFirmwareResponse(client, "400 Bad Request", error);
    return;
  }

  sendFirmwareResponse(client, "200 OK", "Firmware installed. Controller restarting.");
  delay(250);
  client.stop();
  delay(250);
  ESP.restart();
}

//
// =======================================================================================================
// WEB INTERFACE
// =======================================================================================================
//

void webInterface()
{

  static unsigned long currentTime = millis(); // Current time
  static unsigned long previousTime = 0;       // Previous time
  const long timeoutTime = 2000;               // Define timeout time in milliseconds (example: 2000ms = 2s)

  static bool Mode = false; // TODO

  if (true)
  { // Wifi on
    // if (WIFI_ON == 1) {     //Wifi on
    WiFiClient client = server.available(); // Listen for incoming clients

    if (client)
    { // If a new client connects,
      currentTime = millis();
      previousTime = currentTime;
      bool liveRequest = false;
      String currentLine = "";       // make a String to hold incoming data from the client
      while (client.connected() && currentTime - previousTime <= timeoutTime)
      { // loop while the client's connected
        currentTime = millis();
        if (client.available())
        {                         // if there's bytes to read from the client,
          char c = client.read(); // read a byte, then
          header += c;
          if (c == '\n')
          { // if the byte is a newline character
            // if the current line is blank, you got two newline characters in a row.
            // that's the end of the client HTTP request, so send a response:
            if (currentLine.length() == 0)
            {
              liveRequest = header.startsWith("GET /live.json ");
              if (!liveRequest)
              {
                Serial.println("New Client.");
                Serial.print(header);
              }
              // Check for save request
              if (header.startsWith("POST /firmware HTTP/"))
              {
                handleFirmwareUpload(client, header);
              }
              else if (header.startsWith("GET /config.json "))
              {
                sendConfigJson(client);
              }
              else if (liveRequest)
              {
                sendLiveValues(client);
              }
              else if (header.startsWith("GET /idle-timeouts?seconds="))
              {
                const int start = strlen("GET /idle-timeouts?seconds=");
                const int end = header.indexOf(' ', start);
                const String input = end >= start ? header.substring(start, end) : "";
                size_t position = 0;
                uint32_t engineSeconds, lightSeconds;
                const bool valid = end >= start &&
                                   readConfigValue(input, position, maxIdleTimeoutSeconds, engineSeconds) &&
                                   engineSeconds >= 1 &&
                                   readConfigValue(input, position, maxIdleTimeoutSeconds, lightSeconds) &&
                                   lightSeconds >= 1 && position == input.length() + 1;
                client.println(valid ? "HTTP/1.1 200 OK" : "HTTP/1.1 400 Bad Request");
                client.println("Content-Type: text/plain");
                client.println("Cache-Control: no-store");
                client.println("Connection: close");
                client.println();
                if (valid)
                {
                  idleShutdownSeconds = engineSeconds;
                  lightShutdownSeconds = lightSeconds;
                  Serial.printf("Idle shutdown timeouts: engine %u seconds, lights %u seconds\n",
                                (unsigned)engineSeconds, (unsigned)lightSeconds);
                  client.println("Idle shutdown timeouts applied.");
                }
                else
                  client.println("Both idle timeouts must be whole numbers from 1 to 3600 seconds.");
              }
              else if (header.startsWith("POST /config/apply?"))
              {
                int start = strlen("POST /config/apply?");
                int end = header.indexOf(' ', start);
                String lowerHeader = header;
                lowerHeader.toLowerCase();
                bool applied = lowerHeader.indexOf("\r\nx-config-import: 1\r\n") >= 0 &&
                               end >= start && applyConfigValues(header.substring(start, end));
                client.println(applied ? "HTTP/1.1 200 OK" : "HTTP/1.1 400 Bad Request");
                client.println("Content-Type: text/plain");
                client.println("Cache-Control: no-store");
                client.println("Connection: close");
                client.println();
                client.println(applied ? "Configuration applied" : "Invalid configuration");
                Serial.println(applied ? "Configuration applied from file." : "Invalid configuration rejected.");
              }
              else if (header.indexOf("GET /save/on") >= 0)
              {
                // Send redirect response
                client.println("HTTP/1.1 302 Found");
                client.println("Location: /");
                client.println("Connection: close");
                client.println();
                eepromWrite();
                delay(1000);
                ESP.restart();
              }
              else
              {
                // HTTP headers always start with a response code (e.g. HTTP/1.1 200 OK)
                // and a content-type so the client knows what's coming, then a blank line:
                client.println("HTTP/1.1 200 OK");
                client.println("Content-type:text/html");
                client.println("Connection: close");
                client.println();

              // Display the HTML web page
              client.println("<!DOCTYPE html><html>");
              client.println("<head><meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">");
              client.println("<link rel=\"icon\" href=\"data:,\">");
              client.println("<title>Sound & Light Controller</title>");

#if defined USE_CSS
              // CSS styles for buttons

#if defined MODERN_CSS // The modern CSS with scaling for better adaption between different devices
              // Dark glass style, taken from web-setup/index.html
              client.println("<style>*{box-sizing:border-box}");
              client.println("html{min-height:100%;background:#000}");
              client.println("body{margin:0 auto;max-width:720px;padding:24px 16px 48px;text-align:center;color:#fff;font-family:-apple-system,BlinkMacSystemFont,Helvetica,Arial,sans-serif;-webkit-font-smoothing:antialiased;");
              client.println("background:radial-gradient(circle at 10% 15%,rgba(255,45,120,.45),rgba(255,45,120,0) 50%),radial-gradient(circle at 90% 40%,rgba(91,60,255,.45),rgba(91,60,255,0) 55%),radial-gradient(circle at 40% 100%,rgba(0,194,255,.4),rgba(0,194,255,0) 50%) fixed #000;}");
              // Text
              client.println("h1{font-size:clamp(1.5rem,2.5vw,2rem);font-weight:800;letter-spacing:-.01em;margin:16px 0}");
              client.println("h2{font-size:13px;font-weight:700;letter-spacing:.12em;text-transform:uppercase;color:rgba(255,255,255,.55)}");
              client.println("p,label{font-size:clamp(1rem,1.5vw,1.2rem);line-height:1.55;color:rgba(255,255,255,.85)}");
              client.println("a{color:#fff;cursor:pointer;text-decoration-color:rgba(255,255,255,.4);text-underline-offset:3px}");
              client.println("hr{border:0;border-top:1px solid rgba(255,255,255,.1);margin:18px 0}");
              // Two columns for checkboxes
              client.println(".multiColumn{display:inline-block;width:49%;text-align:left;vertical-align:top}");
              // Checkbox
              client.println("input[type=checkbox]{cursor:pointer;zoom:1.5;accent-color:#fff}");
              // Slider
              client.println(".slider{-webkit-appearance:none;appearance:none;width:95%;height:28px;background:transparent;cursor:pointer;margin:5px}");
              client.println(".slider::-webkit-slider-runnable-track{height:6px;border-radius:999px;background:rgba(255,255,255,.14)}");
              client.println(".slider::-webkit-slider-thumb{-webkit-appearance:none;width:22px;height:22px;margin-top:-8px;border-radius:50%;background:#fff;box-shadow:0 1px 6px rgba(0,0,0,.5)}");
              client.println(".slider::-moz-range-track{height:6px;border-radius:999px;background:rgba(255,255,255,.14)}");
              client.println(".slider::-moz-range-thumb{width:22px;height:22px;border:0;border-radius:50%;background:#fff}");
              client.println(".sliderServo1::-webkit-slider-thumb{background:#ff7a9f}");
              client.println(".sliderServo2::-webkit-slider-thumb{background:#7ac8ff}");
              client.println(".sliderServo3::-webkit-slider-thumb{background:#ffb47a}");
              client.println(".sliderLed::-webkit-slider-thumb{background:#ffe97a}");
              // Collapsible
              client.println(".collapsible{background:rgba(20,20,28,.55);color:#fff;cursor:pointer;padding:12px;width:100%;border:1px solid rgba(255,255,255,.14);border-radius:14px;text-align:center;outline:none;font-size:clamp(1rem,1.5vw,1.2rem);font-weight:700;-webkit-backdrop-filter:blur(16px);backdrop-filter:blur(16px)}");
              client.println(".active,.collapsible:hover{background:rgba(255,255,255,.18)}");
              client.println(".content{display:none;margin-top:10px;padding:8px 14px;border-radius:20px;background:rgba(20,20,28,.55);border:1px solid rgba(255,255,255,.1);-webkit-backdrop-filter:blur(20px);backdrop-filter:blur(20px)}");
              // Textbox
              client.println(".textbox{border:1px solid rgba(255,255,255,.2);background:rgba(0,0,0,.35);color:#fff;font-size:clamp(1rem,2vw,1.4rem);padding:8px 12px;text-align:center;border-radius:12px}");
              // Buttons
              client.println(".buttonGreen{background:#3ddc84;color:#000}");
              client.println(".buttonRed{background:#ff3b5c;color:#fff}");
              client.println(".buttonGrey{background:rgba(255,255,255,.12);color:#fff}");
              client.println(".button{cursor:pointer;border:1px solid rgba(255,255,255,.16);padding:10px 14px;margin:8px 0;font-size:clamp(1rem,2vw,1.4rem);font-weight:600;font-family:inherit;width:95%;border-radius:999px;color:#fff;background:rgba(255,255,255,.12)}");
              client.println(".button:hover{filter:brightness(1.2)}");
              client.println("select.button option{color:#000}");

              client.println("</style></head>");

#else // Old CSS with green background
              client.println("<style>html { font-family: Helvetica; display: inline-block; margin: 0px auto; text-align: center; background-color: rgb(60, 161, 120);}");
              client.println(".button { border: yes; color: white; padding: 10px 40px; width: 95%;");
              client.println("text-decoration: none; font-size: 16px; margin: 2px; cursor: pointer;}");
              client.println(".slider { -webkit-appearance: none; width: 95%; height: 25px; background: #d3d3d3; outline: none; opacity: 0.7; -webkit-transition: .2s; transition: opacity .2s; }");
              client.println(".buttonGreen {background-color: #4CAF50;}");
              client.println(".buttonRed {background-color: #ff0000;}");
              client.println(".buttonGrey {background-color: #7A7A7A;}");
              client.println(".textbox {font-size: 16px; text-align: center;}");
              client.println("</style></head>");
#endif
#endif

              client.println("</head>");

              client.println("<body onload=\"readDefaults()\">");

              client.println("<h1>Sound & Light Controller</h1>"); // Website title
              client.printf("<p>Selected vehicle: %s</p>\n", VEHICLE_NAME);
              client.printf("<p>Software version: %s\n", codeVersion);
              client.printf("<p style=\"color:red;\"><b>Don't change settings while driving!</b></p>");

              client.println("<hr>");
              client.println("<button type=\"button\" class=\"collapsible\">Live values</button>");
              client.println("<div class=\"content\" id=\"liveValues\" style=\"display:none\">");
              client.println("<p id=\"liveStatus\" role=\"status\">Open this section to start monitoring.</p>");
              client.println("<p>Inputs are logical channels after remote mapping, before calibration (microseconds). Last readings may be stale if the receiver loses signal.</p>");
              client.println("<p id=\"liveFailsafe\"></p><div id=\"liveChannels\"></div>");
              client.println("<h2>Dashboard preview</h2><p>Calculated gauge targets, not physical measurements. Needles and the startup animation may differ temporarily. Display connection is not detected.</p>");
              client.println("<div id=\"liveDashboard\"></div>");
              client.println("<h2>Light outputs</h2><p>On/off reflects the commanded output, not whether an LED is connected. Flashing lights may be missed between updates.</p>");
              client.println("<div id=\"liveLights\"></div>");
              client.println("<h2>Active sound sources</h2><p>Multiple sources may play together. Sources can be muted; short effects may be missed between updates.</p>");
              client.println("<p id=\"liveSounds\">Waiting for data.</p>");
              client.println("</div>");
              client.println(R"LIVE(<script>
              (function() {
                const panel = document.getElementById('liveValues');
                const status = document.getElementById('liveStatus');
                const channels = document.getElementById('liveChannels');
                const dashboard = document.getElementById('liveDashboard');
                const lights = document.getElementById('liveLights');
                const failsafe = document.getElementById('liveFailsafe');
                const sounds = document.getElementById('liveSounds');
                function clearValues() {
                  channels.textContent = ''; dashboard.textContent = ''; lights.textContent = '';
                  failsafe.textContent = ''; sounds.textContent = 'Unavailable';
                }
                function rows(container, values) {
                  container.textContent = '';
                  const table = document.createElement('table');
                  table.style.cssText = 'width:100%;text-align:left';
                  values.forEach(function(value) {
                    const row = table.insertRow();
                    row.insertCell().textContent = value[0];
                    row.insertCell().textContent = value[1];
                  });
                  container.appendChild(table);
                }
                async function poll() {
                  const upload = document.getElementById('firmwareUpload');
                  if (panel.style.display !== 'block' || document.hidden || (upload && upload.disabled)) {
                    clearValues();
                    status.textContent = 'Monitoring paused.';
                    setTimeout(poll, 1000);
                    return;
                  }
                  const controller = new AbortController();
                  const timeout = setTimeout(function() { controller.abort(); }, 3000);
                  try {
                    const response = await fetch('/live.json', {cache:'no-store', signal:controller.signal});
                    if (!response.ok) throw new Error('HTTP ' + response.status);
                    const data = await response.json();
                    rows(channels, data.channels.map(function(value, index) {
                      return ['CH ' + (index + 1), value === null ? 'Unavailable' : value + ' µs'];
                    }));
                    const d = data.dashboard;
                    const onOff = function(value) { return value ? 'On' : 'Off'; };
                    const gauge = function(value, suffix) { return value === null ? 'Unavailable' : value + suffix; };
                    rows(dashboard, [
                      ['Display support', d.enabled ? 'Enabled in firmware' : 'Disabled in firmware (preview)'],
                      ['RPM gauge', gauge(d.rpm, ' / 500')],
                      ['Speed gauge', gauge(d.speed, ' (simulated scale)')],
                      ['Gear', d.gear === -3 ? 'FWD' : (d.gear === -4 ? 'REV' : (d.gear === -1 ? 'R' : (d.gear === 0 ? 'N' : (d.gear > 0 && d.gear < 10 ? d.gear : 'Blank'))))],
                      ['Fuel gauge (' + d.fuelSource + ')', gauge(d.fuel, '%')],
                      ['AdBlue gauge (simulated)', gauge(d.adblue, '%')],
                      ['Battery voltage', gauge(d.voltage, ' V')],
                      ['Left indicator', onOff(d.leftIndicator)],
                      ['Roof-light indicator', d.roofLightIndicator === null ? 'Unavailable' : onOff(d.roofLightIndicator)],
                      ['Right indicator', onOff(d.rightIndicator)],
                      ['Low beam', onOff(d.lowBeam)],
                      ['High beam', onOff(d.highBeam)],
                      ['Fog light', onOff(d.fogLight)]
                    ]);
                    rows(lights, Object.entries(data.lights).map(function(entry) {
                      return [entry[0], entry[1] === null ? 'Unavailable' : (entry[1] ? 'On' : 'Off')];
                    }));
                    failsafe.textContent = data.failsafe ? 'Failsafe reported' : 'No failsafe reported';
                    sounds.textContent = (data.audioReady ? '' : 'Audio not fully running. ') +
                      (data.sounds.length ? data.sounds.join(', ') : 'None') +
                      ' (master volume: ' + data.masterVolume + '%)';
                    status.textContent = 'Live; refreshed approximately once per second.';
                  } catch (error) {
                    clearValues();
                    status.textContent = 'Live values unavailable: ' + error.message;
                  } finally {
                    clearTimeout(timeout);
                    setTimeout(poll, 1000);
                  }
                }
                poll();
              })();
              </script>)LIVE");

#if defined BATTERY_PROTECTION
              client.println("<hr>"); // Horizontal line ===================================================================================================================================================
              client.printf("<p>Battery voltage: %.2f V\n", batteryVolts());
              if (numberOfCells > 1)
              {
                client.printf("<p>Number of cells: %i (%iS battery)\n", numberOfCells, numberOfCells);
              }
              else
              {
                client.printf("<p style=\"color:red;\">Battery error!\n");
              }
              client.printf("<p>Battery cutoff voltage: %.2f V\n", batteryCutoffvoltage);
#endif

              client.println("<hr>"); // WiFi settings ===================================================================================================================================================
              client.println("<button type=\"button\" class=\"collapsible\">WiFi settings</button>");
              client.println("<div class=\"content\">");

              // Set1 (ssid) ----------------------------------
              valueString = ssid;              // Read current value
              client.println("<p>SSID: <br>"); // Display current value

              client.println("<input type=\"text\" id=\"Setting1Input\" size=\"31\" maxlength=\"31\" class=\"textbox\" oninput=\"Setting1change(this.value)\" value=\"" + valueString + "\" /></p>"); // Set new value
              client.println("<script> function Setting1change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Set1=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Set1=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                Serial.println(valueString);
                ssid = valueString;
              }

              // Set2 (password) ----------------------------------
              valueString = password;                                // Read current value
              client.println("<p>Password (min. length = 8): <br>"); // Display current value

              client.println("<input type=\"text\" id=\"Setting2Input\" size=\"31\" maxlength=\"31\" class=\"textbox\" oninput=\"Setting2change(this.value)\" value=\"" + valueString + "\" /></p>"); // Set new value
              client.println("<script> function Setting2change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Set2=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Set2=") >= 0)
              {
                pos1 = header.indexOf('='); // Start pos
                pos2 = header.indexOf('&'); // End pos
                valueString = header.substring(pos1 + 1, pos2);
                password = valueString;
              }
              client.println("</div>");

              client.println("<hr>"); // Wireless trailer settings ===================================================================================================================================================
              client.println("<button type=\"button\" class=\"collapsible\">Wireless trailer settings</button>");
              client.println("<div class=\"content\">");
              // Trailer 1 ********************************************************************************************************
              if (useTrailer1 == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr1\" checked onclick=\"CheckboxTr1Change(this.checked)\"> use trailer 1: </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr1\" unchecked onclick=\"CheckboxTr1Change(this.checked)\"> use trailer 1: </input></p>");
              }
              client.println("<script> function CheckboxTr1Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr1=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr1=true") >= 0)
              {
                useTrailer1 = true;
                Serial.println("Trailer 1 enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr1=false") >= 0)
              {
                useTrailer1 = false;
                Serial.println("Trailer 1 disabled");
              }

              // MAC0 ----------------------------------
              valueString = String(broadcastAddress1[0], HEX); // Read current value
              // client.println("<p>Custom MAC: "); // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr1Mac0change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr1Mac0change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr1Mac0Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr1Mac0Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                // Serial.println(pos1);
                // Serial.println(pos2);
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress1[0] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC1 ----------------------------------
              valueString = String(broadcastAddress1[1], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr1Mac1change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr1Mac1change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr1Mac1Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr1Mac1Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress1[1] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC2 ----------------------------------
              valueString = String(broadcastAddress1[2], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr1Mac2change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr1Mac2change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr1Mac2Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr1Mac2Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress1[2] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC3 ----------------------------------
              valueString = String(broadcastAddress1[3], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr1Mac3change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr1Mac3change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr1Mac3Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr1Mac3Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress1[3] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC4 ----------------------------------
              valueString = String(broadcastAddress1[4], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr1Mac4change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr1Mac4change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr1Mac4Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr1Mac4Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress1[4] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC5 ----------------------------------
              valueString = String(broadcastAddress1[5], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr1Mac5change(this.value)\" value=\"" + valueString + "\" /></p>"); // Set new value
              client.println("<script> function Tr1Mac5change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr1Mac5Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr1Mac5Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress1[5] = strtol(valueString.c_str(), NULL, 16);
              }

              // Trailer 2 ********************************************************************************************************
              // use trailer ----------------------------------
              if (useTrailer2 == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr2\" checked onclick=\"CheckboxTr2Change(this.checked)\"> use trailer 2: </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr2\" unchecked onclick=\"CheckboxTr2Change(this.checked)\"> use trailer 2: </input></p>");
              }
              client.println("<script> function CheckboxTr2Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr2=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr2=true") >= 0)
              {
                useTrailer2 = true;
                Serial.println("Trailer 2 enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr2=false") >= 0)
              {
                useTrailer2 = false;
                Serial.println("Trailer 2 disabled");
              }

              // MAC0 ----------------------------------
              valueString = String(broadcastAddress2[0], HEX); // Read current value
              // client.println("<p>Custom MAC: "); // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr2Mac0change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr2Mac0change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr2Mac0Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr2Mac0Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress2[0] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC1 ----------------------------------
              valueString = String(broadcastAddress2[1], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr2Mac1change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr2Mac1change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr2Mac1Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr2Mac1Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress2[1] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC2 ----------------------------------
              valueString = String(broadcastAddress2[2], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr2Mac2change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr2Mac2change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr2Mac2Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr2Mac2Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress2[2] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC3 ----------------------------------
              valueString = String(broadcastAddress2[3], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr2Mac3change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr2Mac3change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr2Mac3Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr2Mac3Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress2[3] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC4 ----------------------------------
              valueString = String(broadcastAddress2[4], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr2Mac4change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr2Mac4change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr2Mac4Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr2Mac4Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress2[4] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC5 ----------------------------------
              valueString = String(broadcastAddress2[5], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr2Mac5change(this.value)\" value=\"" + valueString + "\" /></p>"); // Set new value
              client.println("<script> function Tr2Mac5change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr2Mac5Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr2Mac5Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress2[5] = strtol(valueString.c_str(), NULL, 16);
              }

              // Trailer 3 ********************************************************************************************************
              // use trailer ----------------------------------
              if (useTrailer3 == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr3\" checked onclick=\"CheckboxTr3Change(this.checked)\"> use trailer 3: </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr3\" unchecked onclick=\"CheckboxTr3Change(this.checked)\"> use trailer 3: </input></p>");
              }

              client.println("<script> function CheckboxTr3Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr3=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr3=true") >= 0)
              {
                useTrailer3 = true;
                Serial.println("Trailer 3 enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr3=false") >= 0)
              {
                useTrailer3 = false;
                Serial.println("Trailer 3 disabled");
              }

              // MAC0 ----------------------------------
              valueString = String(broadcastAddress3[0], HEX); // Read current value
              // client.println("<p>Custom MAC: "); // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr3Mac0change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr3Mac0change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr3Mac0Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr3Mac0Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress3[0] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC1 ----------------------------------
              valueString = String(broadcastAddress3[1], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr3Mac1change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr3Mac1change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr3Mac1Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr3Mac1Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress3[1] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC2 ----------------------------------
              valueString = String(broadcastAddress3[2], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr3Mac2change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr3Mac2change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr3Mac2Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr3Mac2Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress3[2] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC3 ----------------------------------
              valueString = String(broadcastAddress3[3], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr3Mac3change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr3Mac3change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr3Mac3Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr3Mac3Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress3[3] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC4 ----------------------------------
              valueString = String(broadcastAddress3[4], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr3Mac4change(this.value)\" value=\"" + valueString + "\" />"); // Set new value (no </p> = no new line)
              client.println("<script> function Tr3Mac4change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr3Mac4Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr3Mac4Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress3[4] = strtol(valueString.c_str(), NULL, 16);
              }

              // MAC5 ----------------------------------
              valueString = String(broadcastAddress3[5], HEX); // Read current value
              client.println(":");                             // Display title

              client.println("<input type=\"text\" style=\"text-transform: uppercase\" size=\"2\" maxlength=\"2\" class=\"textbox\" oninput=\"Tr3Mac5change(this.value)\" value=\"" + valueString + "\" /></p>"); // Set new value
              client.println("<script> function Tr3Mac5change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Tr3Mac5Set=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Tr3Mac5Set=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                broadcastAddress3[5] = strtol(valueString.c_str(), NULL, 16);
              }

              client.printf("<p>Use HEX values (0-9, A-F) only, always starting with FE");

              client.println("</div>");

              client.println("<hr>"); // ESC settings ===================================================================================================================================================
              client.println("<button type=\"button\" class=\"collapsible\">ESC settings</button>");
              client.println("<div class=\"content\">");
              client.printf("<p style=\"color:red;\"><b>Lift traction wheels off the ground while adjusting!</b></p>");

              // Slider1 (ESC pulse span) ----------------------------------
              valueString = String(escPulseSpan, DEC);
              client.println("<p>ESC pulse span (vehicle top speed, 500 = fastest, 1200 = slowest): <span id=\"textSlider1Value\">" + valueString + "</span><br>"); // Label
              client.println("<input type=\"range\" min=\"500\" max=\"1200\" step=\"50\" class=\"slider\" id=\"Slider1Input\" onchange=\"Slider1Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider1Change(pos) { ");
              client.println("var slider1Value = document.getElementById(\"Slider1Input\").value;");
              client.println("document.getElementById(\"textSlider1Value\").innerHTML = slider1Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider1=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider1=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                escPulseSpan = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("escPulseSpan = " + String(escPulseSpan));
              }

              // Slider2 (ESC takeoff punch) ----------------------------------
              valueString = String(escTakeoffPunch, DEC);
              client.println("<p>ESC takeoff punch (additional motor force around neutral): <span id=\"textSlider2Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"150\" step=\"5\" class=\"slider\" id=\"Slider2Input\" onchange=\"Slider2Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider2Change(pos) { ");
              client.println("var slider2Value = document.getElementById(\"Slider2Input\").value;");
              client.println("document.getElementById(\"textSlider2Value\").innerHTML = slider2Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider2=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider2=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                escTakeoffPunch = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("escTakeoffPunch = " + String(escTakeoffPunch));
              }

              // Slider3 (ESC reverse plus) ----------------------------------
              valueString = String(escReversePlus, DEC);
              client.println("<p>ESC reverse plus (additional reverse speed / trim, power-cycle ESC!): <span id=\"textSlider3Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"220\" step=\"5\" class=\"slider\" id=\"Slider3Input\" onchange=\"Slider3Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider3Change(pos) { ");
              client.println("var slider3Value = document.getElementById(\"Slider3Input\").value;");
              client.println("document.getElementById(\"textSlider3Value\").innerHTML = slider3Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider3=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider3=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                escReversePlus = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("escReversePlus = " + String(escReversePlus));
              }

              // Slider4 (Crawler mode ESC ramp time) ----------------------------------
              valueString = String(crawlerEscRampTime, DEC);
              client.println("<p>Crawler mode ESC ramp time: <span id=\"textslider4Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"20\" step=\"2\" class=\"slider\" id=\"Slider4Input\" onchange=\"Slider4Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider4Change(pos) { ");
              client.println("var slider4Value = document.getElementById(\"Slider4Input\").value;");
              client.println("document.getElementById(\"textslider4Value\").innerHTML = slider4Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider4=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider4=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                crawlerEscRampTime = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("crawlerEscRampTime = " + String(crawlerEscRampTime));
              }

              // Slider5 (ESC global acceleration %) ----------------------------------
              valueString = String(globalAccelerationPercentage, DEC);
              client.println("<p>ESC global acceleration % (experimental): <span id=\"textslider5Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"100\" max=\"200\" step=\"10\" class=\"slider\" id=\"Slider5Input\" onchange=\"Slider5Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider5Change(pos) { ");
              client.println("var slider5Value = document.getElementById(\"Slider5Input\").value;");
              client.println("document.getElementById(\"textslider5Value\").innerHTML = slider5Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider5=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider5=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                globalAccelerationPercentage = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("globalAccelerationPercentage = " + String(globalAccelerationPercentage));
              }

              // RZ7886 ESC only options:
#if defined RZ7886_DRIVER_MODE
              // Slider6 (RZ7886 ESC brake margin) ----------------------------------
              valueString = String(brakeMargin, DEC);
              client.println("<p>RZ7886 ESC brake margin (experimental): <span id=\"textslider6Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"20\" step=\"2\" class=\"slider\" id=\"Slider6Input\" onchange=\"Slider6Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider6Change(pos) { ");
              client.println("var slider6Value = document.getElementById(\"Slider6Input\").value;");
              client.println("document.getElementById(\"textslider6Value\").innerHTML = slider6Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider6=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider6=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                brakeMargin = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("brakeMargin = " + String(brakeMargin));
              }

              // Slider7 (RZ7886 ESC frequency) ----------------------------------
              valueString = String(RZ7886_FREQUENCY, DEC);
              client.println("<p>RZ7886 ESC frequency (frequencies > 500 may overheat driver!): <span id=\"textslider7Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"200\" max=\"1000\" step=\"50\" class=\"slider\" id=\"Slider7Input\" onchange=\"Slider7Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider7Change(pos) { ");
              client.println("var slider7Value = document.getElementById(\"Slider7Input\").value;");
              client.println("document.getElementById(\"textslider7Value\").innerHTML = slider7Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider7=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider7=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                RZ7886_FREQUENCY = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("RZ7886_FREQUENCY = " + String(RZ7886_FREQUENCY));
              }

              // Slider8 (RZ7886 ESC dragbrake duty %) ----------------------------------
              valueString = String(RZ7886_DRAGBRAKE_DUTY, DEC);
              client.println("<p>RZ7886 ESC dragbrake % (more = stronger brake): <span id=\"textslider8Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"100\" step=\"5\" class=\"slider\" id=\"Slider8Input\" onchange=\"Slider8Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider8Change(pos) { ");
              client.println("var slider8Value = document.getElementById(\"Slider8Input\").value;");
              client.println("document.getElementById(\"textslider8Value\").innerHTML = slider8Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider8=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider8=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                RZ7886_DRAGBRAKE_DUTY = (valueString.toInt());
                setupMcpwmESC();
                Serial.println("RZ7886_DRAGBRAKE_DUTY = " + String(RZ7886_DRAGBRAKE_DUTY));
              }
#endif
              client.println("</div>");

              client.println("<hr>"); // Servo settings ===================================================================================================================================================
              client.println("<button type=\"button\" class=\"collapsible\">Servo settings</button>");
              client.println("<div class=\"content\">");

              // Slider11 (Steering position left) ----------------------------------
              valueString = String(CH1L, DEC);
              client.println("<p>Steering position left: <span id=\"textslider11Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"800\" max=\"2200\" step=\"10\" class=\"slider sliderServo1\" id=\"Slider11Input\" onchange=\"Slider11Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider11Change(pos) { ");
              client.println("var slider11Value = document.getElementById(\"Slider11Input\").value;");
              client.println("document.getElementById(\"textslider11Value\").innerHTML = slider11Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider11=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider11=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH1L = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH1L = " + String(CH1L));
              }

              // Slider12 (Steering position center) ----------------------------------
              valueString = String(CH1C, DEC);
              client.println("<p>Steering position center: <span id=\"textslider12Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"1300\" max=\"1700\" step=\"5\" class=\"slider sliderServo1\" id=\"Slider12Input\" onchange=\"Slider12Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider12Change(pos) { ");
              client.println("var slider12Value = document.getElementById(\"Slider12Input\").value;");
              client.println("document.getElementById(\"textslider12Value\").innerHTML = slider12Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider12=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider12=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH1C = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH1C = " + String(CH1C));
              }

              // Slider13 (Steering position right) ----------------------------------
              valueString = String(CH1R, DEC);
              client.println("<p>Steering position right: <span id=\"textslider13Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"800\" max=\"2200\" step=\"10\" class=\"slider sliderServo1\" id=\"Slider13Input\" onchange=\"Slider13Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider13Change(pos) { ");
              client.println("var slider13Value = document.getElementById(\"Slider13Input\").value;");
              client.println("document.getElementById(\"textslider13Value\").innerHTML = slider13Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider13=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider13=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH1R = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH1R = " + String(CH1R));
              }

              // Slider14 (Transmission position left) ----------------------------------
              valueString = String(CH2L, DEC);
              client.println("<p>Transmission position left (1st gear): <span id=\"textslider14Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"800\" max=\"2200\" step=\"10\" class=\"slider sliderServo2\" id=\"Slider14Input\" onchange=\"Slider14Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider14Change(pos) { ");
              client.println("var slider14Value = document.getElementById(\"Slider14Input\").value;");
              client.println("document.getElementById(\"textslider14Value\").innerHTML = slider14Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider14=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider14=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH2L = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH2L = " + String(CH2L));
              }

              // Slider15 (Transmission position center) ----------------------------------
              valueString = String(CH2C, DEC);
              client.println("<p>Transmission position center (2nd gear): <span id=\"textslider15Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"800\" max=\"2200\" step=\"10\" class=\"slider sliderServo2\" id=\"Slider15Input\" onchange=\"Slider15Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider15Change(pos) { ");
              client.println("var slider15Value = document.getElementById(\"Slider15Input\").value;");
              client.println("document.getElementById(\"textslider15Value\").innerHTML = slider15Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider15=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider15=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH2C = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH2C = " + String(CH2C));
              }

              // Slider16 (Transmission position right) ----------------------------------
              valueString = String(CH2R, DEC);
              client.println("<p>Transmission position right (3rd gear): <span id=\"textslider16Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"800\" max=\"2200\" step=\"10\" class=\"slider sliderServo2\" id=\"Slider16Input\" onchange=\"Slider16Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider16Change(pos) { ");
              client.println("var slider16Value = document.getElementById(\"Slider16Input\").value;");
              client.println("document.getElementById(\"textslider16Value\").innerHTML = slider16Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider16=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider16=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH2R = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH2R = " + String(CH2R));
              }

              // Slider17 (coupler position left) ----------------------------------
              valueString = String(CH4L, DEC);
              client.println("<p>coupler position left (locked): <span id=\"textslider17Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"1000\" max=\"2000\" step=\"10\" class=\"slider sliderServo3\" id=\"Slider17Input\" onchange=\"Slider17Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider17Change(pos) { ");
              client.println("var slider17Value = document.getElementById(\"Slider17Input\").value;");
              client.println("document.getElementById(\"textslider17Value\").innerHTML = slider17Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider17=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider17=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH4L = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH4L = " + String(CH4L));
              }

              // Slider18 (coupler position right) ----------------------------------
              valueString = String(CH4R, DEC);
              client.println("<p>coupler position right (unlocked): <span id=\"textslider18Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"1000\" max=\"2000\" step=\"10\" class=\"slider sliderServo3\" id=\"Slider18Input\" onchange=\"Slider18Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider18Change(pos) { ");
              client.println("var slider18Value = document.getElementById(\"Slider18Input\").value;");
              client.println("document.getElementById(\"textslider18Value\").innerHTML = slider18Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider18=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider18=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                CH4R = (valueString.toInt());
                setupMcpwm();
                Serial.println("CH4R = " + String(CH4R));
              }
              client.println("</div>");

              client.println("<hr>"); // Light settings ===================================================================================================================================================
              client.println("<button type=\"button\" class=\"collapsible\">Light settings</button>");
              client.println("<div class=\"content\">");

              client.printf("<p><label for=\"idleShutdownSeconds\">Engine idle shutdown timeout (seconds, 1-3600):</label><br><input type=\"number\" id=\"idleShutdownSeconds\" class=\"textbox\" min=\"1\" max=\"3600\" step=\"1\" value=\"%u\"></p>", (unsigned)idleShutdownSeconds);
              client.printf("<p><label for=\"lightShutdownSeconds\">Light idle shutdown timeout (seconds, 1-3600):</label><br><input type=\"number\" id=\"lightShutdownSeconds\" class=\"textbox\" min=\"1\" max=\"3600\" step=\"1\" value=\"%u\"><br><button type=\"button\" class=\"button\" id=\"applyIdleShutdown\">Apply timeouts</button></p>", (unsigned)lightShutdownSeconds);
#if !defined AUTO_ENGINE_ON_OFF
              client.println("<p>Automatic engine shutdown is disabled in this remote profile.</p>");
#endif
              client.println("<p id=\"idleShutdownStatus\" role=\"status\" aria-live=\"polite\">Save settings &amp; restart to keep changes.</p>");
#if !defined AUTO_LIGHTS
              client.println("<p>Automatic lights are disabled in this remote profile.</p>");
#endif
              client.println(R"IDLE(<script>
              document.getElementById('applyIdleShutdown').addEventListener('click', async function() {
                const status = document.getElementById('idleShutdownStatus');
                const engine = document.getElementById('idleShutdownSeconds').valueAsNumber;
                const lights = document.getElementById('lightShutdownSeconds').valueAsNumber;
                if (![engine, lights].every(value => Number.isInteger(value) && value >= 1 && value <= 3600)) {
                  status.textContent = 'Enter whole numbers from 1 to 3600 seconds for both timeouts.';
                  return;
                }
                this.disabled = true;
                try {
                  const response = await fetch('/idle-timeouts?seconds=' + engine + ',' + lights, {cache:'no-store'});
                  if (!response.ok) throw new Error(await response.text());
                  status.textContent = 'Applied. Save settings & restart to keep this value.';
                } catch (error) {
                  status.textContent = 'Could not apply timeout: ' + error.message;
                } finally {
                  this.disabled = false;
                }
              });
              </script>)IDLE");

              // Checkbox21 (Flickering while cranking) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (flickeringWileCranking == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr21\" checked onclick=\"CheckboxTr21Change(this.checked)\"> Flickering while cranking </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr21\" unchecked onclick=\"CheckboxTr21Change(this.checked)\"> Flickering while cranking </input></p>");
              }
              client.println("<script> function CheckboxTr21Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr21=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr21=true") >= 0)
              {
                flickeringWileCranking = true;
                Serial.println("Flickering while cranking enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr21=false") >= 0)
              {
                flickeringWileCranking = false;
                Serial.println("Flickering while cranking disabled");
              }
              client.println("</div>");

              // Checkbox22 (Xenon simulation) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (xenonLights == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr22\" checked onclick=\"CheckboxTr22Change(this.checked)\"> Xenon simulation </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr22\" unchecked onclick=\"CheckboxTr22Change(this.checked)\"> Xenon simulation </input></p>");
              }
              client.println("<script> function CheckboxTr22Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr22=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr22=true") >= 0)
              {
                xenonLights = true;
                Serial.println("Xenon simulation enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr22=false") >= 0)
              {
                xenonLights = false;
                Serial.println("Xenon simulation disabled");
              }
              client.println("</div>");
              // Checkbox23 (Swap L & R indicators) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (swap_L_R_indicators == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr23\" checked onclick=\"CheckboxTr23Change(this.checked)\"> Swap L & R indicators </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr23\" unchecked onclick=\"CheckboxTr23Change(this.checked)\"> Swap L & R indicators </input></p>");
              }
              client.println("<script> function CheckboxTr23Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr23=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr23=true") >= 0)
              {
                swap_L_R_indicators = true;
                Serial.println("Swap L & R indicators enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr23=false") >= 0)
              {
                swap_L_R_indicators = false;
                Serial.println("Swap L & R indicators disabled");
              }
              client.println("</div>");

              // Checkbox24 (Indicators as sidemarkers) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (indicatorsAsSidemarkers == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr24\" checked onclick=\"CheckboxTr24Change(this.checked)\"> Indicators as sidemarkers </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr24\" unchecked onclick=\"CheckboxTr24Change(this.checked)\"> Indicators as sidemarkers </input></p>");
              }
              client.println("<script> function CheckboxTr24Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr24=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr24=true") >= 0)
              {
                indicatorsAsSidemarkers = true;
                Serial.println("Indicators as sidemarkers enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr24=false") >= 0)
              {
                indicatorsAsSidemarkers = false;
                Serial.println("Indicators as sidemarkers disabled");
              }
              client.println("</div>");

              // Checkbox28 (LED indicators) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (ledIndicators == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr28\" checked onclick=\"Checkboxtr28Change(this.checked)\"> LED indicators </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr28\" unchecked onclick=\"Checkboxtr28Change(this.checked)\"> LED indicators </input></p>");
              }
              client.println("<script> function Checkboxtr28Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Checkboxtr28=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Checkboxtr28=true") >= 0)
              {
                ledIndicators = true;
                Serial.println("LED indicators enabled");
              }
              else if (header.indexOf("GET /?Checkboxtr28=false") >= 0)
              {
                ledIndicators = false;
                Serial.println("LED indicators disabled");
              }
              client.println("</div>");

              // Checkbox25 (Separate full beam) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (separateFullBeam == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr25\" checked onclick=\"CheckboxTr25Change(this.checked)\">Separate full beam (roof light connector)</input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr25\" unchecked onclick=\"CheckboxTr25Change(this.checked)\">Separate full beam (roof light connector)</input></p>");
              }
              client.println("<script> function CheckboxTr25Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?CheckboxTr25=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?CheckboxTr25=true") >= 0)
              {
                separateFullBeam = true;
                Serial.println("Separate full beam enabled");
              }
              else if (header.indexOf("GET /?CheckboxTr25=false") >= 0)
              {
                separateFullBeam = false;
                Serial.println("Separate full beam disabled");
              }
              client.println("</div>");

              // Checkbox26 (No cab lights) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (noCabLights == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr26\" checked onclick=\"Checkboxtr26Change(this.checked)\"> No cab lights </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr26\" unchecked onclick=\"Checkboxtr26Change(this.checked)\"> No cab lights </input></p>");
              }
              client.println("<script> function Checkboxtr26Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Checkboxtr26=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Checkboxtr26=true") >= 0)
              {
                noCabLights = true;
                Serial.println("No cab lights enabled");
              }
              else if (header.indexOf("GET /?Checkboxtr26=false") >= 0)
              {
                noCabLights = false;
                Serial.println("No cab lights disabled");
              }
              client.println("</div>");

              // Checkbox27 (No fog lights) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (noFogLights == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr27\" checked onclick=\"Checkboxtr27Change(this.checked)\"> No fog lights </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr27\" unchecked onclick=\"Checkboxtr27Change(this.checked)\"> No fog lights </input></p>");
              }
              client.println("<script> function Checkboxtr27Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Checkboxtr27=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Checkboxtr27=true") >= 0)
              {
                noFogLights = true;
                Serial.println("No fog lights enabled");
              }
              else if (header.indexOf("GET /?Checkboxtr27=false") >= 0)
              {
                noFogLights = false;
                Serial.println("No fog lights disabled");
              }
              client.println("</div>");

              // Checkbox29 (Flashing blue lights) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (flashingBlueLight == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr29\" checked onclick=\"Checkboxtr29Change(this.checked)\"> Flashing blue lights </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr29\" unchecked onclick=\"Checkboxtr29Change(this.checked)\"> Flashing blue lights </input></p>");
              }
              client.println("<script> function Checkboxtr29Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Checkboxtr29=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Checkboxtr29=true") >= 0)
              {
                flashingBlueLight = true;
                Serial.println("Flashing blue lights enabled");
              }
              else if (header.indexOf("GET /?Checkboxtr29=false") >= 0)
              {
                flashingBlueLight = false;
                Serial.println("Flashing blue lights disabled");
              }
              client.println("</div>");

              // Checkbox30 (Hazards on, if 5th wheel is unlocked) ----------------------------------
              client.println("<div class=\"multiColumn\">");
              if (hazardsWhile5thWheelUnlocked == true)
              {
                client.println("<p><input type=\"checkbox\" id=\"tr30\" checked onclick=\"Checkboxtr30Change(this.checked)\"> Hazards on, if 5th wheel is unlocked </input></p>");
              }
              else
              {
                client.println("<p><input type=\"checkbox\" id=\"tr30\" unchecked onclick=\"Checkboxtr30Change(this.checked)\"> Hazards on, if 5th wheel is unlocked </input></p>");
              }
              client.println("<script> function Checkboxtr30Change(pos) { ");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Checkboxtr30=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Checkboxtr30=true") >= 0)
              {
                hazardsWhile5thWheelUnlocked = true;
                Serial.println("Hazards on, if 5th wheel is unlocked enabled");
              }
              else if (header.indexOf("GET /?Checkboxtr30=false") >= 0)
              {
                hazardsWhile5thWheelUnlocked = false;
                Serial.println("Hazards on, if 5th wheel is unlocked disabled");
              }
              client.println("</div>");

              // Dummy checkbox
              //client.println("<div class=\"multiColumn\">");
              //client.println("</div>");

              /*
              uint8_t cabLightsBrightness = 100;      // Usually 255, 100 for Actros & Ural
              uint8_t sideLightsBrightness = 150;     // Usually 200, 100 for WPL C44, 50 for Landy, 100 for P407, 150 for Actros
              uint8_t reversingLightBrightness = 140; // Around 140, 50 for Landy & Ural
              uint8_t fogLightBrightness = 200;       // Around 200
              uint8_t rearlightDimmedBrightness = 30; // tailligt brightness, if not braking, about 30
              uint8_t rearlightParkingBrightness = 3; // 0, if you want the taillights being off, if side lights are on, or about 5 if you want them on (0 for US Mode)
              uint8_t headlightParkingBrightness = 3; // 0, if you want the headlights being off, if side lights are on, or about 5 if you want them on (0 for US Mode)
              */

              // Slider21 (Cab light brightness) ----------------------------------
              valueString = String(cabLightsBrightness, DEC);
              client.println("<p>Cab light brightness: <span id=\"textslider21Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"50\" max=\"255\" step=\"5\" class=\"slider sliderLed\" id=\"Slider21Input\" onchange=\"Slider21Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider21Change(pos) { ");
              client.println("var slider21Value = document.getElementById(\"Slider21Input\").value;");
              client.println("document.getElementById(\"textslider21Value\").innerHTML = slider21Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider21=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider21=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                cabLightsBrightness = (valueString.toInt());
                Serial.println("cabLightsBrightness = " + String(cabLightsBrightness));
              }

              // Slider22 (Side light brightness) ----------------------------------
              valueString = String(sideLightsBrightness, DEC);
              client.println("<p>Side light brightness: <span id=\"textslider22Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"50\" max=\"255\" step=\"5\" class=\"slider sliderLed\" id=\"Slider22Input\" onchange=\"Slider22Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider22Change(pos) { ");
              client.println("var slider22Value = document.getElementById(\"Slider22Input\").value;");
              client.println("document.getElementById(\"textslider22Value\").innerHTML = slider22Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider22=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider22=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                sideLightsBrightness = (valueString.toInt());
                Serial.println("sideLightsBrightness = " + String(sideLightsBrightness));
              }

              // Slider23 (Reversing light brightness) ----------------------------------
              valueString = String(reversingLightBrightness, DEC);
              client.println("<p>Reversing light brightness: <span id=\"textslider23Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"50\" max=\"255\" step=\"5\" class=\"slider sliderLed\" id=\"Slider23Input\" onchange=\"Slider23Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider23Change(pos) { ");
              client.println("var slider23Value = document.getElementById(\"Slider23Input\").value;");
              client.println("document.getElementById(\"textslider23Value\").innerHTML = slider23Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider23=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider23=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                reversingLightBrightness = (valueString.toInt());
                Serial.println("reversingLightBrightness = " + String(reversingLightBrightness));
              }

              // Slider27 (Fog light brightness) ----------------------------------
              valueString = String(fogLightBrightness, DEC);
              client.println("<p>Fog light brightness: <span id=\"textslider27Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"100\" max=\"255\" step=\"5\" class=\"slider sliderLed\" id=\"Slider27Input\" onchange=\"Slider27Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider27Change(pos) { ");
              client.println("var slider27Value = document.getElementById(\"Slider27Input\").value;");
              client.println("document.getElementById(\"textslider27Value\").innerHTML = slider27Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider27=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider27=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                fogLightBrightness = (valueString.toInt());
                Serial.println("fogLightBrightness = " + String(fogLightBrightness));
              }

              // Slider24 (Tail light dimmed brightness while not braking) ----------------------------------
              valueString = String(rearlightDimmedBrightness, DEC);
              client.println("<p>Tail light dimmed brightness (while not braking, use low value in Indicators as sidemarkers mode): <span id=\"textslider24Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"30\" max=\"255\" step=\"5\" class=\"slider sliderLed\" id=\"Slider24Input\" onchange=\"Slider24Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider24Change(pos) { ");
              client.println("var slider24Value = document.getElementById(\"Slider24Input\").value;");
              client.println("document.getElementById(\"textslider24Value\").innerHTML = slider24Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider24=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider24=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                rearlightDimmedBrightness = (valueString.toInt());
                Serial.println("rearlightDimmedBrightness = " + String(rearlightDimmedBrightness));
              }

              // Slider25 (Tail light dimmed brightness while parking lights only) ----------------------------------
              valueString = String(rearlightParkingBrightness, DEC);
              client.println("<p>Tail light dimmed brightness (while parking lights only): <span id=\"textslider25Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"5\" step=\"1\" class=\"slider sliderLed\" id=\"Slider25Input\" onchange=\"Slider25Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider25Change(pos) { ");
              client.println("var slider25Value = document.getElementById(\"Slider25Input\").value;");
              client.println("document.getElementById(\"textslider25Value\").innerHTML = slider25Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider25=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider25=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                rearlightParkingBrightness = (valueString.toInt());
                Serial.println("rearlightParkingBrightness = " + String(rearlightParkingBrightness));
              }

              // Slider26 (Head light dimmed brightness while parking lights only) ----------------------------------
              valueString = String(headlightParkingBrightness, DEC);
              client.println("<p>Head light dimmed brightness (while parking lights only): <span id=\"textslider26Value\">" + valueString + "</span><br>");
              client.println("<input type=\"range\" min=\"0\" max=\"5\" step=\"1\" class=\"slider sliderLed\" id=\"Slider26Input\" onchange=\"Slider26Change(this.value)\" value=\"" + valueString + "\" /></p>");
              client.println("<script> function Slider26Change(pos) { ");
              client.println("var slider26Value = document.getElementById(\"Slider26Input\").value;");
              client.println("document.getElementById(\"textslider26Value\").innerHTML = slider26Value;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Slider26=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Slider26=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                headlightParkingBrightness = (valueString.toInt());
                Serial.println("headlightParkingBrightness = " + String(headlightParkingBrightness));
              }

              // Select Neopixel animation mode -------------------------------------------------------------------------------

              client.println("<label for=\"select1Input\">Neopixel animation mode:</label>");
              client.println("<select name=\"select1\" class=\"button\" id=\"select1Input\" onchange=\"select1Change(this)\">");
              client.println("<option value=\"1\">1 = Demo (don't use it)</option>");
              client.println("<option value=\"2\">2 = Knight Rider scanner animation for 8 LED </option>");
              client.println("<option value=\"3\">3 = Bluelight animation for 8 LED </option>");
              client.println("<option value=\"4\">4 = Union Jack United Kingdom animation for 8 LED</option>");
              client.println("<option value=\"5\">5 = B33lz3bub Austria animation for 3 LED</option>");
              client.println("</select>");

              client.println("<script> function select1Change(pos) { ");
              client.println("var select1Value = pos.value;"); // OK
              client.println("console.log(select1Value);");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Select1=\" + select1Value + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Select1=") >= 0)
              {
                pos1 = header.indexOf('=');
                pos2 = header.indexOf('&');
                valueString = header.substring(pos1 + 1, pos2);
                neopixelMode = (valueString.toInt());
                setupNeopixel();
                EEPROM.writeUShort(adr_eprom_neopixelMode, neopixelMode);
                EEPROM.commit();
                Serial.println("neopixelMode = " + String(neopixelMode));
              }

              client.println("</div>");

              client.println("<hr>"); // Sound settings ===================================================================================================================================================

              client.println("<button type=\"button\" class=\"collapsible\">Sound settings</button>");
              client.println("<div class=\"content\">");

              // Volume sliders (Vol0 ... VolN), one per entry of soundVolumeTable ----------------------------------
              for (int i = 0; i < soundVolumeCount; i++)
              { 
                valueString = String(*soundVolumeTable[i].value, DEC);
                client.println("<p>" + String(soundVolumeTable[i].name) + " volume (%): <span id=\"textVol" + String(i) + "Value\">" + valueString + "</span><br>");
                client.println("<input type=\"range\" min=\"0\" max=\"600\" step=\"5\" class=\"slider\" id=\"Vol" + String(i) + "Input\" onchange=\"VolChange(" + String(i) + ", this.value)\" value=\"" + valueString + "\" /></p>");
              }
              client.println("<script> function VolChange(idx, pos) { ");
              client.println("document.getElementById(\"textVol\" + idx + \"Value\").innerHTML = pos;");
              client.println("var xhr = new XMLHttpRequest();");
              client.println("xhr.open('GET', \"/?Vol\" + idx + \"=\" + pos + \"&\", true);");
              client.println("xhr.send(); } </script>");

              if (header.indexOf("GET /?Vol") >= 0)
              {
                int volStart = header.indexOf("GET /?Vol") + 9;
                int volEq = header.indexOf('=', volStart);
                pos2 = header.indexOf('&', volEq);
                if (volEq > volStart && pos2 > volEq)
                {
                  int volIndex = header.substring(volStart, volEq).toInt();
                  if (volIndex >= 0 && volIndex < soundVolumeCount)
                  {
                    *soundVolumeTable[volIndex].value = constrain(header.substring(volEq + 1, pos2).toInt(), 0, 600);
                    Serial.println(String(soundVolumeTable[volIndex].name) + " volume = " + String(*soundVolumeTable[volIndex].value));
                  }
                }
              }

              client.println("</div>");

              client.println("<hr>");
              client.println("<button type=\"button\" class=\"collapsible\">Firmware update</button>");
              client.println("<div class=\"content\">");
              client.println("<p>Upload an ESP32 application firmware.bin built for this controller and OTA partition layout. Do not upload a merged flash image.</p>");
              client.println("<p><b>Disconnect power to all motors, ESCs and actuators before updating; keep the ESP32 powered. Software cannot verify they are disconnected.</b></p>");
              client.println("<p>Unsaved settings will be lost on restart. Only update while stationary. Anyone on the controller's Wi-Fi can install firmware.</p>");
              client.println("<p><label><input type=\"checkbox\" id=\"firmwareSafe\"> I have disconnected motor, ESC and actuator power.</label></p>");
              client.println("<p><label for=\"firmwareFile\">Application firmware (.bin):</label><br><input type=\"file\" id=\"firmwareFile\" accept=\".bin,application/octet-stream\"></p>");
              client.println("<p><button type=\"button\" class=\"button\" id=\"firmwareUpload\">Install firmware</button></p>");
              client.println("<progress id=\"firmwareProgress\" max=\"100\" value=\"0\" hidden></progress>");
              client.println("<p id=\"firmwareStatus\" role=\"status\" aria-live=\"polite\"></p>");
              client.println("</div>");
              client.println(R"OTA(<script>
              (function() {
                const button = document.getElementById('firmwareUpload');
                const status = document.getElementById('firmwareStatus');
                const progress = document.getElementById('firmwareProgress');
                let uploading = false;
                window.addEventListener('beforeunload', function(event) {
                  if (uploading) { event.preventDefault(); event.returnValue = ''; }
                });
                button.addEventListener('click', async function() {
                  const file = document.getElementById('firmwareFile').files[0];
                  if (!document.getElementById('firmwareSafe').checked) {
                    status.textContent = 'Disconnect motor, ESC and actuator power and confirm above.';
                    return;
                  }
                  if (!file || !file.name.toLowerCase().endsWith('.bin') || !file.size) {
                    status.textContent = 'Choose a non-empty application .bin file.';
                    return;
                  }
                  if (!confirm('Install this firmware? Keep the ESP32 powered and motor power disconnected. Unsaved settings will be lost.')) return;
                  uploading = true; button.disabled = true; progress.hidden = false; progress.value = 0;
                  try {
                    const first = new Uint8Array(await file.slice(0, 1).arrayBuffer());
                    if (first[0] !== 0xe9) throw new Error('Not an ESP32 application image. Do not use a merged flash image.');
                    await new Promise(function(resolve, reject) {
                      const xhr = new XMLHttpRequest();
                      xhr.open('POST', '/firmware', true);
                      xhr.timeout = 360000;
                      xhr.setRequestHeader('Content-Type', 'application/octet-stream');
                      xhr.setRequestHeader('X-Firmware-Confirm', 'disconnected');
                      xhr.upload.onprogress = function(event) {
                        if (event.lengthComputable) {
                          progress.value = Math.round(event.loaded * 100 / event.total);
                          status.textContent = progress.value === 100 ? 'Upload sent; verifying firmware...' : 'Uploading: ' + progress.value + '%';
                        }
                      };
                      xhr.onload = function() {
                        if (xhr.status === 200) resolve();
                        else reject(new Error(xhr.responseText || ('HTTP ' + xhr.status)));
                      };
                      xhr.onerror = function() { reject(new Error('Connection lost. Check the controller before retrying; it may have restarted.')); };
                      xhr.ontimeout = function() { reject(new Error('Upload timed out. Check the controller before retrying; it may have restarted.')); };
                      xhr.onabort = function() { reject(new Error('Upload canceled.')); };
                      xhr.send(file);
                    });
                    status.textContent = 'Firmware installed. Wait for the controller to restart, reconnect Wi-Fi and reload this page.';
                  } catch (error) {
                    status.textContent = 'Update failed: ' + error.message;
                    button.disabled = false;
                  } finally { uploading = false; }
                });
              })();
              </script>)OTA");

              client.println("<hr>");
              client.println("<button type=\"button\" class=\"collapsible\">Config file load / save</button>");
              client.println("<div class=\"content\">");
              client.println("<p>Back up or restore settings as JSON. Wi-Fi name and password are not included.</p>");
              client.println("<label for=\"configFilename\">Filename:</label><br>");
              client.println("<input type=\"text\" id=\"configFilename\" class=\"textbox\" value=\"pb600-config.json\" maxlength=\"128\">");
              client.println("<p><button type=\"button\" class=\"button\" id=\"configDownload\">Download configuration</button></p>");
              client.println("<p><label for=\"configUpload\">Choose configuration file:</label><br><input type=\"file\" id=\"configUpload\" accept=\".json,application/json\"></p>");
              client.println("<p><button type=\"button\" class=\"button\" id=\"configLoad\">Load configuration</button></p>");
              client.println("<p id=\"configStatus\" role=\"status\" aria-live=\"polite\"></p>");
              client.println("<p>Loading applies settings immediately. Use Save settings &amp; restart below to keep them.</p>");
              client.println("</div>");

              client.println(R"CONFIG(<script>
              (function() {
                const status = document.getElementById('configStatus');
                const download = document.getElementById('configDownload');
                const load = document.getElementById('configLoad');
                function busy(value) { download.disabled = value; load.disabled = value; }
                async function currentConfig() {
                  const response = await fetch('/config.json', {cache: 'no-store'});
                  if (!response.ok) throw new Error('Could not read settings from controller.');
                  return response.json();
                }
                function sameKeys(a, b) {
                  return a && typeof a === 'object' && !Array.isArray(a) &&
                    Object.keys(a).length === Object.keys(b).length &&
                    Object.keys(b).every(key => Object.prototype.hasOwnProperty.call(a, key));
                }
                download.addEventListener('click', async function() {
                  busy(true); status.textContent = '';
                  try {
                    let name = document.getElementById('configFilename').value.trim();
                    if (!name || /[\\/:*?"<>|]/.test(name)) throw new Error('Enter a valid filename.');
                    if (!/\.json$/i.test(name)) name += '.json';
                    const config = await currentConfig();
                    const url = URL.createObjectURL(new Blob([JSON.stringify(config, null, 2)], {type:'application/json'}));
                    const link = document.createElement('a');
                    link.href = url; link.download = name; document.body.appendChild(link);
                    link.click(); link.remove(); setTimeout(() => URL.revokeObjectURL(url), 1000);
                    status.textContent = 'Configuration downloaded.';
                  } catch (error) { status.textContent = 'Download failed: ' + error.message; }
                  finally { busy(false); }
                });
                load.addEventListener('click', async function() {
                  busy(true); status.textContent = '';
                  try {
                    const file = document.getElementById('configUpload').files[0];
                    if (!file) throw new Error('Choose a JSON file first.');
                    if (file.size > 32768) throw new Error('Configuration file is too large.');
                    const saved = JSON.parse(await file.text());
                    const current = await currentConfig();
                    if (!sameKeys(saved, current) || saved.version !== 1 ||
                        !saved.settings || typeof saved.settings !== 'object' || Array.isArray(saved.settings))
                      throw new Error('Incompatible configuration file.');
                    const settings = Object.assign({}, saved.settings);
                    const missingTimeouts = ['idleShutdownSeconds', 'lightShutdownSeconds'].filter(
                      key => !Object.prototype.hasOwnProperty.call(settings, key));
                    missingTimeouts.forEach(key => { settings[key] = current.settings[key]; });
                    if (!sameKeys(settings, current.settings) ||
                        !sameKeys(settings.sounds, current.settings.sounds))
                      throw new Error('Incompatible configuration file.');
                    const keys = Object.keys(current.settings).filter(key => key !== 'sounds');
                    const values = keys.map(key => settings[key])
                      .concat(Object.keys(current.settings.sounds).map(key => settings.sounds[key]));
                    if (!values.every(value => Number.isInteger(value) && value >= 0 && value <= 65535))
                      throw new Error('Configuration contains invalid values.');
                    const response = await fetch('/config/apply?' + values.join(','), {
                      method:'POST', headers:{'X-Config-Import':'1'}, cache:'no-store'
                    });
                    if (!response.ok) throw new Error('Controller rejected the configuration.');
                    alert('Configuration applied. ' +
                      (missingTimeouts.length ? 'Existing timeout values were retained for settings missing from the older file. ' : '') +
                      'Use Save settings & restart to keep it.');
                    location.reload();
                  } catch (error) { status.textContent = 'Load failed: ' + error.message; }
                  finally { busy(false); }
                });
              })();
              </script>)CONFIG");

              client.println("<hr>"); // Horizontal line ===================================================================================================================================================

              client.printf("<p>Save settings & restart required after changes above");

              // button1 (Save settings to EEPROM) ----------------------------------
              client.println("<p><a href=\"/save/on\"><button class=\"button buttonRed\" onclick=\"restartPopup()\" >Save settings & restart</button></a></p>");

              client.println("<script> function restartPopup() {");
              client.println("alert(\"Controller restarted, you may need to reconnect WiFi!\"); ");
              client.println("} </script>");

              client.println("<p>It is recommended to power-cycle the controller as well as to close and reopen the browser window after using this button!</p>");

              //-----------------------------------------------------------------------------------------------------------------------

              //client.println("<br>More informations on my <a href=\"https://thediyguy999.github.io/TheDIYGuy999_ESP32_Web_Flasher/index.html\" target=\"_blank\">Website</a><br>");

              //-----------------------------------------------------------------------------------------------------------------------
              // Script for collapsible sections
              client.println("<script> var coll = document.getElementsByClassName(\"collapsible\"); var i; for (i = 0; i < coll.length; i++) { coll[i].addEventListener(\"click\", function() { this.classList.toggle(\"active\"); var content = this.nextElementSibling; if (content.style.display === \"block\") { content.style.display = \"none\"; } else { content.style.display = \"block\"; } }); } </script>");

              // Script for reading defaults
              client.println("<script> function readDefaults() {");
              client.println("document.getElementById(\"select1Input\").value = \"" + String(neopixelMode, DEC) + "\";");
              client.println("}</script>");

              //-----------------------------------------------------------------------------------------------------------------------

              client.println("</body></html>");

              // The HTTP-response ends with an empty column
              client.println();
              }
              // Break out of the while loop
              break;
            }
            else
            { // if you got a newline, then clear currentLine
              currentLine = "";
            }
          }
          else if (c != '\r')
          {                   // if you got anything else but a carriage return character,
            currentLine += c; // add it to the end of the currentLine
          }
        }
      }
      // Clear header
      header = "";
      // Disconnect client
      client.stop();
      if (!liveRequest)
        Serial.println("Client disconnected.");

#if defined DEBUG
      Serial.print("DEBUG stuff: ");
      // Serial.printf("Trailer 1 MAC address: %02X:%02X:%02X:%02X:%02X:%02X\n", broadcastAddress1[0], broadcastAddress1[1], broadcastAddress1[2], broadcastAddress1[3], broadcastAddress1[4], broadcastAddress1[5]);
      Serial.println("");
#endif
    }
  }
}
