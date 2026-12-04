# 1 "C:\\Users\\tj\\AppData\\Local\\Temp\\tmpbddqx7b9"
#include <Arduino.h>
# 1 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
# 20 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
char codeVersion[] = "10.2.01";
# 46 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
#include <Arduino.h>


#include "./0_GeneralSettings.h"
#include "./1_Vehicle.h"
#include "./2_Remote.h"
#include "./3_ESC.h"
#include "./4_Transmission.h"
#include "./5_Shaker.h"
#include "./6_Lights.h"
#include "./7_Servos.h"
#include "./8_Sound.h"
#include "./9_Dashboard.h"
#include "./10_Trailer.h"
# 72 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
#include <statusLED.h>
#if not defined EMBEDDED_SBUS
#include <SBUS.h>
#endif
#include <rcTrigger.h>
#include <IBusBM.h>
#include <TFT_eSPI.h>
#if defined NEOPIXEL_ENABLED
#include <FastLED.h>
#endif
#include <ESP32AnalogRead.h>



#include "src/curves.h"
#include "src/helper.h"
#include "src/dashboard.h"
#include "src/SUMD.h"
#if defined EMBEDDED_SBUS
#include "src/sbus.h"
#endif


#include "driver/uart.h"
#include "driver/rmt.h"
#include "driver/gpio.h"
#include "driver/mcpwm.h"
#include "rom/rtc.h"
#include "soc/rtc_wdt.h"
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Esp.h>
#include <EEPROM.h>


void Task1code(void *parameters);
void readSbusCommands();
void readIbusCommands();
void readSumdCommands();
void readPpmCommands();
void readPwmSignals();
void processRawChannels();
void failsafeRcSignals();
void channelZero();
float batteryVolts();
void eepromDebugRead();
void eepromRead();
void eepromInit();
void serialInterface();
void webInterface();
# 148 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
#ifdef WEMOS_D1_MINI_ESP32
#define DEBUG_RX 3
#else
#define DEBUG_RX UART_PIN_NO_CHANGE
#endif
#define DEBUG_TX 1


#define COMMAND_RX 36
#define COMMAND_TX UART_PIN_NO_CHANGE

#define BATTERY_DETECT_PIN 39
# 169 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
#define PWM_CHANNELS_NUM 6
const uint8_t PWM_CHANNELS[PWM_CHANNELS_NUM] = {1, 2, 3, 4, 5, 6};
const uint8_t PWM_PINS[PWM_CHANNELS_NUM] = {13, 12, 14, 27, 35, 34};


#define ESC_OUT_PIN 33

#define RZ7886_PIN1 33
#define RZ7886_PIN2 32

#define STEERING_PIN 13
#define SHIFTING_PIN 12
#define WINCH_PIN 14
#define COUPLER_PIN 27

#ifdef WEMOS_D1_MINI_ESP32
#define HEADLIGHT_PIN 22
#define CABLIGHT_PIN -1
#else
#define HEADLIGHT_PIN 3
#define CABLIGHT_PIN 22
#endif

#define TAILLIGHT_PIN 15
#define INDICATOR_LEFT_PIN 2
#define INDICATOR_RIGHT_PIN 4
#define FOGLIGHT_PIN 16
#define REVERSING_LIGHT_PIN 17
#define ROOFLIGHT_PIN 5
#define SIDELIGHT_PIN 18
#define BEACON_LIGHT2_PIN 19
#define BEACON_LIGHT1_PIN 21

#ifdef NEOPIXEL_ON_CH4
#define RGB_LEDS_PIN COUPLER_PIN
#else
#define RGB_LEDS_PIN 0
#endif

#if defined THIRD_BRAKELIGHT
#define BRAKELIGHT_PIN 32
#else
#define COUPLER_SWITCH_PIN 32
#endif

#define SHAKER_MOTOR_PIN 23

#define DAC1 25
#define DAC2 26






statusLED headLight(false);
statusLED tailLight(false);
statusLED indicatorL(false);
statusLED indicatorR(false);
statusLED fogLight(false);
statusLED reversingLight(false);
statusLED roofLight(false);
statusLED sideLight(false);
statusLED beaconLight1(false);
statusLED beaconLight2(false);
statusLED shakerMotor(false);
statusLED cabLight(false);
statusLED brakeLight(false);



rcTrigger functionR100u(200);
rcTrigger functionR100d(100);
rcTrigger functionR75u(300);
rcTrigger functionR75d(300);

rcTrigger functionL100l(100);
rcTrigger functionL100r(100);
rcTrigger functionL75l(300);
rcTrigger functionL75r(300);
rcTrigger functionL50l(300);


rcTrigger mode1Trigger(100);
rcTrigger mode2Trigger(100);


rcTrigger momentary1Trigger(100);


rcTrigger hazardsTrigger(100);
rcTrigger indicatorLTrigger(100);
rcTrigger indicatorRTrigger(100);



Dashboard dashboard;

#if defined NEOPIXEL_ENABLED

CRGB rgbLEDs[NEOPIXEL_COUNT];
#endif


ESP32AnalogRead battery;


WiFiServer server(80);




String ssid;
String password;


uint8_t customMACAddress[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};


String header;


String valueString = "";
int pos1 = 0;
int pos2 = 0;


#define RMT_TICK_PER_US 1


#define RMT_RX_CLK_DIV (80000000 / RMT_TICK_PER_US / 1000000)

#define RMT_RX_MAX_US 12000
volatile uint16_t pwmBuf[PWM_CHANNELS_NUM + 2] = {0};
static RingbufHandle_t pwmRingbuf[PWM_CHANNELS_NUM] = {0};
uint32_t maxPwmRpmPercentage = 390;


#define NUM_OF_PPM_CHL 8
#define NUM_OF_PPM_AVG 1
volatile int ppmInp[NUM_OF_PPM_CHL + 1] = {0};
volatile int ppmBuf[16] = {0};
volatile byte counter = NUM_OF_PPM_CHL;
volatile byte average = NUM_OF_PPM_AVG;
volatile boolean ready = false;
volatile unsigned long timelast;
unsigned long timelastloop;
uint32_t maxPpmRpmPercentage = 390;


#if not defined EMBEDDED_SBUS
SBUS sBus(Serial2);

uint16_t SBUSchannels[16];
bool SBUSfailSafe;
bool SBUSlostFrame;
#else
bfs::SbusRx sBus(&Serial2);
std::array<int16_t, bfs::SbusRx::NUM_CH()> SBUSchannels;
#endif
bool sbusInit;
uint32_t maxSbusRpmPercentage = 300;


HardwareSerial serial(2);
SUMD sumd(serial);

uint16_t SUMDchannels[16];
bool SUMD_failsafe;
bool SUMD_frame_lost;
bool SUMD_init;
uint32_t maxSumdRpmPercentage = 300;


IBusBM iBus;
bool ibusInit;
uint32_t maxIbusRpmPercentage = 270;


volatile boolean couplerSwitchInteruptLatch;


#define PULSE_ARRAY_SIZE 17
uint16_t pulseWidthRaw[PULSE_ARRAY_SIZE];
uint16_t pulseWidthRaw2[PULSE_ARRAY_SIZE];
uint16_t pulseWidthRaw3[PULSE_ARRAY_SIZE];
uint16_t pulseWidth[PULSE_ARRAY_SIZE];
int16_t pulseOffset[PULSE_ARRAY_SIZE];

uint16_t pulseMaxNeutral[PULSE_ARRAY_SIZE];
uint16_t pulseMinNeutral[PULSE_ARRAY_SIZE];
uint16_t pulseMax[PULSE_ARRAY_SIZE];
uint16_t pulseMin[PULSE_ARRAY_SIZE];
uint16_t pulseMaxLimit[PULSE_ARRAY_SIZE];
uint16_t pulseMinLimit[PULSE_ARRAY_SIZE];

uint16_t pulseZero[PULSE_ARRAY_SIZE];
uint16_t pulseLimit = 1100;
uint16_t pulseMinValid = 700;
uint16_t pulseMaxValid = 2300;
bool autoZeroDone;
#define NONE 0

volatile boolean failSafe = false;

boolean mode1;
boolean mode2;
boolean momentary1;
boolean hazard;
boolean left;
boolean right;
boolean unlock5thWheel;
boolean winchPull;
boolean winchRelease;
boolean winchEnabled;
int8_t winchSpeed;
boolean pingonLiftingMode;


volatile boolean engineOn = false;
volatile boolean engineStart = false;
volatile boolean engineRunning = false;
volatile boolean tracksAreRotating = false;
volatile boolean engineStop = false;
volatile boolean jakeBrakeRequest = false;
volatile boolean engineJakeBraking = false;
volatile boolean wastegateTrigger = false;
volatile boolean blowoffTrigger = false;
volatile boolean dieselKnockTrigger = false;
volatile boolean trackRattle2Trigger = false;
volatile boolean dieselKnockTriggerFirst = false;
volatile boolean airBrakeTrigger = false;
volatile boolean parkingBrakeTrigger = false;
volatile boolean shiftingTrigger = false;
volatile boolean hornTrigger = false;
volatile boolean sirenTrigger = false;
volatile boolean sound1trigger = false;
volatile boolean couplingTrigger = false;
volatile boolean uncouplingTrigger = false;
volatile boolean bucketRattleTrigger = false;
volatile boolean indicatorSoundOn = false;
volatile boolean outOfFuelMessageTrigger = false;


volatile boolean hornLatch = false;
volatile boolean sirenLatch = false;


volatile uint16_t throttleDependentVolume = 0;
volatile uint16_t throttleDependentRevVolume = 0;
volatile uint16_t rpmDependentJakeBrakeVolume = 0;
volatile uint16_t throttleDependentKnockVolume = 0;
volatile uint16_t rpmDependentKnockVolume = 0;
volatile uint16_t throttleDependentTurboVolume = 0;
volatile uint16_t throttleDependentFanVolume = 0;
volatile uint16_t throttleDependentChargerVolume = 0;
volatile uint16_t rpmDependentWastegateVolume = 0;
volatile uint16_t tireSquealVolume = 0;

volatile uint16_t hydraulicPumpVolume = 0;
volatile uint16_t hydraulicPumpVolumeArray[17];
volatile uint16_t hydraulicFlowVolume = 0;
volatile uint16_t trackRattleVolume = 0;
volatile uint16_t trackRattle2Volume = 0;
volatile uint32_t trackRattle2TriggerInterval = 0;
volatile uint16_t hydraulicDependentKnockVolume = 100;
volatile uint16_t hydraulicLoad = 0;

volatile uint64_t dacDebug = 0;

volatile int16_t masterVolume = 100;
volatile uint8_t dacOffset = 0;


int16_t currentThrottle = 0;
int16_t currentThrottleHydraulic = 0;
int16_t currentThrottleFaded = 0;


const int16_t maxRpm = 500;
const int16_t minRpm = 0;
volatile int32_t currentRpm = 0;
volatile int8_t liveEngineRpmDirection = 0;
int32_t targetHydraulicRpm[17];
volatile uint8_t engineState = 0;
enum EngineState
{
  OFF,
  STARTING,
  RUNNING,
  STOPPING,
  PARKING_BRAKE
};
int16_t engineLoad = 0;
volatile uint16_t engineSampleRate = 0;
int32_t speedLimit = maxRpm;


boolean clutchDisengaged = true;


uint8_t selectedGear = 1;
uint8_t selectedAutomaticGear = 1;
boolean gearUpShiftingInProgress;
boolean doubleClutchInProgress;
boolean gearDownShiftingInProgress;
boolean gearUpShiftingPulse;
boolean gearDownShiftingPulse;
volatile boolean neutralGear = false;
boolean lowRange = false;


volatile boolean escIsBraking = false;
volatile boolean escIsDriving = false;
volatile boolean escInReverse = false;
volatile boolean brakeDetect = false;
int8_t driveState = 0;
uint16_t escPulseMax = 2000;
uint16_t escPulseMin = 1000;
uint16_t escPulseMaxNeutral = 1500;
uint16_t escPulseMinNeutral = 1500;
uint16_t currentSpeed = 0;
volatile bool crawlerMode = false;


int8_t lightsState = 0;
volatile boolean lightsOn = false;
volatile boolean headLightsFlasherOn = false;
volatile boolean headLightsHighBeamOn = false;
volatile boolean blueLightTrigger = false;
volatile boolean rotatingBeaconTrigger = false;
boolean indicatorLon = false;
boolean indicatorRon = false;
boolean L = false;
boolean R = false;
boolean fogLightOn = false;
boolean cannonFlash = false;
bool liveLightOutputsReady = false;
#ifdef RECORDED_ENGINE_TRANSITIONS
volatile uint8_t liveEngineTransition = 0;
#endif


bool legsUp;
bool legsDown;
bool rampsUp;
bool rampsDown;
bool trailerDetected;


float batteryCutoffvoltage;
float batteryVoltage;
uint8_t numberOfCells;
bool batteryProtection = false;


#if defined ENABLE_WIRELESS

volatile uint16_t pollRate = 40;

esp_now_peer_info_t peerInfo;

typedef struct struct_message
{
  uint8_t tailLight;
  uint8_t sideLight;
  uint8_t reversingLight;
  uint8_t indicatorL;
  uint8_t indicatorR;
  bool legsUp;
  bool legsDown;
  bool rampsUp;
  bool rampsDown;
  bool beaconsOn;
} struct_message;


struct_message trailerData;
#endif



bool fifthWhweelDetectionActive = true;

bool useTrailer1;
bool useTrailer2;
bool useTrailer3;

uint8_t broadcastAddress1[6];
uint8_t broadcastAddress2[6];
uint8_t broadcastAddress3[6];


#define EEPROM_SIZE 512

#define adr_eprom_init 0


#define adr_eprom_useTrailer1 4
#define adr_eprom_Trailer1Mac0 8
#define adr_eprom_Trailer1Mac1 12
#define adr_eprom_Trailer1Mac2 16
#define adr_eprom_Trailer1Mac3 20
#define adr_eprom_Trailer1Mac4 24
#define adr_eprom_Trailer1Mac5 28

#define adr_eprom_useTrailer2 32
#define adr_eprom_Trailer2Mac0 36
#define adr_eprom_Trailer2Mac1 40
#define adr_eprom_Trailer2Mac2 44
#define adr_eprom_Trailer2Mac3 48
#define adr_eprom_Trailer2Mac4 52
#define adr_eprom_Trailer2Mac5 56

#define adr_eprom_useTrailer3 60
#define adr_eprom_Trailer3Mac0 64
#define adr_eprom_Trailer3Mac1 68
#define adr_eprom_Trailer3Mac2 72
#define adr_eprom_Trailer3Mac3 76
#define adr_eprom_Trailer3Mac4 80
#define adr_eprom_Trailer3Mac5 84

#define adr_eprom_fifthWhweelDetectionActive 88


#define adr_eprom_hazardsWhile5thWheelUnlocked 96
#define adr_eprom_xenonLights 100
#define adr_eprom_separateFullBeam 104
#define adr_eprom_indicatorsAsSidemarkers 108
#define adr_eprom_flickeringWileCranking 112
#define adr_eprom_swap_L_R_indicators 116
#define adr_eprom_noCabLights 120
#define adr_eprom_noFogLights 124
#define adr_eprom_ledIndicators 128
#define adr_eprom_flashingBlueLight 132
#define adr_eprom_neopixelMode 136

#define adr_eprom_rearLightDimmedBrightness 140
#define adr_eprom_tailLightParkingBrightness 144
#define adr_eprom_headLightParkingBrightness 148
#define adr_eprom_sideLightBrightness 152
#define adr_eprom_reversingLightBrightness 156
#define adr_eprom_indicatorLightBrightness 160
#define adr_eprom_cabLightBrightness 164
#define adr_eprom_fogLightBrightness 168

#define adr_eprom_esc_pulse_span 172
#define adr_eprom_esc_takeoff_punch 176
#define adr_eprom_esc_reverse_plus 180
#define adr_eprom_crawler_esc_ramp_time 184
#define adr_eprom_global_acceleration_percentage 188

#define adr_eprom_rz7886_brake_margin 200
#define adr_eprom_rz7886_frequency 204
#define adr_eprom_rz7886_dragbrake_duty 208

#define adr_eprom_steering_servo_left 220
#define adr_eprom_steering_servo_center 224
#define adr_eprom_steering_servo_right 228
#define adr_eprom_transmission_servo_left 232
#define adr_eprom_transmission_servo_center 236
#define adr_eprom_transmission_servo_right 240
#define adr_eprom_coupler_servo_left 244
#define adr_eprom_coupelr_servo_right 248

#define adr_eprom_soundVolumes 252

#define adr_eprom_ssid 384
#define adr_eprom_password 448
#define adr_eprom_selectedVehicle 512


volatile uint8_t coreId = 99;
String selectedVehicle;


TaskHandle_t Task1;


uint16_t loopTime;


uint32_t maxSampleInterval = 4000000 / sampleRate;
uint32_t minSampleInterval = 4000000 / sampleRate * 100 / MAX_RPM_PERCENTAGE;


hw_timer_t *variableTimer = NULL;
portMUX_TYPE variableTimerMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t variableTimerTicks = maxSampleInterval;


hw_timer_t *fixedTimer = NULL;
portMUX_TYPE fixedTimerMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t fixedTimerTicks = maxSampleInterval;

static inline void setVariableTimerPeriod(uint32_t ticks)
{
  if (variableTimer && ticks != variableTimerTicks)
  {
    variableTimerTicks = ticks;
    timerAlarmWrite(variableTimer, variableTimerTicks, true);
  }
}

static inline void setFixedTimerPeriod(uint32_t ticks)
{
  if (fixedTimer && ticks != fixedTimerTicks)
  {
    fixedTimerTicks = ticks;
    timerAlarmWrite(fixedTimer, fixedTimerTicks, true);
  }
}



SemaphoreHandle_t xPwmSemaphore;
SemaphoreHandle_t xRpmSemaphore;


const char *RESET_REASONS[] = {"POWERON_RESET", "NO_REASON", "SW_RESET", "OWDT_RESET", "DEEPSLEEP_RESET", "SDIO_RESET", "TG0WDT_SYS_RESET", "TG1WDT_SYS_RESET", "RTCWDT_SYS_RESET", "INTRUSION_RESET", "TGWDT_CPU_RESET", "SW_CPU_RESET", "RTCWDT_CPU_RESET", "EXT_CPU_RESET", "RTCWDT_BROWN_OUT_RESET", "RTCWDT_RTC_RESET"};
float us2degree(uint16_t value);
void IRAM_ATTR variablePlaybackTimer();
void IRAM_ATTR fixedPlaybackTimer();
void IRAM_ATTR readPpm();
void IRAM_ATTR trailerPresenceSwitchInterrupt();
void IRAM_ATTR onTrailerDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
void setupMcpwm();
void setupMcpwmESC();
void setupEspNow();
void setupBattery();
void setupEeprom();
void setupNeopixel();
void setup();
void dacOffsetFade();
void loopIbus();
bool beaconControl(uint8_t pulses);
void mcpwmOutput();
void disableAllInterrupts();
int writeStringToEEPROM(int addrOffset, const String &strToWrite);
int readStringFromEEPROM(int addrOffset, String *strToRead);
void eepromErase();
void eepromWrite();
void mapThrottle();
void engineMassSimulation();
void engineOnOff();
void sideLightsSub(uint8_t brightness);
void brakeLightsSub(uint8_t brightness);
void headLightsSub(bool head, bool fog, bool roof, bool park);
void led();
void shaker();
void gearboxDetection();
void automaticGearSelector();
int8_t pulse();
int8_t escPulse();
boolean lowThrottle();
void esc();
unsigned long loopDuration();
void triggerHorn();
void triggerIndicators();
void rcTriggerRead();
void trailerPresenceSwitchRead();
bool engineStartAnimation();
void updateDashboard();
void updateRGBLEDs();
void excavatorControl();
void loaderControl();
void hydraulicSound(int i, int rpm, int rpmRev, int vol, int volRev);
void craneControl();
void dumpBedControl();
void hookLiftControl();
void steamLocomotiveControl();
void trailerControl();
void loop();
void Task1code(void *pvParameters);
#line 691 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
float us2degree(uint16_t value)
{
  return (value - 500) / 11.111 - 90.0;
}







void IRAM_ATTR variablePlaybackTimer()
{



  static uint32_t attenuatorMillis = 0;
  static uint32_t curEngineSample = 0;
  static uint32_t curRevSample = 0;
  static uint32_t curTurboSample = 0;
  static uint32_t curFanSample = 0;
  static uint32_t curChargerSample = 0;
  static uint32_t curStartSample = 0;
  static uint32_t curJakeBrakeSample = 0;
  static uint32_t curHydraulicPumpSample = 0;
  static uint32_t curTrackRattleSample = 0;
  static uint32_t lastDieselKnockSample = 0;
  static uint16_t attenuator = 0;
  static uint16_t speedPercentage = 0;
  static int32_t a, a1, a2, a3, b, c, d, e = 0;
  static int32_t f = 0;
  static int32_t g = 0;
  uint8_t a1Multi = 0;
#ifdef RECORDED_ENGINE_TRANSITIONS
  static uint32_t transitionTicks = 0, transitionPhase = 0, transitionSample = 0, shutdownSample = 0;
  static int32_t lastTransitionRpm = 0;
  static uint8_t direction = 0, transition = 0, stablePeriods = 0;
#endif



  switch (engineState)
  {

  case OFF:
    setVariableTimerPeriod(4000000 / startSampleRate);

    a = 0;
    if (engineOn)
    {
      engineState = STARTING;
      engineStart = true;
    }
    break;

  case STARTING:
    setVariableTimerPeriod(4000000 / startSampleRate);

    if (curStartSample < startSampleCount - 1)
    {
#if defined STEAM_LOCOMOTIVE_MODE
      a = (startSamples[curStartSample] * startVolumePercentage / 100);
#else
      a = (startSamples[curStartSample] * throttleDependentVolume / 100 * startVolumePercentage / 100);
#endif
      curStartSample++;
    }
    else
    {
      curStartSample = 0;
      engineState = RUNNING;
      engineStart = false;
      engineRunning = true;
      airBrakeTrigger = true;
#ifdef RECORDED_ENGINE_TRANSITIONS
      transitionTicks = transitionPhase = transitionSample = shutdownSample = 0;
      lastTransitionRpm = currentRpm;
      direction = transition = stablePeriods = 0;
      liveEngineTransition = 0;
      curEngineSample = curRevSample = 0;
#endif
    }
    break;

  case RUNNING:


    setVariableTimerPeriod(engineSampleRate);

    if (!engineJakeBraking && !blowoffTrigger)
    {
      if (curEngineSample < sampleCount - 1)
      {
        a1 = (samples[curEngineSample] * throttleDependentVolume / 100 * idleVolumePercentage / 100);
        a3 = 0;
        curEngineSample++;



#ifdef REV_SOUND
#ifdef RECORDED_ENGINE_TRANSITIONS
        if (curRevSample >= revSampleCount)
          curRevSample = 0;
#endif
        a2 = (revSamples[curRevSample] * throttleDependentRevVolume / 100 * revVolumePercentage / 100);
        if (curRevSample < revSampleCount)
          curRevSample++;
#endif


        if (curEngineSample - lastDieselKnockSample > (sampleCount / dieselKnockInterval))
        {
          dieselKnockTrigger = true;
          dieselKnockTriggerFirst = false;
          lastDieselKnockSample = curEngineSample;
        }
      }
      else
      {
        curEngineSample = 0;
        if (jakeBrakeRequest)
          engineJakeBraking = true;
#if defined REV_SOUND && !defined RECORDED_ENGINE_TRANSITIONS
        curRevSample = 0;
#endif
        lastDieselKnockSample = 0;
        dieselKnockTrigger = true;
        dieselKnockTriggerFirst = true;
      }
      curJakeBrakeSample = 0;
    }
    else
    {
#ifdef JAKE_BRAKE_SOUND
      a3 = (jakeBrakeSamples[curJakeBrakeSample] * rpmDependentJakeBrakeVolume / 100 * jakeBrakeVolumePercentage / 100);
      a2 = 0;
      a1 = 0;
      if (curJakeBrakeSample < jakeBrakeSampleCount - 1)
        curJakeBrakeSample++;
      else
      {
        curJakeBrakeSample = 0;
        if (!jakeBrakeRequest)
          engineJakeBraking = false;
      }

      curEngineSample = 0;
      curRevSample = 0;
#endif
    }


#ifdef REV_SOUND




    if (currentRpm > revSwitchPoint)
      a1Multi = map(currentRpm, idleEndPoint, revSwitchPoint, 0, idleVolumeProportionPercentage);
    else
      a1Multi = idleVolumeProportionPercentage;
    if (currentRpm > idleEndPoint)
      a1Multi = 0;

    a1 = a1 * a1Multi / 100;
    a2 = a2 * (100 - a1Multi) / 100;

    a = a1 + a2 + a3;
#else
    a = a1 + a3;
#endif

#ifdef RECORDED_ENGINE_TRANSITIONS

    transitionTicks += engineSampleRate;
    if (transitionTicks >= 400000)
    {
      transitionTicks -= 400000;
      const int32_t rpm = currentRpm;
      const int32_t change = rpm - lastTransitionRpm;
      lastTransitionRpm = rpm;
      uint8_t newDirection = direction;
      if (change >= 5)
        newDirection = 1;
      else if (change <= -5)
        newDirection = 2;
      else if (++stablePeriods >= 3)
        newDirection = 0;
      if (change >= 5 || change <= -5)
        stablePeriods = 0;
      if (engineOn && newDirection != 0 && newDirection != direction)
      {
        transition = newDirection;
        liveEngineTransition = transition;
        transitionSample = transitionPhase = 0;
      }
      direction = newDirection;
    }

    if (transition && engineOn)
    {
      const signed char *clip = transition == 1 ? accelSamples : decelSamples;
      const uint32_t count = transition == 1 ? accelSampleCount : decelSampleCount;
      const uint32_t rate = transition == 1 ? accelSampleRate : decelSampleRate;
      const int volume = transition == 1 ? accelVolumePercentage : decelVolumePercentage;
      const uint32_t fadeSamples = max(1U, rate / 50);
      const uint32_t fadeIn = min(transitionSample * 1000 / fadeSamples, 1000U);
      const uint32_t fadeOut = min((count - transitionSample - 1) * 1000 / fadeSamples, 1000U);
      const int32_t mix = min(fadeIn, fadeOut);
      a = (a * (1000 - mix) + int32_t(clip[transitionSample]) * volume / 100 * mix) / 1000;
      transitionPhase += engineSampleRate * rate;
      while (transitionPhase >= 4000000 && transitionSample < count)
      {
        transitionPhase -= 4000000;
        transitionSample++;
      }
      if (transitionSample >= count)
      {
        transition = 0;
        liveEngineTransition = 0;
      }
    }
#endif


    if (curTurboSample < turboSampleCount - 1)
    {
      c = (turboSamples[curTurboSample] * throttleDependentTurboVolume / 100 * turboVolumePercentage / 100);
      curTurboSample++;
    }
    else
    {
      curTurboSample = 0;
    }


    if (curFanSample < fanSampleCount - 1)
    {
      d = (fanSamples[curFanSample] * throttleDependentFanVolume / 100 * fanVolumePercentage / 100);
      curFanSample++;
    }
    else
    {
      curFanSample = 0;
    }
#if defined GEARBOX_WHINING
    if (neutralGear)
      d = 0;
#endif


    if (curChargerSample < chargerSampleCount - 1)
    {
      e = (chargerSamples[curChargerSample] * throttleDependentChargerVolume / 100 * chargerVolumePercentage / 100);
      curChargerSample++;
    }
    else
    {
      curChargerSample = 0;
    }


#if defined EXCAVATOR_MODE || defined DUMP_BED || defined HOOK_LIFT || defined CRANE_MODE
    if (curHydraulicPumpSample < hydraulicPumpSampleCount - 1)
    {
      f = (hydraulicPumpSamples[curHydraulicPumpSample] * hydraulicPumpVolumePercentage / 100 * hydraulicPumpVolume / 100);
      curHydraulicPumpSample++;
    }
    else
    {
      curHydraulicPumpSample = 0;
    }
#endif

#if defined STEAM_LOCOMOTIVE_MODE

    if (curTrackRattleSample < trackRattleSampleCount - 1)
    {
      g = (trackRattleSamples[curTrackRattleSample] * trackRattleVolumePercentage / 100 * trackRattleVolume / 100);
      curTrackRattleSample++;
    }
    else
    {
      curTrackRattleSample = 0;
    }
#endif

    if (!engineOn)
    {
      speedPercentage = 100;
      attenuator = 1;
      engineState = STOPPING;
      engineStop = true;
      engineRunning = false;
    }
    break;

  case STOPPING:
#ifdef RECORDED_ENGINE_TRANSITIONS
    setVariableTimerPeriod(4000000 / shutdownSampleRate);
    c = d = e = f = g = 0;
    if (shutdownSample < shutdownSampleCount)
      a = shutdownSamples[shutdownSample++] * shutdownVolumePercentage / 100;
    else
    {
      a = 0;
      shutdownSample = 0;
      parkingBrakeTrigger = true;
      engineState = PARKING_BRAKE;
      engineStop = false;
    }
#else
    setVariableTimerPeriod(4000000 / sampleRate * speedPercentage / 100);

    if (curEngineSample < sampleCount - 1)
    {
      a = (samples[curEngineSample] * throttleDependentVolume / 100 * idleVolumePercentage / 100 / attenuator);
      curEngineSample++;
    }
    else
    {
      curEngineSample = 0;
    }


    if (millis() - attenuatorMillis > 100)
    {
      attenuatorMillis = millis();
      attenuator++;
      speedPercentage += 20;
    }

    if (attenuator >= 50 || speedPercentage >= 500)
    {
      a = 0;
      speedPercentage = 100;
      parkingBrakeTrigger = true;
      engineState = PARKING_BRAKE;
      engineStop = false;
    }
#endif
    break;

  case PARKING_BRAKE:

    if (!parkingBrakeTrigger)
    {
      engineState = OFF;
    }
    break;

  }
# 1051 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
  uint8_t value = constrain(((a * 8 / 10) + (b / 2) + (c / 5) + (d / 5) + (e / 5) + f + g) * masterVolume / 100 + dacOffset, 0, 255);
  SET_PERI_REG_BITS(RTC_IO_PAD_DAC1_REG, RTC_IO_PDAC1_DAC, value, RTC_IO_PDAC1_DAC_S);


}







void IRAM_ATTR fixedPlaybackTimer()
{



  static uint32_t curHornSample = 0;
  static uint32_t curSirenSample = 0;
  static uint32_t curSound1Sample = 0;
  static uint32_t curReversingSample = 0;
  static uint32_t curIndicatorSample = 0;
  static uint32_t curWastegateSample = 0;
  static uint32_t curBrakeSample = 0;
  static uint32_t curParkingBrakeSample = 0;
  static uint32_t curShiftingSample = 0;
  static uint32_t curDieselKnockSample = 0;
  static uint32_t curCouplingSample = 0;
  static uint32_t curUncouplingSample = 0;
  static uint32_t curHydraulicFlowSample = 0;
  static uint32_t curTrackRattleSample = 0;
  static uint32_t curTrackRattle2Sample = 0;
  static uint32_t curBucketRattleSample = 0;
  static uint32_t curTireSquealSample = 0;
  static uint32_t curOutOfFuelSample = 0;
  static int32_t a, a1, a2 = 0;
  static int32_t b, b0, b1, b2, b3, b4, b5, b6, b7, b8, b9 = 0;
  static int32_t c, c1, c2, c3, c4 = 0;
  static int32_t d, d1, d2 = 0;
  static boolean knockSilent = 0;
  static boolean knockMedium = 0;
  static uint8_t curKnockCylinder = 0;





  if (hornTrigger || hornLatch)
  {
    setFixedTimerPeriod(4000000 / hornSampleRate);

    if (curHornSample < hornSampleCount - 1)
    {
      a1 = (hornSamples[curHornSample] * hornVolumePercentage / 100);
      curHornSample++;
#ifdef HORN_LOOP
      if (hornTrigger && curHornSample == hornLoopEnd)
        curHornSample = hornLoopBegin;
#endif
    }
    else
    {
      curHornSample = 0;
      a1 = 0;
      hornLatch = false;
    }
  }

  if (sirenTrigger || sirenLatch)
  {
    setFixedTimerPeriod(4000000 / sirenSampleRate);

#if defined SIREN_STOP
    if (!sirenTrigger)
    {
      sirenLatch = false;
      curSirenSample = 0;
      a2 = 0;
    }
#endif

    if (curSirenSample < sirenSampleCount - 1)
    {
      a2 = (sirenSamples[curSirenSample] * sirenVolumePercentage / 100);
      curSirenSample++;
#ifdef SIREN_LOOP
      if (sirenTrigger && curSirenSample == sirenLoopEnd)
        curSirenSample = sirenLoopBegin;
#endif
    }
    else
    {
      curSirenSample = 0;
      a2 = 0;
      sirenLatch = false;
    }
  }
  if (curSirenSample > 10 && curSirenSample < 500)
    cannonFlash = true;
  else
    cannonFlash = false;




  if (sound1trigger)
  {
    setFixedTimerPeriod(4000000 / sound1SampleRate);

    if (curSound1Sample < sound1SampleCount - 1)
    {
      b0 = (sound1Samples[curSound1Sample] * sound1VolumePercentage / 100);
      curSound1Sample++;
    }
    else
    {
      sound1trigger = false;
    }
  }
  else
  {
    curSound1Sample = 0;
    b0 = 0;
  }


  if (engineRunning && escInReverse)
  {
    setFixedTimerPeriod(4000000 / reversingSampleRate);

    if (curReversingSample < reversingSampleCount - 1)
    {
      b1 = (reversingSamples[curReversingSample] * reversingVolumePercentage / 100);
      curReversingSample++;
#ifdef REVERSING_LOOP
      if (curReversingSample >= reversingLoopEnd || curReversingSample >= reversingSampleCount - 2)
        curReversingSample = reversingLoopBegin;
#endif
    }
    else
    {
      curReversingSample = 0;
    }
  }
  else
  {
    curReversingSample = 0;
    b1 = 0;
  }


#if not defined NO_INDICATOR_SOUND
  if (indicatorSoundOn)
  {
    setFixedTimerPeriod(4000000 / indicatorSampleRate);

    if (curIndicatorSample < indicatorSampleCount - 1)
    {
      b2 = (indicatorSamples[curIndicatorSample] * indicatorVolumePercentage / 100);
      curIndicatorSample++;
    }
    else
    {
      indicatorSoundOn = false;
    }
  }
  else
  {
    curIndicatorSample = 0;
    b2 = 0;
  }
#endif


  if (wastegateTrigger)
  {
    if (curWastegateSample < wastegateSampleCount - 1)
    {
      b3 = (wastegateSamples[curWastegateSample] * rpmDependentWastegateVolume / 100 * wastegateVolumePercentage / 100);
      curWastegateSample++;
    }
    else
    {
      wastegateTrigger = false;
    }
  }
  else
  {
    b3 = 0;
    curWastegateSample = 0;
  }


  if (airBrakeTrigger)
  {
    if (curBrakeSample < brakeSampleCount - 1)
    {
      b4 = (brakeSamples[curBrakeSample] * brakeVolumePercentage / 100);
      curBrakeSample++;
    }
    else
    {
      airBrakeTrigger = false;
    }
  }
  else
  {
    b4 = 0;
    curBrakeSample = 0;
  }


  if (parkingBrakeTrigger)
  {
    if (curParkingBrakeSample < parkingBrakeSampleCount - 1)
    {
      b5 = (parkingBrakeSamples[curParkingBrakeSample] * parkingBrakeVolumePercentage / 100);
      curParkingBrakeSample++;
    }
    else
    {
      parkingBrakeTrigger = false;
    }
  }
  else
  {
    b5 = 0;
    curParkingBrakeSample = 0;
  }


  if (shiftingTrigger && engineRunning && !automatic && !doubleClutch)
  {
    if (curShiftingSample < shiftingSampleCount - 1)
    {
      b6 = (shiftingSamples[curShiftingSample] * shiftingVolumePercentage / 100);
      curShiftingSample++;
    }
    else
    {
      shiftingTrigger = false;
    }
  }
  else
  {
    b6 = 0;
    curShiftingSample = 0;
  }


  if (dieselKnockTriggerFirst)
  {
    dieselKnockTriggerFirst = false;
    curKnockCylinder = 0;
  }

  if (dieselKnockTrigger)
  {
    dieselKnockTrigger = false;
    curKnockCylinder++;
    curDieselKnockSample = 0;
  }

#ifdef V8

  if (curKnockCylinder == 4 || curKnockCylinder == 8)
    knockSilent = false;
  else
    knockSilent = true;
#endif

#ifdef V8_MEDIUM

  if (curKnockCylinder == 5 || curKnockCylinder == 1)
    knockMedium = false;
  else
    knockMedium = true;
#endif

#ifdef V8_468


  if (curKnockCylinder == 1 || curKnockCylinder == 5 || curKnockCylinder == 9 || curKnockCylinder == 13)
    knockSilent = false;
  else
    knockSilent = true;
#endif

#ifdef V2

  if (curKnockCylinder == 1 || curKnockCylinder == 2)
    knockSilent = false;
  else
    knockSilent = true;
#endif

#ifdef R6

  if (curKnockCylinder == 6)
    knockSilent = false;
  else
    knockSilent = true;
#endif

#ifdef R6_2

  if (curKnockCylinder == 6 || curKnockCylinder == 3)
    knockSilent = false;
  else
    knockSilent = true;
#endif

  if (curDieselKnockSample < knockSampleCount)
  {
#if defined RPM_DEPENDENT_KNOCK
    b7 = (knockSamples[curDieselKnockSample] * dieselKnockVolumePercentage / 100 * throttleDependentKnockVolume / 100 * rpmDependentKnockVolume / 100);
#elif defined EXCAVATOR_MODE || defined DUMP_BED || defined HOOK_LIFT || defined CRANE_MODE
    b7 = (knockSamples[curDieselKnockSample] * dieselKnockVolumePercentage / 100 * throttleDependentKnockVolume / 100 * hydraulicDependentKnockVolume / 100);
#else
    b7 = (knockSamples[curDieselKnockSample] * dieselKnockVolumePercentage / 100 * throttleDependentKnockVolume / 100);
#endif
    curDieselKnockSample++;
    if (knockSilent && !knockMedium)
      b7 = b7 * dieselKnockAdaptiveVolumePercentage / 100;
    if (knockMedium)
      b7 = b7 * dieselKnockAdaptiveVolumePercentage / 75;
  }

#if not defined EXCAVATOR_MODE

#ifdef COUPLING_SOUND
  if (couplingTrigger)
  {
    if (curCouplingSample < couplingSampleCount - 1)
    {
      b8 = (couplingSamples[curCouplingSample] * couplingVolumePercentage / 100);
      curCouplingSample++;
    }
    else
    {
      couplingTrigger = false;
    }
  }
  else
  {
    b8 = 0;
    curCouplingSample = 0;
  }


  if (uncouplingTrigger)
  {
    if (curUncouplingSample < uncouplingSampleCount - 1)
    {
      b9 = (uncouplingSamples[curUncouplingSample] * couplingVolumePercentage / 100);
      curUncouplingSample++;
    }
    else
    {
      uncouplingTrigger = false;
    }
  }
  else
  {
    b9 = 0;
    curUncouplingSample = 0;
  }
#endif
#endif



#if defined EXCAVATOR_MODE || defined LOADER_MODE || defined CRANE_MODE || defined DUMP_BED || defined HOOK_LIFT


  if (engineRunning && curHydraulicFlowSample < hydraulicFlowSampleCount - 1)
  {
    c1 = (hydraulicFlowSamples[curHydraulicFlowSample] * hydraulicFlowVolumePercentage / 100 * hydraulicFlowVolume / 100);
    curHydraulicFlowSample++;
  }
  else
  {
    curHydraulicFlowSample = 0;
  }


  if (tracksAreRotating && curTrackRattleSample < trackRattleSampleCount - 1)
  {
    c2 = (trackRattleSamples[curTrackRattleSample] * trackRattleVolumePercentage / 100 * trackRattleVolume / 100);
    curTrackRattleSample++;
  }
  else
  {
    curTrackRattleSample = 0;
  }

#ifdef TRACK_RATTLE_2

  if (trackRattle2Trigger)
  {
    if (curTrackRattle2Sample < trackRattle2SampleCount - 1)
    {
      c4 = (trackRattle2Samples[curTrackRattle2Sample] * trackRattle2VolumePercentage / 100 * trackRattleVolume / 100);
      curTrackRattle2Sample++;
    }
    else
    {
      trackRattle2Trigger = false;
      curTrackRattle2Sample = 0;
    }

    if (curTrackRattle2Sample < trackRattle2SampleCount - 1)
    {
      c4 = (trackRattle2Samples[curTrackRattle2Sample] * trackRattle2VolumePercentage / 100 * trackRattleVolume / 100);
      curTrackRattle2Sample++;
    }
  }
#endif


  if (bucketRattleTrigger)
  {
    if (curBucketRattleSample < bucketRattleSampleCount - 1)
    {
      c3 = (bucketRattleSamples[curBucketRattleSample] * bucketRattleVolumePercentage / 100);
      curBucketRattleSample++;
    }
    else
    {
      bucketRattleTrigger = false;
    }
  }
  else
  {
    c3 = 0;
    curBucketRattleSample = 0;
  }
#endif



#if defined TIRE_SQUEAL

  if (curTireSquealSample < tireSquealSampleCount - 1)
  {
    d1 = (tireSquealSamples[curTireSquealSample] * tireSquealVolumePercentage / 100 * tireSquealVolume / 100);
    curTireSquealSample++;
  }
  else
  {
    d1 = 0;
    curTireSquealSample = 0;
  }
#endif

#if defined BATTERY_PROTECTION

  if (outOfFuelMessageTrigger)
  {
    if (curOutOfFuelSample < outOfFuelSampleCount - 1)
    {
      d2 = (outOfFuelSamples[curOutOfFuelSample] * outOfFuelVolumePercentage / 100);
      curOutOfFuelSample++;
    }
    else
    {
      outOfFuelMessageTrigger = false;
    }
  }
  else
  {
    d2 = 0;
    curOutOfFuelSample = 0;
  }
#endif


  a = a1 + a2;

  b = b0 * 5 + b1 + b2 / 2 + b3 + b4 + b5 + b6 + b7 + b8 + b9;
  c = c1 + c2 + c3 + c4;
  d = d1 + d2;
# 1541 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
  uint8_t value = constrain(((a * 8 / 10) + (b * 2 / 10) + c + d) * masterVolume / 100 + dacOffset, 0, 255);
  SET_PERI_REG_BITS(RTC_IO_PAD_DAC2_REG, RTC_IO_PDAC2_DAC, value, RTC_IO_PDAC2_DAC_S);


}
# 1554 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
static void IRAM_ATTR rmt_isr_handler(void *arg)
{

  uint32_t intr_st = RMT.int_st.val;

  uint8_t i;
  for (i = 0; i < PWM_CHANNELS_NUM; i++)
  {
    uint8_t channel = PWM_CHANNELS[i];
    uint32_t channel_mask = BIT(channel * 3 + 1);

    if (!(intr_st & channel_mask))
      continue;


    RMT.conf_ch[channel].conf1.rx_en = 0;


    RMT.conf_ch[channel].conf1.mem_owner = RMT_MEM_OWNER_TX;


    volatile rmt_item32_t *item = RMTMEM.chan[channel].data32;
    uint16_t width = 0;

    if (item)
    {
      for (uint8_t idx = 0; idx < 16; idx++)
      {
        if (item[idx].level0 == 1 && item[idx].duration0 >= 500 && item[idx].duration0 <= 2500)
        {
          width = item[idx].duration0;
          break;
        }
        if (item[idx].level1 == 1 && item[idx].duration1 >= 500 && item[idx].duration1 <= 2500)
        {
          width = item[idx].duration1;
          break;
        }
      }
    }

    pwmBuf[i + 1] = width;


    RMT.conf_ch[channel].conf1.mem_wr_rst = 1;


    RMT.conf_ch[channel].conf1.mem_owner = RMT_MEM_OWNER_RX;


    RMT.conf_ch[channel].conf1.rx_en = 1;


    RMT.int_clr.val = channel_mask;
  }
}







void IRAM_ATTR readPpm()
{
  unsigned long timenew = micros();
  unsigned long timediff = timenew - timelast;
  timelast = timenew;

  if (timediff > 2500)
  {
    ppmInp[NUM_OF_PPM_CHL] = ppmInp[NUM_OF_PPM_CHL] + timediff;
    counter = 0;
    if (average == NUM_OF_PPM_AVG)
    {
      for (int i = 0; i < NUM_OF_PPM_CHL + 1; i++)
      {
        ppmBuf[i] = ppmInp[i] / average;
        ppmInp[i] = 0;
      }
      average = 0;
      ready = true;
    }
    average++;
  }
  else
  {
    if (counter < NUM_OF_PPM_CHL)
    {
      ppmInp[counter] = ppmInp[counter] + timediff;
      counter++;
    }
  }
}






#if not defined THIRD_BRAKELIGHT and not defined RZ7886_DRIVER_MODE and not defined SERVOS_HYDRAULIC_EXCAVATOR and not defined SERVOS_KABOLITE_K336_EXCAVATOR
void IRAM_ATTR trailerPresenceSwitchInterrupt()
{
  couplerSwitchInteruptLatch = true;
}
#endif
# 1668 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void IRAM_ATTR onTrailerDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{

#ifdef ESPNOW_DEBUG


  Serial.printf("ESP-NOW data received by peer (trailer) %02x:%02x:%02x:%02x:%02x:%02x : %s\n",
                (unsigned char)mac_addr[0],
                (unsigned char)mac_addr[1],
                (unsigned char)mac_addr[2],
                (unsigned char)mac_addr[3],
                (unsigned char)mac_addr[4],
                (unsigned char)mac_addr[5],
                ESP_NOW_SEND_SUCCESS == status ? "OK" : "FAILED");



#endif
}
# 1695 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void setupMcpwm()
{
#if !defined DISABLE_SERVO_OUTPUTS

  gpio_config_t io_conf;


  io_conf.pin_bit_mask = (1ULL << STEERING_PIN);
  io_conf.mode = GPIO_MODE_OUTPUT;
  io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
  io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io_conf.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&io_conf);


  io_conf.pin_bit_mask = (1ULL << SHIFTING_PIN);
  gpio_config(&io_conf);

#if not defined NEOPIXEL_ON_CH4

  io_conf.pin_bit_mask = (1ULL << COUPLER_PIN);
  gpio_config(&io_conf);
#endif


  io_conf.pin_bit_mask = (1ULL << WINCH_PIN);
  gpio_config(&io_conf);


  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, STEERING_PIN);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, SHIFTING_PIN);
#if not defined NEOPIXEL_ON_CH4
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, COUPLER_PIN);
#endif
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1B, WINCH_PIN);


  mcpwm_config_t pwm_config;
  pwm_config.frequency = SERVO_FREQUENCY;
  pwm_config.cmpr_a = 0;
  pwm_config.cmpr_b = 0;
  pwm_config.counter_mode = MCPWM_UP_COUNTER;
  pwm_config.duty_mode = MCPWM_DUTY_MODE_0;


  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_1, &pwm_config);
#endif
}
# 1752 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void setupMcpwmESC()
{

  escPulseMaxNeutral = pulseZero[3] + escTakeoffPunch;
  escPulseMinNeutral = pulseZero[3] - escTakeoffPunch;

  escPulseMax = pulseZero[3] + escPulseSpan;
  escPulseMin = pulseZero[3] - escPulseSpan + escReversePlus;

#if not defined RZ7886_DRIVER_MODE
  Serial.printf("Standard ESC mode configured. Connect crawler ESC to ESC header. RZ7886 motor driver not usable!\n");

  brakeMargin = 0;


  gpio_config_t io_conf;
  io_conf.pin_bit_mask = (1ULL << ESC_OUT_PIN);
  io_conf.mode = GPIO_MODE_OUTPUT;
  io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
  io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io_conf.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&io_conf);

#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
  io_conf.pin_bit_mask = (1ULL << RZ7886_PIN2);
  gpio_config(&io_conf);
#endif


  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0A, ESC_OUT_PIN);

#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0B, RZ7886_PIN2);
#endif


  mcpwm_config_t pwm_config;
  pwm_config.frequency = 50;
  pwm_config.cmpr_a = 0;
  pwm_config.cmpr_b = 0;
  pwm_config.counter_mode = MCPWM_UP_COUNTER;
  pwm_config.duty_mode = MCPWM_DUTY_MODE_0;


  mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_0, &pwm_config);

#else
  Serial.printf("RZ7886 motor driver mode configured. Don't connect ESC to ESC header!\n");


  gpio_config_t io_conf;
  io_conf.pin_bit_mask = (1ULL << RZ7886_PIN1);
  io_conf.mode = GPIO_MODE_OUTPUT;
  io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
  io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io_conf.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&io_conf);

  io_conf.pin_bit_mask = (1ULL << RZ7886_PIN2);
  gpio_config(&io_conf);


  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0A, RZ7886_PIN1);
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0B, RZ7886_PIN2);


  mcpwm_config_t pwm_config;
  pwm_config.frequency = RZ7886_FREQUENCY;
  pwm_config.cmpr_a = 0;
  pwm_config.cmpr_b = 0;
  pwm_config.counter_mode = MCPWM_UP_COUNTER;
  pwm_config.duty_mode = MCPWM_DUTY_MODE_0;


  mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_0, &pwm_config);
#endif
  Serial.printf("-------------------------------------\n");
}







void setupEspNow()
{

#if defined ENABLE_WIRELESS
  Serial.printf("ENABLE_WIRELESS option enabled\n");


  WiFi.mode(WIFI_AP_STA);


  WiFi.softAP(ssid.c_str(), password.c_str());


  IPAddress IP = WiFi.softAPIP();

  Serial.printf("\nInformations for web configuration via your cell phone or computer *******************************\n");
  Serial.print("SSID: ");
  Serial.println(ssid);
  Serial.print("Password: ");
  Serial.println(password);
  Serial.print("IP address: ");
  Serial.println(IP);

  Serial.printf("\nWiFi Tx Power Level: %u", WiFi.getTxPower());
  WiFi.setTxPower(cpType);
  Serial.printf("\nWiFi Tx Power Level changed to: %u\n\n", WiFi.getTxPower());

  server.begin();


  if (esp_now_init() != ESP_OK)
  {
    Serial.printf("Error initializing ESP-NOW!\n");
    return;
  }


  esp_now_register_send_cb(onTrailerDataSent);


  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  Serial.printf("The following trailers are currently enabled:\n");

  if (useTrailer1)
  {
    memcpy(peerInfo.peer_addr, broadcastAddress1, 6);
    Serial.printf("Trailer 1 MAC address: %02X:%02X:%02X:%02X:%02X:%02X\n", broadcastAddress1[0], broadcastAddress1[1], broadcastAddress1[2], broadcastAddress1[3], broadcastAddress1[4], broadcastAddress1[5]);
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
      Serial.printf("Failed to add peer #1 (1st trailer)\n");
      return;
    }
  }


  if (useTrailer2)
  {
    memcpy(peerInfo.peer_addr, broadcastAddress2, 6);
    Serial.printf("Trailer 2 MAC address: %02X:%02X:%02X:%02X:%02X:%02X\n", broadcastAddress2[0], broadcastAddress2[1], broadcastAddress2[2], broadcastAddress2[3], broadcastAddress2[4], broadcastAddress2[5]);
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
      Serial.printf("Failed to add peer #2 (2nd trailer)\n");
      return;
    }
  }


  if (useTrailer3)
  {
    memcpy(peerInfo.peer_addr, broadcastAddress3, 6);
    Serial.printf("Trailer 3 MAC address: %02X:%02X:%02X:%02X:%02X:%02X\n", broadcastAddress3[0], broadcastAddress3[1], broadcastAddress3[2], broadcastAddress3[3], broadcastAddress3[4], broadcastAddress3[5]);
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
      Serial.printf("Failed to add peer #3 (3rd trailer)\n");
      return;
    }
  }
#else
  Serial.printf("ENABLE_WIRELESS option disabled, no WiFi configuration or ESP-Now Trailer!\n");
#endif
  Serial.printf("-------------------------------------\n");
}







void setupBattery()
{
#if defined BATTERY_PROTECTION

  Serial.printf("Battery voltage: %.2f V\n", batteryVolts());
  Serial.printf("Cutoff voltage per cell: %.2f V\n", CUTOFF_VOLTAGE);
  Serial.printf("Fully charged voltage per cell: %.2f V\n", FULLY_CHARGED_VOLTAGE);

#define CELL_SETPOINT (CUTOFF_VOLTAGE - ((FULLY_CHARGED_VOLTAGE - CUTOFF_VOLTAGE) / 2))

  if (batteryVolts() <= CELL_SETPOINT * 2)
    numberOfCells = 1;
  if (batteryVolts() > CELL_SETPOINT * 2)
    numberOfCells = 2;
  if (batteryVolts() > CELL_SETPOINT * 3)
    numberOfCells = 3;
  if (batteryVolts() > FULLY_CHARGED_VOLTAGE * 3)
    numberOfCells = 4;
  batteryCutoffvoltage = CUTOFF_VOLTAGE * numberOfCells;
  if (numberOfCells > 1 && numberOfCells < 4)
  {
    Serial.printf("Number of cells: %i (%iS battery detected) Based on setpoint: %.2f V\n", numberOfCells, numberOfCells, (CELL_SETPOINT * numberOfCells));
    Serial.printf("Battery cutoff voltage: %.2f V (%i * %.2f V) \n", batteryCutoffvoltage, numberOfCells, CUTOFF_VOLTAGE);
    for (uint8_t beeps = 0; beeps < numberOfCells; beeps++)
    {
      tone(26, 3000, 4);
      delay(200);
    }
  }
  else
  {
    Serial.printf("Error, no valid battery detected! Only 2S & 3S batteries are supported!\n");
    Serial.printf("REMOVE BATTERY, CONTROLLER IS LOCKED = 2 FAST FLASHES!\n");
    bool locked = true;
    for (uint8_t beeps = 0; beeps < 10; beeps++)
    {
      tone(26, 3000, 4);
      delay(30);
    }
    while (locked)
    {

      indicatorL.flash(70, 75, 500, 2);
      indicatorR.flash(70, 75, 500, 2);
      serialInterface();
      webInterface();
      rtc_wdt_feed();
    }
  }
#else
  Serial.printf("Warning, BATTERY_PROTECTION disabled! ESC with low discharge protection required!\n");
#endif
  Serial.printf("-------------------------------------\n");
}







void setupEeprom()
{
#if defined ENABLE_WIRELESS
  EEPROM.begin(EEPROM_SIZE);
#if defined ERASE_EEPROM_ON_BOOT
  eepromErase();
#endif
  eepromInit();
  eepromRead();
  selectedVehicle = VEHICLE_NAME;
  Serial.print("current eeprom_id: ");
  Serial.println(EEPROM.read(adr_eprom_init));
  Serial.println("change it for default value upload!\n");
  eepromDebugRead();
#endif
}







void setupNeopixel()
{
#ifdef NEOPIXEL_ENABLED
  FastLED.addLeds<NEOPIXEL, RGB_LEDS_PIN>(rgbLEDs, NEOPIXEL_COUNT);
  FastLED.setCorrection(TypicalLEDStrip);
  FastLED.setBrightness(NEOPIXEL_BRIGHTNESS);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_POWER_MILLIAMPS);
#endif
}







void setup()
{

  disableCore0WDT();



  rtc_wdt_protect_off();
  rtc_wdt_set_length_of_reset_signal(RTC_WDT_SYS_RESET_SIG, RTC_WDT_LENGTH_3_2us);
  rtc_wdt_set_stage(RTC_WDT_STAGE0, RTC_WDT_STAGE_ACTION_RESET_SYSTEM);
  rtc_wdt_set_time(RTC_WDT_STAGE0, 10000);
  rtc_wdt_enable();

  rtc_wdt_protect_on();


  Serial.begin(115200, SERIAL_8N1, DEBUG_RX, DEBUG_TX);


  battery.attach(BATTERY_DETECT_PIN);


  delay(1000);
  Serial.printf("\n**************************************************************************************************\n");
  Serial.printf("TheDIYGuy999 RC engine sound & light controller for ESP32 software version %s\n", codeVersion);
  Serial.printf("https://github.com/TheDIYGuy999/Rc_Engine_Sound_ESP32\n");
  Serial.printf("Please read carefully: https://github.com/TheDIYGuy999/Rc_Engine_Sound_ESP32/blob/master/README.md\n");
  Serial.printf("XTAL Frequency: %i MHz, CPU Clock: %i MHz, APB Bus Clock: %i Hz\n", getXtalFrequencyMhz(), getCpuFrequencyMhz(), getApbFrequency());
  Serial.printf("Internal RAM size: %i Byte, Free: %i Byte\n", ESP.getHeapSize(), ESP.getFreeHeap());
  Serial.printf("WiFi MAC address: %s\n", WiFi.macAddress().c_str());
  for (uint8_t coreNum = 0; coreNum < 2; coreNum++)
  {
    uint8_t resetReason = rtc_get_reset_reason(coreNum);
    if (resetReason <= (sizeof(RESET_REASONS) / sizeof(RESET_REASONS[0])))
    {
      Serial.printf("Core %i reset reason: %i: %s\n", coreNum, rtc_get_reset_reason(coreNum), RESET_REASONS[resetReason - 1]);
    }
  }
  Serial.printf("**************************************************************************************************\n\n");


  setupEeprom();

#if defined BATTERY_PROTECTION
  Serial.printf("Battery protection calibration data: ----\n");
  Serial.printf("RESISTOR_TO_BATTTERY_PLUS: %i Ω\n", RESISTOR_TO_BATTTERY_PLUS);
  Serial.printf("RESISTOR_TO_GND: %i Ω\n", RESISTOR_TO_GND);
  Serial.printf("DIODE_DROP: %.2f V\n", DIODE_DROP);
#endif

  Serial.printf("\nESC calibration data: ----\n");
  Serial.printf("ESC pulse span: %i (Used to adjust the top speed: 500 = full ESC power, 1000 = half ESC power etc.)\n", escPulseSpan);
  Serial.printf("ESC takeoff punch: %i (Usually 0. Enlarge it up to about 150, if your motor is too weak around neutral.)\n", escTakeoffPunch);
  Serial.printf("ESC reverse plus: %i (Usually 0. Enlarge it up to about 220, if your reverse speed is too slow.)\n", escReversePlus);
  Serial.printf("ESC ramp time for crawler mode: %i (about 10 - 15), less = more direct control = less virtual inertia)\n", crawlerEscRampTime);
  Serial.printf("**************************************************************************************************\n\n");
  Serial.printf("Selected vehicle: %s\n\n", VEHICLE_NAME);




  if (xPwmSemaphore == NULL)
  {
    xPwmSemaphore = xSemaphoreCreateMutex();
    if ((xPwmSemaphore) != NULL)
      xSemaphoreGive((xPwmSemaphore));
  }

  if (xRpmSemaphore == NULL)
  {
    xRpmSemaphore = xSemaphoreCreateMutex();
    if ((xRpmSemaphore) != NULL)
      xSemaphoreGive((xRpmSemaphore));
  }


  pinMode(COMMAND_RX, INPUT_PULLDOWN);

#if not defined THIRD_BRAKELIGHT and not defined RZ7886_DRIVER_MODE
  pinMode(COUPLER_SWITCH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(COUPLER_SWITCH_PIN), trailerPresenceSwitchInterrupt, CHANGE);
#endif


  headLight.begin(HEADLIGHT_PIN, 15, 20000);
  tailLight.begin(TAILLIGHT_PIN, 2, 20000);
  indicatorL.begin(INDICATOR_LEFT_PIN, 3, 20000);
  indicatorR.begin(INDICATOR_RIGHT_PIN, 4, 20000);
  fogLight.begin(FOGLIGHT_PIN, 5, 20000);
  reversingLight.begin(REVERSING_LIGHT_PIN, 6, 20000);
  roofLight.begin(ROOFLIGHT_PIN, 7, 20000);

#if not defined SPI_DASHBOARD
  sideLight.begin(SIDELIGHT_PIN, 8, 20000);
  beaconLight1.begin(BEACON_LIGHT1_PIN, 9, 20000);
  beaconLight2.begin(BEACON_LIGHT2_PIN, 10, 20000);
#endif

#if defined THIRD_BRAKELIGHT and not defined RZ7886_DRIVER_MODE and not defined SERVOS_HYDRAULIC_EXCAVATOR and not defined SERVOS_KABOLITE_K336_EXCAVATOR
  brakeLight.begin(BRAKELIGHT_PIN, 11, 20000);
#endif
  cabLight.begin(CABLIGHT_PIN, 12, 20000);

#if not defined SPI_DASHBOARD
  shakerMotor.begin(SHAKER_MOTOR_PIN, 13, 20000);
#endif


  setupEspNow();


  setupBattery();

#if defined SPI_DASHBOARD

  Serial.printf("SPI_DASHBOARD enabled. Pins 18 (sidelights), 19 (beacon2), 21 (beacon1), 23 (shaker) not usable!\n");
  Serial.printf("-------------------------------------\n");
  dashboard.init(dashRotation);
#endif


  setupNeopixel();
  liveLightOutputsReady = true;


  indicatorL.on();
  indicatorR.on();

#if defined SBUS_COMMUNICATION
  if (MAX_RPM_PERCENTAGE > maxSbusRpmPercentage)
    MAX_RPM_PERCENTAGE = maxSbusRpmPercentage;
  sBus.begin(COMMAND_RX, COMMAND_TX, sbusInverted, sbusBaud);
  setupMcpwm();

#elif defined IBUS_COMMUNICATION
  if (MAX_RPM_PERCENTAGE > maxIbusRpmPercentage)
    MAX_RPM_PERCENTAGE = maxIbusRpmPercentage;
  iBus.begin(Serial2, IBUSBM_NOTIMER, COMMAND_RX, COMMAND_TX);
  setupMcpwm();

#elif defined PPM_COMMUNICATION
  if (MAX_RPM_PERCENTAGE > maxPpmRpmPercentage)
    MAX_RPM_PERCENTAGE = maxPpmRpmPercentage;
  attachInterrupt(digitalPinToInterrupt(COMMAND_RX), readPpm, RISING);
  setupMcpwm();

#elif defined SUMD_COMMUNICATION

  if (MAX_RPM_PERCENTAGE > maxSumdRpmPercentage)
    MAX_RPM_PERCENTAGE = maxSumdRpmPercentage;
  sumd.begin(COMMAND_RX);
  setupMcpwm();

#else

#define PWM_COMMUNICATION 
#undef NEOPIXEL_ENABLED
#undef NEOPIXEL_ON_CH4
  failSafe = true;
  if (MAX_RPM_PERCENTAGE > maxPwmRpmPercentage)
    MAX_RPM_PERCENTAGE = maxPwmRpmPercentage;
  for (uint8_t i = 0; i < PWM_CHANNELS_NUM; i++)
  {
    pinMode(PWM_PINS[i], INPUT_PULLDOWN);
  }

  uint8_t i;



  for (i = 0; i < PWM_CHANNELS_NUM; i++)
  {
    uint8_t channel = PWM_CHANNELS[i];
    gpio_num_t pin = (gpio_num_t)PWM_PINS[i];


    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&io_conf);


    rmt_config_t rmt_rx = RMT_DEFAULT_CONFIG_RX(pin, (rmt_channel_t)channel);
    rmt_rx.clk_div = RMT_RX_CLK_DIV;
    rmt_rx.mem_block_num = 1;
    rmt_rx.rx_config.idle_threshold = RMT_RX_MAX_US;
    rmt_rx.rx_config.filter_en = true;
    rmt_rx.rx_config.filter_ticks_thresh = 100;
    rmt_config(&rmt_rx);

    esp_err_t err = rmt_driver_install(rmt_rx.channel, 2048, 0);
    if (err != ESP_OK)
    {
      Serial.printf("RMT driver install failed for channel %d: %d\n", channel, err);
    }
    else
    {
      if (rmt_get_ringbuf_handle(rmt_rx.channel, &pwmRingbuf[i]) != ESP_OK)
      {
        Serial.printf("RMT ringbuf handle failed for channel %d\n", channel);
      }
      rmt_rx_start(rmt_rx.channel, true);
    }
  }



#endif


  maxSampleInterval = 4000000 / sampleRate;
  minSampleInterval = 4000000 / sampleRate * 100 / MAX_RPM_PERCENTAGE;


  timelast = micros();
  timelastloop = timelast;


  TaskHandle_t Task1;

  xTaskCreatePinnedToCore(
      Task1code,
      "Task1",
      8192,
      NULL,
      1,
      &Task1,
      0);




  dacWrite(DAC1, 0);
  dacWrite(DAC2, 0);


  variableTimer = timerBegin(0, 20, true);
  timerAttachInterrupt(variableTimer, &variablePlaybackTimer, true);
  timerAlarmWrite(variableTimer, variableTimerTicks, true);
  timerAlarmEnable(variableTimer);


  fixedTimer = timerBegin(1, 20, true);
  timerAttachInterrupt(fixedTimer, &fixedPlaybackTimer, true);
  timerAlarmWrite(fixedTimer, fixedTimerTicks, true);
  timerAlarmEnable(fixedTimer);


  while (millis() <= 1000)
    ;


#if defined SBUS_COMMUNICATION
  sbusInit = false;
  Serial.printf("Initializing SBUS (sbusInverted = %s, needs to be true for most standard radios) ...\n", sbusInverted ? "true" : "false");
  Serial.printf("(Make sure radio and receiver are connected, turned on, bound and configured for SBUS output.)\n");
  while (!sbusInit)
  {
    readSbusCommands();
    indicatorL.flash(70, 75, 500, 3);
    indicatorR.flash(70, 75, 500, 3);
    serialInterface();
    webInterface();
    rtc_wdt_feed();
  }
  Serial.printf("... SBUS initialization succesful!\n");

#elif defined IBUS_COMMUNICATION
  ibusInit = false;
  Serial.printf("Initializing IBUS ...\n");
  Serial.printf("(Make sure radio and receiver are connected, turned on, bound and configured for IBUS output.)\n");
  while (!ibusInit)
  {
    readIbusCommands();
    indicatorL.flash(70, 75, 500, 3);
    indicatorR.flash(70, 75, 500, 3);
    serialInterface();
    webInterface();
    rtc_wdt_feed();
  }
  Serial.printf("... IBUS initialization succesful!\n");

#elif defined SUMD_COMMUNICATION
  SUMD_init = false;
  Serial.printf("Initializing SUMD ...\n");
  Serial.printf("(Make sure radio and receiver are connected, turned on, bound and configured for SUMD output.)\n");
  while (!SUMD_init)
  {
    readSumdCommands();
    indicatorL.flash(70, 75, 500, 3);
    indicatorR.flash(70, 75, 500, 3);
    serialInterface();
    webInterface();
    rtc_wdt_feed();
  }
  Serial.printf("... SUMD initialization succesful!\n");

#elif defined PPM_COMMUNICATION
  readPpmCommands();
#else

  readPwmSignals();
  Serial.printf("... PWM communication mode active.\n");
#endif
  Serial.printf("-------------------------------------\n");


  for (uint8_t i = 1; i < PULSE_ARRAY_SIZE; i++)
  {
    pulseZero[i] = 1500;


    pulseMaxNeutral[i] = pulseZero[i] + pulseNeutral;
    pulseMinNeutral[i] = pulseZero[i] - pulseNeutral;
    pulseMax[i] = pulseZero[i] + pulseSpan;
    pulseMin[i] = pulseZero[i] - pulseSpan;
    pulseMaxLimit[i] = pulseZero[i] + pulseLimit;
    pulseMinLimit[i] = pulseZero[i] - pulseLimit;
  }


  setupMcpwmESC();


#ifdef WEMOS_D1_MINI_ESP32
  noCabLights = true;
#endif
}







static unsigned long dacOffsetMicros;
boolean dacInit;

void dacOffsetFade()
{
  if (!dacInit)
  {
    if (micros() - dacOffsetMicros > 100)
    {
      dacOffsetMicros = micros();
      dacOffset++;
      if (dacOffset == 128)
        dacInit = true;
    }
  }
}







void readPwmSignals()
{

  static uint32_t lastFrameTime = millis();
  static uint32_t lastValidPulse[PWM_CHANNELS_NUM] = {0};
  static bool pulseReceived[PWM_CHANNELS_NUM] = {false};
  const uint32_t pwmSignalTimeout = 200;

  if (millis() - lastFrameTime > 20)
  {
    const uint32_t now = millis();





    for (uint8_t i = 0; i < PWM_CHANNELS_NUM; i++)
    {
      if (pwmRingbuf[i] != NULL)
      {
        while (true)
        {
          size_t item_size = 0;
          rmt_item32_t *items = (rmt_item32_t *)xRingbufferReceive(pwmRingbuf[i], &item_size, 0);
          if (items == NULL)
            break;

          uint16_t width = 0;
          uint16_t item_count = item_size / sizeof(rmt_item32_t);
          for (uint16_t idx = 0; idx < item_count; idx++)
          {
            if (items[idx].level0 == 1 && items[idx].duration0 >= 500 && items[idx].duration0 <= 2500)
            {
              width = items[idx].duration0;
            }
            else if (items[idx].level1 == 1 && items[idx].duration1 >= 500 && items[idx].duration1 <= 2500)
            {
              width = items[idx].duration1;
            }
          }
          if (width > 500 && width < 2500)
          {
            pwmBuf[i + 1] = width;
            lastValidPulse[i] = now;
            pulseReceived[i] = true;
          }
          vRingbufferReturnItem(pwmRingbuf[i], (void *)items);
        }
      }

      if (pulseReceived[i] && now - lastValidPulse[i] < pwmSignalTimeout)
      {
        pulseWidthRaw[i + 1] = pwmBuf[i + 1];
      }
      else
      {
        pulseReceived[i] = false;
        pwmBuf[i + 1] = 0;
        pulseWidthRaw[i + 1] = 0;
      }
    }


    processRawChannels();


    failSafe = (pulseWidthRaw[3] < 500 || pulseWidthRaw[3] > 2500);
    failsafeRcSignals();

    lastFrameTime = millis();
  }
}







void readPpmCommands()
{



  pulseWidthRaw[1] = ppmBuf[STEERING - 1];
  pulseWidthRaw[2] = ppmBuf[GEARBOX - 1];
  pulseWidthRaw[3] = ppmBuf[THROTTLE - 1];
  pulseWidthRaw[4] = ppmBuf[HORN - 1];
  pulseWidthRaw[5] = ppmBuf[FUNCTION_R - 1];
  pulseWidthRaw[6] = ppmBuf[FUNCTION_L - 1];
  pulseWidthRaw[7] = ppmBuf[POT2 - 1];
  pulseWidthRaw[8] = ppmBuf[MODE1 - 1];


  processRawChannels();


  failSafe = (pulseWidthRaw[3] < 500 || pulseWidthRaw[3] > 2500);
  failsafeRcSignals();
}







void readSbusCommands()
{


  static unsigned long lastSbusFailsafe;


#if not defined EMBEDDED_SBUS
  if (sBus.read(&SBUSchannels[0], &SBUSfailSafe, &SBUSlostFrame))
  {
#else
  if (sBus.read() && !sBus.failsafe() && !sBus.lost_frame())
  {
#endif
    sbusInit = true;
    lastSbusFailsafe = millis();
  }


#if not defined EMBEDDED_SBUS
  if (millis() - lastSbusFailsafe > sbusFailsafeTimeout && !SBUSfailSafe && !SBUSlostFrame)
  {
#else
  if (millis() - lastSbusFailsafe > sbusFailsafeTimeout)
  {
#endif
    failSafe = true;
  }
  else
    failSafe = false;




  if (!failSafe)
  {
#if defined EMBEDDED_SBUS
    SBUSchannels = sBus.ch();
#endif
    pulseWidthRaw[1] = map(SBUSchannels[STEERING - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[2] = map(SBUSchannels[GEARBOX - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[3] = map(SBUSchannels[THROTTLE - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[4] = map(SBUSchannels[HORN - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[5] = map(SBUSchannels[FUNCTION_R - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[6] = map(SBUSchannels[FUNCTION_L - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[7] = map(SBUSchannels[POT2 - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[8] = map(SBUSchannels[MODE1 - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[9] = map(SBUSchannels[MODE2 - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[10] = map(SBUSchannels[MOMENTARY1 - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[11] = map(SBUSchannels[HAZARDS - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[12] = map(SBUSchannels[INDICATOR_LEFT - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[13] = map(SBUSchannels[INDICATOR_RIGHT - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[14] = map(SBUSchannels[CH_14 - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[15] = map(SBUSchannels[CH_15 - 1], 172, 1811, 1000, 2000);
    pulseWidthRaw[16] = map(SBUSchannels[CH_16 - 1], 172, 1811, 1000, 2000);
  }

  if (sbusInit)
  {

    processRawChannels();


    failsafeRcSignals();
  }
}
# 2574 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void loopIbus()
{

  static unsigned long lastIbusRead;
  static uint16_t iBusReadCycles;
  if (millis() - lastIbusRead > 5)
  {
    lastIbusRead = millis();
    iBus.loop();
    if (iBusReadCycles < 100)
      iBusReadCycles++;
    else
      ibusInit = true;
  }
}


void readIbusCommands()
{


  loopIbus();





  pulseWidthRaw[1] = iBus.readChannel(STEERING - 1);
  pulseWidthRaw[2] = iBus.readChannel(GEARBOX - 1);
  pulseWidthRaw[3] = iBus.readChannel(THROTTLE - 1);
  pulseWidthRaw[4] = iBus.readChannel(HORN - 1);
  pulseWidthRaw[5] = iBus.readChannel(FUNCTION_R - 1);
  pulseWidthRaw[6] = iBus.readChannel(FUNCTION_L - 1);
  pulseWidthRaw[7] = iBus.readChannel(POT2 - 1);
  pulseWidthRaw[8] = iBus.readChannel(MODE1 - 1);
  pulseWidthRaw[9] = iBus.readChannel(MODE2 - 1);
  pulseWidthRaw[10] = iBus.readChannel(MOMENTARY1 - 1);
  pulseWidthRaw[11] = iBus.readChannel(HAZARDS - 1);
  pulseWidthRaw[12] = iBus.readChannel(INDICATOR_LEFT - 1);
  pulseWidthRaw[13] = iBus.readChannel(INDICATOR_RIGHT - 1);
  pulseWidthRaw[14] = iBus.readChannel(CH_14 - 1);
  pulseWidthRaw[15] = iBus.readChannel(CH_15 - 1);
  pulseWidthRaw[16] = iBus.readChannel(CH_16 - 1);

  if (ibusInit)
  {

    processRawChannels();
  }
}






void readSumdCommands()
{
#if defined SUMD_COMMUNICATION



  if (sumd.read(SUMDchannels, &SUMD_failsafe, &SUMD_frame_lost) == 0)
  {
    SUMD_init = true;
  }


  pulseWidthRaw[1] = map(SUMDchannels[STEERING - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[2] = map(SUMDchannels[GEARBOX - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[3] = map(SUMDchannels[THROTTLE - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[4] = map(SUMDchannels[HORN - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[5] = map(SUMDchannels[FUNCTION_R - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[6] = map(SUMDchannels[FUNCTION_L - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[7] = map(SUMDchannels[POT2 - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[8] = map(SUMDchannels[MODE1 - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[9] = map(SUMDchannels[MODE2 - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[10] = map(SUMDchannels[MOMENTARY1 - 1], 1100, 1900, 1000, 2000);
  pulseWidthRaw[11] = map(SUMDchannels[HAZARDS - 1], 1100, 1900, 1000, 2000);


  if (SUMD_failsafe)
  {
    failSafe = true;
  }
  else
    failSafe = false;

  if (SUMD_init)
  {

    processRawChannels();


    failsafeRcSignals();
  }
#endif
}







void processRawChannels()
{

  static unsigned long lastOutOfRangeMillis;
  static int channel;
  static bool exThrottlePrint;
  static bool exSteeringPrint;

#ifdef TRACKED_MODE
  if (channelAutoZero[3])
    channelAutoZero[2] = true;
#endif

#ifdef AIRPLANE_MODE
  channelAutoZero[3] = false;
#endif

  if (millis() - lastOutOfRangeMillis > 500)
  {
    for (uint8_t i = 1; i < PULSE_ARRAY_SIZE; i++)
    {


      if (channelAutoZero[i] && !autoZeroDone && (pulseWidthRaw[i] > 1650 || pulseWidthRaw[i] < 1350))
      {
        channel = i;
        Serial.printf(" CH%i: signal out of auto calibration range, check transmitter & receiver!\n", channel);
        channelZero();
        lastOutOfRangeMillis = millis();
        i--;
        return;
      }


#ifdef EXPONENTIAL_THROTTLE
      if (!exThrottlePrint)
      {
        Serial.printf("EXPONENTIAL_THROTTLE mode enabled\n");
        exThrottlePrint = true;
      }
      if (i == 3)
      {
        pulseWidthRaw2[i] = reMap(curveExponentialThrottle, pulseWidthRaw[i]);
      }
      else
      {
        pulseWidthRaw2[i] = pulseWidthRaw[i];
      }
#else
      pulseWidthRaw2[i] = pulseWidthRaw[i];
#endif


#ifdef EXPONENTIAL_STEERING
      if (!exSteeringPrint)
      {
        Serial.printf("EXPONENTIAL_STEERING mode enabled\n");
        exSteeringPrint = true;
      }
      if (i == 1)
      {
        pulseWidthRaw2[i] = reMap(curveExponentialThrottle, pulseWidthRaw[i]);
      }
      else
      {
        pulseWidthRaw2[i] = pulseWidthRaw[i];
      }
#else
      pulseWidthRaw2[i] = pulseWidthRaw[i];
#endif


      if (channelReversed[i])
        pulseWidthRaw3[i] = map(pulseWidthRaw2[i], 0, 3000, 3000, 0);
      else
        pulseWidthRaw3[i] = pulseWidthRaw2[i];


      if (channelAutoZero[i] && !autoZeroDone && pulseWidthRaw3[i] > pulseMinValid && pulseWidthRaw3[i] < pulseMaxValid)
        pulseOffset[i] = 1500 - pulseWidthRaw3[i];


      if (pulseWidthRaw3[i] > pulseMaxValid || pulseWidthRaw3[i] < pulseMinValid)
        pulseWidthRaw3[i] = pulseZero[i];


      if (pulseWidthRaw3[i] > 2000)
        pulseWidthRaw3[i] = 2000;
      if (pulseWidthRaw3[i] < 1000)
        pulseWidthRaw3[i] = 1000;


      pulseWidthRaw3[i] += pulseOffset[i];
      if (!autoZeroDone)
      {
        if (i == 1)
          Serial.printf("\nTransmitter channel offsets (calculated, if channelAutoZero[] = true):\n");
        if (channelAutoZero[i])
          Serial.printf(" CH%i: %i µs\n", i, pulseOffset[i]);
      }


      if (i == PULSE_ARRAY_SIZE - 1)
        autoZeroDone = true;
    }
  }

  if (!autoZeroDone)
  {
    indicatorL.flash(140, 150, 500, channel);
    indicatorR.flash(140, 150, 500, channel);
  }

#if defined CHANNEL_AVERAGING
  uint16_t n = 4;
  static bool initDone = false;
  static uint32_t smoothed[PULSE_ARRAY_SIZE];
  static unsigned long averagingMillis = millis();

  if (millis() - averagingMillis > 15)
  {
    averagingMillis = millis();
    for (uint8_t i = 1; i < PULSE_ARRAY_SIZE; i++)
    {
      if (initDone)
      {
        smoothed[i] = (smoothed[i] * (n - 1) + pulseWidthRaw3[i]) / n;
        pulseWidth[i] = smoothed[i];
      }
      else
      {
        smoothed[i] = pulseWidthRaw3[i];
        pulseWidth[i] = pulseWidthRaw3[i];
        if (i >= PULSE_ARRAY_SIZE - 1)
          initDone = true;
      }
    }
  }
#else
  for (uint8_t i = 1; i < PULSE_ARRAY_SIZE; i++)
  {
    pulseWidth[i] = pulseWidthRaw3[i];
  }
#endif

#if defined EXCAVATOR_MODE


  uint16_t pulseWidthTemp = 1500;

  if (pulseWidth[10] > 1800)
  {
    pulseWidthTemp = pulseWidth[2];
    pulseWidth[2] = pulseWidth[5];
    pulseWidth[5] = pulseWidthTemp;
  }
#endif


#ifdef CHANNEL_DEBUG
  static unsigned long printChannelMillis;
  if (millis() - printChannelMillis > 1000 && autoZeroDone)
  {
    printChannelMillis = millis();

    Serial.printf("CHANNEL_DEBUG:\n");
    for (uint8_t channelNum = 1; channelNum < PULSE_ARRAY_SIZE; channelNum++)
    {
      Serial.printf(" CH%i: %i µs\n", channelNum, pulseWidth[channelNum]);
    }
    Serial.printf("Throttle: %i/%i\n", currentThrottle, maxRpm);
    Serial.printf("States:\n");
    Serial.printf(" MODE1:            %s\n", mode1 ? "true" : "false");
    Serial.printf(" MODE2:            %s\n", mode2 ? "true" : "false");
    Serial.printf(" MOMENTARY1:       %s\n", momentary1 ? "true" : "false");
    Serial.printf(" HAZARDS:          %s\n", hazard ? "true" : "false");
    Serial.printf(" INDICATOR_LEFT:   %s\n", indicatorLon ? "true" : "false");
    Serial.printf(" INDICATOR_RIGHT:  %s\n", indicatorRon ? "true" : "false");
#if not defined EMBEDDED_SBUS
    Serial.printf(" SBUS Failsafe:    %s\n", SBUSfailSafe ? "true" : "false");
    Serial.printf(" SBUS Lost frames: %s\n", SBUSlostFrame ? "true" : "false");
#endif
    Serial.printf(" Failsafe state:   %s\n", failSafe ? "true" : "false");
    Serial.printf("Misc:\n");
    Serial.printf(" MAX_RPM_PERCENTAGE: %i\n", MAX_RPM_PERCENTAGE);
    Serial.printf(" loopTime:           %i\n", loopTime);
    Serial.printf("-----------------------------------\n");
  }
#endif
}


void channelZero()
{
  for (uint8_t i = 1; i < PULSE_ARRAY_SIZE; i++)
  {
    pulseWidth[i] = 1500;
  }
}







void failsafeRcSignals()
{


  if (failSafe)
  {
    for (uint8_t i = 1; i < PULSE_ARRAY_SIZE; i++)
    {
      if (i != 1 && i != 2 && i != 8 && i != 9)
        pulseWidth[i] = pulseZero[i];
    }
  }
}







bool beaconControl(uint8_t pulses)
{
# 2919 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
  static unsigned long pulseMillis;
  static unsigned long pulseWidth = CH3L;
  static uint8_t i;

  if (millis() - pulseMillis > 40)
  {
    pulseMillis = millis();
    if (pulseWidth == CH3L)
    {
      pulseWidth = CH3R;
    }
    else
    {
      pulseWidth = CH3L;
      i++;
    }
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, pulseWidth);
  }

  if (i >= pulses)
  {
    i = 0;
    return true;
  }
  else
    return false;
}
# 2954 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void mcpwmOutput()
{
#if !defined DISABLE_SERVO_OUTPUTS
#if not defined SERVOS_EXCAVATOR && not defined SERVOS_EXCAVATOR_1060_ESC && not defined SERVOS_HYDRAULIC_EXCAVATOR && not defined SERVOS_WB_EXCAVATOR && not defined SERVOS_KABOLITE_K336_EXCAVATOR && not defined SERVOS_CRANE

  if (autoZeroDone)
  {


    uint16_t steeringServoMicros;
    static uint16_t steeringServoMicrosDelayed = CH1C;
    static unsigned long steeringDelayMicros;
    int16_t steeringDeviation = 1;
    if (micros() - steeringDelayMicros > STEERING_RAMP_TIME)
    {


      steeringDeviation = (micros() - steeringDelayMicros) - STEERING_RAMP_TIME;
      steeringDeviation = constrain(steeringDeviation, 1, 10);
      steeringDelayMicros = micros();

      if (pulseWidth[1] < 1500)
        steeringServoMicros = map(pulseWidth[1], 1000, 1500, CH1L, CH1C);
      else if (pulseWidth[1] > 1500)
        steeringServoMicros = map(pulseWidth[1], 1500, 2000, CH1C, CH1R);
      else
        steeringServoMicros = CH1C;
      if (steeringServoMicrosDelayed < steeringServoMicros)
        steeringServoMicrosDelayed += steeringDeviation;
      if (steeringServoMicrosDelayed > steeringServoMicros)
        steeringServoMicrosDelayed -= steeringDeviation;
      steeringServoMicrosDelayed = constrain(steeringServoMicrosDelayed, min(CH1L, CH1R), max(CH1L, CH1R));


      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, steeringServoMicrosDelayed);
    }


    static uint16_t shiftingServoMicros;
#if not defined MODE1_SHIFTING
    if (selectedGear == 1)
      shiftingServoMicros = CH2L;
    if (selectedGear == 2)
      shiftingServoMicros = CH2C;
    if (selectedGear >= 3)
      shiftingServoMicros = CH2R;
#else
#undef TRANSMISSION_NEUTRAL
    if (currentSpeed > 50 && currentSpeed < 150)
    {
      if (!mode1)
      {
        shiftingServoMicros = CH2L;
        lowRange = true;
      }
      else
      {
        shiftingServoMicros = CH2C;
        lowRange = false;
      }
    }
#endif
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, shiftingServoMicros);


#if defined NO_WINCH_DELAY
    uint16_t winchDelayTarget = 0;
#else
    uint16_t winchDelayTarget = 6000;
#endif

#if defined MODE2_WINCH
    static uint16_t winchServoMicrosTarget = CH3C;
    static uint16_t winchServoMicros = CH3C;
    static unsigned long winchDelayMicros;
    if (micros() - winchDelayMicros > winchDelayTarget)
    {
      winchDelayMicros = micros();
      if (winchPull)
        winchServoMicrosTarget = CH3L;
      else if (winchRelease)
        winchServoMicrosTarget = CH3R;
      else
        winchServoMicrosTarget = CH3C;
      if (winchServoMicros < winchServoMicrosTarget)
        winchServoMicros++;
      if (winchServoMicros > winchServoMicrosTarget)
        winchServoMicros--;
    }
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, winchServoMicros);
#endif


#if defined MODE2_HYDRAULIC

    static uint16_t rampsServoMicrosTarget = CH3C;
    static uint16_t rampsServoMicros = CH3C;
    static unsigned long rampsDelayMicros;

    unsigned long rampsDelayMicrosTarget = map(abs(winchSpeed), 1, 100, 30000, 2000);



    if (micros() - rampsDelayMicros > rampsDelayMicrosTarget)
    {
      rampsDelayMicros = micros();

      if (winchSpeed > 1)
        rampsServoMicrosTarget = CH3L;
      else if (winchSpeed < -1)
        rampsServoMicrosTarget = CH3R;
      else
        rampsServoMicrosTarget = rampsServoMicros;


      if (rampsServoMicros < rampsServoMicrosTarget)
        rampsServoMicros++;
      if (rampsServoMicros > rampsServoMicrosTarget)
        rampsServoMicros--;
    }
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, rampsServoMicros);
#endif


#if defined CH3_BEACON


    static bool blueLightInit;
    if (!blueLightInit)
    {
      if (beaconControl(5))
        blueLightInit = true;
    }


    static uint16_t beaconServoMicros;
    static bool lockRotating, lockOff;
    if (blueLightInit)
    {
      if (blueLightTrigger && !lockRotating)
      {
        if (beaconControl(1))
        {
          lockRotating = true;
          lockOff = false;
        }
      }
      if (!blueLightTrigger && !lockOff && lockRotating)
      {
        if (beaconControl(4))
        {
          lockOff = true;
          lockRotating = false;
        }
      }
    }
#endif


#if not defined CH4_FAN
    static uint16_t couplerServoMicros;
    if (unlock5thWheel)
      couplerServoMicros = CH4R;
    else
      couplerServoMicros = CH4L;
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, couplerServoMicros);

#else

    static uint16_t EngineFanRpm;

    if (engineStart || engineRunning)
      EngineFanRpm = map(currentRpm, 0, 500, CH4L, CH4R);
    else
      EngineFanRpm = 1500;
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, EngineFanRpm);
#endif
  }


  static unsigned long printServoMillis;
#ifdef SERVO_DEBUG
  if (millis() - printServoMillis > 1000)
  {
    printServoMillis = millis();

    Serial.printf("SERVO_DEBUG:\n");
    Serial.printf("CH1 (steering) :  %i µS, %.2f°\n", steeringServoMicrosDelayed, us2degree(steeringServoMicrosDelayed));
    Serial.printf("CH2 (shifting) :  %i µS, %.2f°\n", shiftingServoMicros, us2degree(shiftingServoMicros));

#if defined MODE2_WINCH
    Serial.printf("CH3 (winch)    :  %i µS, %f°\n", winchServoMicros, us2degree(winchServoMicros));
#endif

#if defined CH3_BEACON
    Serial.printf("CH3 (beacon)    :  %i µS, %f°\n", beaconServoMicros, us2degree(beaconServoMicros));
#endif

    Serial.printf("CH4 (5th wheel):  %i µS, %.2f°\n", couplerServoMicros, us2degree(couplerServoMicros));
    Serial.printf("-------------------------------------\n");
  }
#endif

#elif defined SERVOS_CRANE
  mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, pulseWidth[13]);
  mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, pulseWidth[14]);
  mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, pulseWidth[15]);
  mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, pulseWidth[16]);

#else
  if (autoZeroDone)
  {
#if defined PINGON_MODE

    if (pulseWidth[4] > 1400 && pulseWidth[4] < 1600)
    {
      pingonLiftingMode = true;
    }
    else
    {
      pingonLiftingMode = false;
    }


    if (pingonLiftingMode)
    {
      mcpwm_set_duty_in_us(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B, pulseWidth[5]);
      pulseWidth[1] = CH1C;
      pulseWidth[2] = CH2C;
      pulseWidth[5] = CH3C;
    }
    else
    {
      mcpwm_set_duty_in_us(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B, CH3C);
    }
#endif


#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
    static uint16_t pumpPulseWidth = ESC_C;


    pumpPulseWidth = (reMap7(curveHydraulicPump, pulseWidth[1]) + reMap7(curveHydraulicPump, pulseWidth[2]) + reMap7(curveHydraulicPump, pulseWidth[5])) / 3;
    pumpPulseWidth = constrain(pumpPulseWidth, ESC_MIN, ESC_MAX);

    mcpwm_set_duty_in_us(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, pumpPulseWidth);
#endif


    static uint32_t CH1lastFrameTime = micros();
    static uint16_t CH1servoMicros = CH1C;

    if (CH1_RAMP_TIME > 0)
    {
      if (micros() - CH1lastFrameTime > CH1_RAMP_TIME)
      {
        CH1lastFrameTime = micros();
        if (pulseWidth[1] < CH1servoMicros)
          CH1servoMicros--;
        if (pulseWidth[1] > CH1servoMicros)
          CH1servoMicros++;
        CH1servoMicros = constrain(CH1servoMicros, CH1L, CH1R);
        mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, CH1servoMicros);
      }
    }
    else
    {
#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
      pulseWidth[1] = reMap(curveHydraulicValve, pulseWidth[1]);
      pulseWidth[1] = map(pulseWidth[1], pulseMin[1], pulseMax[1], CH1L, CH1R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, pulseWidth[1]);
#else
      pulseWidth[1] = map(pulseWidth[1], pulseMin[1], pulseMax[1], CH1L, CH1R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, pulseWidth[1]);
#endif
    }


    static uint32_t CH2lastFrameTime = micros();
    static uint16_t CH2servoMicros = CH2C;

    if (CH2_RAMP_TIME > 0)
    {
      if (micros() - CH2lastFrameTime > CH2_RAMP_TIME)
      {
        CH2lastFrameTime = micros();
        if (pulseWidth[2] < CH2servoMicros)
          CH2servoMicros--;
        if (pulseWidth[2] > CH2servoMicros)
          CH2servoMicros++;
        CH2servoMicros = constrain(CH2servoMicros, CH2L, CH2R);
        mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, CH2servoMicros);
      }
    }
    else
    {
#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
      pulseWidth[2] = reMap(curveHydraulicValve, pulseWidth[2]);
      pulseWidth[2] = map(pulseWidth[2], pulseMin[2], pulseMax[2], CH2L, CH2R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, pulseWidth[2]);
#else
      pulseWidth[2] = map(pulseWidth[2], pulseMin[2], pulseMax[2], CH2L, CH2R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, pulseWidth[2]);
#endif
    }


    static uint32_t CH3lastFrameTime = micros();
    static uint16_t CH3servoMicros = CH3C;

    if (CH3_RAMP_TIME > 0)
    {
      if (micros() - CH3lastFrameTime > CH3_RAMP_TIME)
      {
        CH3lastFrameTime = micros();
        if (pulseWidth[5] < CH3servoMicros)
          CH3servoMicros--;
        if (pulseWidth[5] > CH3servoMicros)
          CH3servoMicros++;
        CH3servoMicros = constrain(CH3servoMicros, CH3L, CH3R);
        mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, CH3servoMicros);
      }
    }
    else
    {
#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
      pulseWidth[5] = reMap(curveHydraulicValve, pulseWidth[5]);
      pulseWidth[5] = map(pulseWidth[5], pulseMin[5], pulseMax[5], CH3L, CH3R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, pulseWidth[5]);
#else
      pulseWidth[5] = map(pulseWidth[5], pulseMin[5], pulseMax[5], CH3L, CH3R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, pulseWidth[5]);
#endif
    }


    static uint32_t CH4lastFrameTime = micros();
    static uint16_t CH4servoMicros = CH4C;

    if (pingonLiftingMode)
    {
      (pulseWidth[8] = CH4C);
    }

    if (micros() - CH4lastFrameTime > CH4_RAMP_TIME)
    {
      CH4lastFrameTime = micros();
      if (pulseWidth[8] < CH4servoMicros)
        CH4servoMicros--;
      if (pulseWidth[8] > CH4servoMicros)
        CH4servoMicros++;
      CH4servoMicros = constrain(CH4servoMicros, CH4L, CH4R);

      mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, CH4servoMicros);
    }
  }
  else
  {
#if defined SERVOS_HYDRAULIC_EXCAVATOR || defined SERVOS_KABOLITE_K336_EXCAVATOR
    mcpwm_set_duty_in_us(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, ESC_MIN);
#endif
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, CH1C);
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, CH2C);
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_B, CH3C);
    mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM_OPR_A, CH4C);
  }

#endif
#endif
}
# 3338 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void disableAllInterrupts()
{

  timerDetachInterrupt(variableTimer);
  timerDetachInterrupt(fixedTimer);

  Serial.print("Interrupts disabled, reboot required!\n");
}
# 3356 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
int writeStringToEEPROM(int addrOffset, const String &strToWrite)
{
  byte len = strToWrite.length();
  EEPROM.write(addrOffset, len);
  for (int i = 0; i < len; i++)
  {
    EEPROM.write(addrOffset + 1 + i, strToWrite[i]);
  }
  return addrOffset + 1 + len;
}


int readStringFromEEPROM(int addrOffset, String *strToRead)
{
  int newStrLen = EEPROM.read(addrOffset);
  char data[newStrLen + 1];
  for (int i = 0; i < newStrLen; i++)
  {
    data[i] = EEPROM.read(addrOffset + 1 + i);
  }
  data[newStrLen] = '\0';
  *strToRead = String(data);
  return addrOffset + 1 + newStrLen;
}


void eepromErase()
{
  for (int i = 0; i < EEPROM_SIZE; i++)
  {
    EEPROM.write(i, 0);
  }
  EEPROM.commit();
  Serial.println("EEPROM erased!");
  delay(500);
  eepromDebugRead();
}


struct SoundVolumeEntry
{
  const char *name;
  volatile int *value;
};

SoundVolumeEntry soundVolumeTable[] = {
    {"Engine start", &startVolumePercentage},
    {"Engine idle", &idleVolumePercentage},
    {"Engine rev", &revVolumePercentage},
    {"Jake brake", &jakeBrakeVolumePercentage},
    {"Diesel knock", &dieselKnockVolumePercentage},
    {"Diesel knock (adaptive)", &dieselKnockAdaptiveVolumePercentage},
    {"Turbo", &turboVolumePercentage},
    {"Supercharger", &chargerVolumePercentage},
    {"Wastegate", &wastegateVolumePercentage},
    {"Cooling fan", &fanVolumePercentage},
    {"Horn", &hornVolumePercentage},
    {"Siren", &sirenVolumePercentage},
    {"Brake", &brakeVolumePercentage},
    {"Parking brake", &parkingBrakeVolumePercentage},
    {"Shifting", &shiftingVolumePercentage},
    {"Sound 1", &sound1VolumePercentage},
    {"Reversing beep", &reversingVolumePercentage},
    {"Indicator", &indicatorVolumePercentage},
    {"Out of fuel / battery warning", &outOfFuelVolumePercentage},
};
const int soundVolumeCount = sizeof(soundVolumeTable) / sizeof(soundVolumeTable[0]);


void eepromInit()
{
  if (EEPROM.read(adr_eprom_init) != eeprom_id)
  {
    EEPROM.write(adr_eprom_init, eeprom_id);

    for (int i = 0; i < soundVolumeCount; i++)
      EEPROM.writeUShort(adr_eprom_soundVolumes + 2 * i, *soundVolumeTable[i].value);

    EEPROM.write(adr_eprom_useTrailer1, defaultUseTrailer1);
    EEPROM.write(adr_eprom_Trailer1Mac0, defaultBroadcastAddress1[0]);
    EEPROM.write(adr_eprom_Trailer1Mac1, defaultBroadcastAddress1[1]);
    EEPROM.write(adr_eprom_Trailer1Mac2, defaultBroadcastAddress1[2]);
    EEPROM.write(adr_eprom_Trailer1Mac3, defaultBroadcastAddress1[3]);
    EEPROM.write(adr_eprom_Trailer1Mac4, defaultBroadcastAddress1[4]);
    EEPROM.write(adr_eprom_Trailer1Mac5, defaultBroadcastAddress1[5]);

    EEPROM.write(adr_eprom_useTrailer2, defaultUseTrailer2);
    EEPROM.write(adr_eprom_Trailer2Mac0, defaultBroadcastAddress2[0]);
    EEPROM.write(adr_eprom_Trailer2Mac1, defaultBroadcastAddress2[1]);
    EEPROM.write(adr_eprom_Trailer2Mac2, defaultBroadcastAddress2[2]);
    EEPROM.write(adr_eprom_Trailer2Mac3, defaultBroadcastAddress2[3]);
    EEPROM.write(adr_eprom_Trailer2Mac4, defaultBroadcastAddress2[4]);
    EEPROM.write(adr_eprom_Trailer2Mac5, defaultBroadcastAddress2[5]);

    EEPROM.write(adr_eprom_useTrailer3, defaultUseTrailer3);
    EEPROM.write(adr_eprom_Trailer3Mac0, defaultBroadcastAddress3[0]);
    EEPROM.write(adr_eprom_Trailer3Mac1, defaultBroadcastAddress3[1]);
    EEPROM.write(adr_eprom_Trailer3Mac2, defaultBroadcastAddress3[2]);
    EEPROM.write(adr_eprom_Trailer3Mac3, defaultBroadcastAddress3[3]);
    EEPROM.write(adr_eprom_Trailer3Mac4, defaultBroadcastAddress3[4]);
    EEPROM.write(adr_eprom_Trailer3Mac5, defaultBroadcastAddress3[5]);



    EEPROM.write(adr_eprom_hazardsWhile5thWheelUnlocked, hazardsWhile5thWheelUnlocked);
    EEPROM.write(adr_eprom_xenonLights, xenonLights);
    EEPROM.write(adr_eprom_separateFullBeam, separateFullBeam);
    EEPROM.write(adr_eprom_indicatorsAsSidemarkers, indicatorsAsSidemarkers);
    EEPROM.write(adr_eprom_flickeringWileCranking, flickeringWileCranking);
    EEPROM.write(adr_eprom_swap_L_R_indicators, swap_L_R_indicators);
    EEPROM.write(adr_eprom_noCabLights, noCabLights);
    EEPROM.write(adr_eprom_noFogLights, noFogLights);
    EEPROM.write(adr_eprom_ledIndicators, ledIndicators);
    EEPROM.write(adr_eprom_flashingBlueLight, flashingBlueLight);

    EEPROM.writeUShort(adr_eprom_neopixelMode, neopixelMode);

    EEPROM.writeUShort(adr_eprom_cabLightBrightness, cabLightsBrightness);
    EEPROM.writeUShort(adr_eprom_rearLightDimmedBrightness, rearlightDimmedBrightness);
    EEPROM.writeUShort(adr_eprom_tailLightParkingBrightness, rearlightParkingBrightness);
    EEPROM.writeUShort(adr_eprom_headLightParkingBrightness, headlightParkingBrightness);
    EEPROM.writeUShort(adr_eprom_sideLightBrightness, sideLightsBrightness);
    EEPROM.writeUShort(adr_eprom_reversingLightBrightness, reversingLightBrightness);
    EEPROM.writeUShort(adr_eprom_fogLightBrightness, fogLightBrightness);

    EEPROM.writeUShort(adr_eprom_esc_pulse_span, escPulseSpan);
    EEPROM.writeUShort(adr_eprom_esc_takeoff_punch, escTakeoffPunch);
    EEPROM.writeUShort(adr_eprom_esc_reverse_plus, escReversePlus);
    EEPROM.writeUShort(adr_eprom_crawler_esc_ramp_time, crawlerEscRampTime);
    EEPROM.writeUShort(adr_eprom_global_acceleration_percentage, globalAccelerationPercentage);
    EEPROM.writeUShort(adr_eprom_rz7886_brake_margin, brakeMargin);
    EEPROM.writeUShort(adr_eprom_rz7886_frequency, RZ7886_FREQUENCY);
    EEPROM.writeUShort(adr_eprom_rz7886_dragbrake_duty, RZ7886_DRAGBRAKE_DUTY);

    EEPROM.writeUShort(adr_eprom_steering_servo_left, CH1L);
    EEPROM.writeUShort(adr_eprom_steering_servo_center, CH1C);
    EEPROM.writeUShort(adr_eprom_steering_servo_right, CH1R);

    EEPROM.writeUShort(adr_eprom_transmission_servo_left, CH2L);
    EEPROM.writeUShort(adr_eprom_transmission_servo_center, CH2C);
    EEPROM.writeUShort(adr_eprom_transmission_servo_right, CH2R);

    EEPROM.writeUShort(adr_eprom_coupler_servo_left, CH4L);
    EEPROM.writeUShort(adr_eprom_coupelr_servo_right, CH4R);

    writeStringToEEPROM(adr_eprom_ssid, default_ssid);
    writeStringToEEPROM(adr_eprom_password, default_password);
    writeStringToEEPROM(adr_eprom_selectedVehicle, VEHICLE_NAME);
    EEPROM.commit();
    Serial.println("EEPROM initialized.");
  }
}


void eepromWrite()
{

  disableAllInterrupts();

  EEPROM.write(adr_eprom_useTrailer1, useTrailer1);
  EEPROM.write(adr_eprom_Trailer1Mac0, broadcastAddress1[0]);
  EEPROM.write(adr_eprom_Trailer1Mac1, broadcastAddress1[1]);
  EEPROM.write(adr_eprom_Trailer1Mac2, broadcastAddress1[2]);
  EEPROM.write(adr_eprom_Trailer1Mac3, broadcastAddress1[3]);
  EEPROM.write(adr_eprom_Trailer1Mac4, broadcastAddress1[4]);
  EEPROM.write(adr_eprom_Trailer1Mac5, broadcastAddress1[5]);

  EEPROM.write(adr_eprom_useTrailer2, useTrailer2);
  EEPROM.write(adr_eprom_Trailer2Mac0, broadcastAddress2[0]);
  EEPROM.write(adr_eprom_Trailer2Mac1, broadcastAddress2[1]);
  EEPROM.write(adr_eprom_Trailer2Mac2, broadcastAddress2[2]);
  EEPROM.write(adr_eprom_Trailer2Mac3, broadcastAddress2[3]);
  EEPROM.write(adr_eprom_Trailer2Mac4, broadcastAddress2[4]);
  EEPROM.write(adr_eprom_Trailer2Mac5, broadcastAddress2[5]);

  EEPROM.write(adr_eprom_useTrailer3, useTrailer3);
  EEPROM.write(adr_eprom_Trailer3Mac0, broadcastAddress3[0]);
  EEPROM.write(adr_eprom_Trailer3Mac1, broadcastAddress3[1]);
  EEPROM.write(adr_eprom_Trailer3Mac2, broadcastAddress3[2]);
  EEPROM.write(adr_eprom_Trailer3Mac3, broadcastAddress3[3]);
  EEPROM.write(adr_eprom_Trailer3Mac4, broadcastAddress3[4]);
  EEPROM.write(adr_eprom_Trailer3Mac5, broadcastAddress3[5]);



  EEPROM.write(adr_eprom_hazardsWhile5thWheelUnlocked, hazardsWhile5thWheelUnlocked);
  EEPROM.write(adr_eprom_xenonLights, xenonLights);
  EEPROM.write(adr_eprom_separateFullBeam, separateFullBeam);
  EEPROM.write(adr_eprom_indicatorsAsSidemarkers, indicatorsAsSidemarkers);
  EEPROM.write(adr_eprom_flickeringWileCranking, flickeringWileCranking);
  EEPROM.write(adr_eprom_swap_L_R_indicators, swap_L_R_indicators);
  EEPROM.write(adr_eprom_noCabLights, noCabLights);
  EEPROM.write(adr_eprom_noFogLights, noFogLights);
  EEPROM.write(adr_eprom_ledIndicators, ledIndicators);
  EEPROM.write(adr_eprom_flashingBlueLight, flashingBlueLight);

  EEPROM.writeUShort(adr_eprom_neopixelMode, neopixelMode);

  EEPROM.writeUShort(adr_eprom_cabLightBrightness, cabLightsBrightness);
  EEPROM.writeUShort(adr_eprom_rearLightDimmedBrightness, rearlightDimmedBrightness);
  EEPROM.writeUShort(adr_eprom_tailLightParkingBrightness, rearlightParkingBrightness);
  EEPROM.writeUShort(adr_eprom_headLightParkingBrightness, headlightParkingBrightness);
  EEPROM.writeUShort(adr_eprom_sideLightBrightness, sideLightsBrightness);
  EEPROM.writeUShort(adr_eprom_reversingLightBrightness, reversingLightBrightness);
  EEPROM.writeUShort(adr_eprom_fogLightBrightness, fogLightBrightness);

  EEPROM.writeUShort(adr_eprom_esc_pulse_span, escPulseSpan);
  EEPROM.writeUShort(adr_eprom_esc_takeoff_punch, escTakeoffPunch);
  EEPROM.writeUShort(adr_eprom_esc_reverse_plus, escReversePlus);
  EEPROM.writeUShort(adr_eprom_crawler_esc_ramp_time, crawlerEscRampTime);
  EEPROM.writeUShort(adr_eprom_global_acceleration_percentage, globalAccelerationPercentage);

  EEPROM.writeUShort(adr_eprom_rz7886_brake_margin, brakeMargin);
  EEPROM.writeUShort(adr_eprom_rz7886_frequency, RZ7886_FREQUENCY);
  EEPROM.writeUShort(adr_eprom_rz7886_dragbrake_duty, RZ7886_DRAGBRAKE_DUTY);

  EEPROM.writeUShort(adr_eprom_steering_servo_left, CH1L);
  EEPROM.writeUShort(adr_eprom_steering_servo_center, CH1C);
  EEPROM.writeUShort(adr_eprom_steering_servo_right, CH1R);

  EEPROM.writeUShort(adr_eprom_transmission_servo_left, CH2L);
  EEPROM.writeUShort(adr_eprom_transmission_servo_center, CH2C);
  EEPROM.writeUShort(adr_eprom_transmission_servo_right, CH2R);

  EEPROM.writeUShort(adr_eprom_coupler_servo_left, CH4L);
  EEPROM.writeUShort(adr_eprom_coupelr_servo_right, CH4R);

  for (int i = 0; i < soundVolumeCount; i++)
    EEPROM.writeUShort(adr_eprom_soundVolumes + 2 * i, *soundVolumeTable[i].value);

  writeStringToEEPROM(adr_eprom_ssid, ssid);
  writeStringToEEPROM(adr_eprom_password, password);
  writeStringToEEPROM(adr_eprom_selectedVehicle, selectedVehicle);
  EEPROM.commit();
  Serial.println("EEPROM written.");
  eepromDebugRead();
}


void eepromRead()
{
  useTrailer1 = EEPROM.read(adr_eprom_useTrailer1);
  broadcastAddress1[0] = EEPROM.read(adr_eprom_Trailer1Mac0);
  broadcastAddress1[1] = EEPROM.read(adr_eprom_Trailer1Mac1);
  broadcastAddress1[2] = EEPROM.read(adr_eprom_Trailer1Mac2);
  broadcastAddress1[3] = EEPROM.read(adr_eprom_Trailer1Mac3);
  broadcastAddress1[4] = EEPROM.read(adr_eprom_Trailer1Mac4);
  broadcastAddress1[5] = EEPROM.read(adr_eprom_Trailer1Mac5);

  useTrailer2 = EEPROM.read(adr_eprom_useTrailer2);
  broadcastAddress2[0] = EEPROM.read(adr_eprom_Trailer2Mac0);
  broadcastAddress2[1] = EEPROM.read(adr_eprom_Trailer2Mac1);
  broadcastAddress2[2] = EEPROM.read(adr_eprom_Trailer2Mac2);
  broadcastAddress2[3] = EEPROM.read(adr_eprom_Trailer2Mac3);
  broadcastAddress2[4] = EEPROM.read(adr_eprom_Trailer2Mac4);
  broadcastAddress2[5] = EEPROM.read(adr_eprom_Trailer2Mac5);

  useTrailer3 = EEPROM.read(adr_eprom_useTrailer3);
  broadcastAddress3[0] = EEPROM.read(adr_eprom_Trailer3Mac0);
  broadcastAddress3[1] = EEPROM.read(adr_eprom_Trailer3Mac1);
  broadcastAddress3[2] = EEPROM.read(adr_eprom_Trailer3Mac2);
  broadcastAddress3[3] = EEPROM.read(adr_eprom_Trailer3Mac3);
  broadcastAddress3[4] = EEPROM.read(adr_eprom_Trailer3Mac4);
  broadcastAddress3[5] = EEPROM.read(adr_eprom_Trailer3Mac5);



  hazardsWhile5thWheelUnlocked = EEPROM.read(adr_eprom_hazardsWhile5thWheelUnlocked);
  xenonLights = EEPROM.read(adr_eprom_xenonLights);
  separateFullBeam = EEPROM.read(adr_eprom_separateFullBeam);
  indicatorsAsSidemarkers = EEPROM.read(adr_eprom_indicatorsAsSidemarkers);
  flickeringWileCranking = EEPROM.read(adr_eprom_flickeringWileCranking);
  swap_L_R_indicators = EEPROM.read(adr_eprom_swap_L_R_indicators);
  noCabLights = EEPROM.read(adr_eprom_noCabLights);
  noFogLights = EEPROM.read(adr_eprom_noFogLights);
  ledIndicators = EEPROM.read(adr_eprom_ledIndicators);
  flashingBlueLight = EEPROM.read(adr_eprom_flashingBlueLight);

  neopixelMode = EEPROM.readUShort(adr_eprom_neopixelMode);

  cabLightsBrightness = EEPROM.readUShort(adr_eprom_cabLightBrightness);
  rearlightDimmedBrightness = EEPROM.readUShort(adr_eprom_rearLightDimmedBrightness);
  rearlightParkingBrightness = EEPROM.readUShort(adr_eprom_tailLightParkingBrightness);
  headlightParkingBrightness = EEPROM.readUShort(adr_eprom_headLightParkingBrightness);
  sideLightsBrightness = EEPROM.readUShort(adr_eprom_sideLightBrightness);
  reversingLightBrightness = EEPROM.readUShort(adr_eprom_reversingLightBrightness);
  fogLightBrightness = EEPROM.readUShort(adr_eprom_fogLightBrightness);

  escPulseSpan = EEPROM.readUShort(adr_eprom_esc_pulse_span);
  escTakeoffPunch = EEPROM.readUShort(adr_eprom_esc_takeoff_punch);
  escReversePlus = EEPROM.readUShort(adr_eprom_esc_reverse_plus);
  crawlerEscRampTime = EEPROM.readUShort(adr_eprom_crawler_esc_ramp_time);
  globalAccelerationPercentage = EEPROM.readUShort(adr_eprom_global_acceleration_percentage);

  brakeMargin = EEPROM.readUShort(adr_eprom_rz7886_brake_margin);
  RZ7886_FREQUENCY = EEPROM.readUShort(adr_eprom_rz7886_frequency);
  RZ7886_DRAGBRAKE_DUTY = EEPROM.readUShort(adr_eprom_rz7886_dragbrake_duty);

  CH1L = EEPROM.readUShort(adr_eprom_steering_servo_left);
  CH1C = EEPROM.readUShort(adr_eprom_steering_servo_center);
  CH1R = EEPROM.readUShort(adr_eprom_steering_servo_right);

  CH2L = EEPROM.readUShort(adr_eprom_transmission_servo_left);
  CH2C = EEPROM.readUShort(adr_eprom_transmission_servo_center);
  CH2R = EEPROM.readUShort(adr_eprom_transmission_servo_right);

  CH4L = EEPROM.readUShort(adr_eprom_coupler_servo_left);
  CH4R = EEPROM.readUShort(adr_eprom_coupelr_servo_right);

  for (int i = 0; i < soundVolumeCount; i++)
    *soundVolumeTable[i].value = EEPROM.readUShort(adr_eprom_soundVolumes + 2 * i);

  readStringFromEEPROM(adr_eprom_ssid, &ssid);
  readStringFromEEPROM(adr_eprom_password, &password);
  readStringFromEEPROM(adr_eprom_selectedVehicle, &selectedVehicle);

  Serial.println("EEPROM read.");
}

void eepromDebugRead()
{
#if defined DEBUG
  String eepromDebug;
  Serial.println("EEPROM debug dump begin **********************************************");
  eepromDebug = "";
  for (int i = 0; i < EEPROM_SIZE; ++i)
  {
    eepromDebug += char(EEPROM.read(i));
  }
  Serial.println(eepromDebug);
  Serial.println("");
  Serial.println("EEPROM debug dump end ************************************************");
#endif
}







#include "src/dashboardValues.h"
#include "src/webInterface.h"







#include "src/serialInterface.h"







void mapThrottle()
{



#if defined TRACKED_MODE
  int16_t currentThrottleLR[4];


  for (int i = 2; i < 4; i++)
  {
    if (pulseWidth[i] > pulseMinLimit[i] && pulseWidth[i] < pulseMaxLimit[i])
    {
      if (pulseWidth[i] < pulseMin[i])
        pulseWidth[i] = pulseMin[i];
      if (pulseWidth[i] > pulseMax[i])
        pulseWidth[i] = pulseMax[i];


      if (pulseWidth[i] > pulseMaxNeutral[i])
      {
        currentThrottleLR[i] = map(pulseWidth[i], pulseMaxNeutral[i], pulseMax[i], 0, 500);
      }
      else if (pulseWidth[i] < pulseMinNeutral[i])
      {
        currentThrottleLR[i] = map(pulseWidth[i], pulseMinNeutral[i], pulseMin[i], 0, 500);
      }
      else
      {
        currentThrottleLR[i] = 0;
      }
    }
  }


  currentThrottle = max(currentThrottleLR[2], currentThrottleLR[3]);


  static unsigned long printTrackedMillis;
#ifdef TRACKED_DEBUG
  if (millis() - printTrackedMillis > 1000)
  {
    printTrackedMillis = millis();

    Serial.printf("TRACKED DEBUG:\n");
    Serial.printf("currentThrottleLR[2]: %i\n", currentThrottleLR[2]);
    Serial.printf("currentThrottleLR[3]: %i\n", currentThrottleLR[3]);
    Serial.printf("currentThrottle: %i\n", currentThrottle);
  }
#endif

#elif defined EXCAVATOR_MODE

  static bool engineInit = false;
  static unsigned long rpmLoweringMillis;
  static uint8_t rpmLowering;


  if (pulseWidth[3] > pulseMaxNeutral[3])
  {
    currentThrottle = map(pulseWidth[3], pulseMaxNeutral[3], pulseMax[3], 0, (500 - rpmLowering));
  }
  else
  {
    currentThrottle = 0;
  }


  if (pulseWidth[3] < 1200 && pulseWidth[3] > 0 && currentRpm < 50)
  {
    engineInit = true;
    engineOn = false;

  }
  else
  {
    if (engineInit)
      engineOn = true;
  }


  if (hydraulicLoad > 3 || pulseWidth[3] < pulseMaxNeutral[3] || trackRattleVolume > 3)
    rpmLoweringMillis = millis();
  if (millis() - rpmLoweringMillis > 3000)
    rpmLowering = 250;
  else
    rpmLowering = 0;

#elif defined AIRPLANE_MODE


  maxClutchSlippingRpm = 500;
  clutchEngagingPoint = 500;


  if (pulseWidth[3] > 1100)
  {
    currentThrottle = map(pulseWidth[3], 1100, 2000, 0, 500);
  }
  else
  {
    currentThrottle = 0;
  }

#else


  if (pulseWidth[3] > pulseMinLimit[3] && pulseWidth[3] < pulseMaxLimit[3])
  {
    if (pulseWidth[3] < pulseMin[3])
      pulseWidth[3] = pulseMin[3];
    if (pulseWidth[3] > pulseMax[3])
      pulseWidth[3] = pulseMax[3];


    if (pulseWidth[3] > pulseMaxNeutral[3])
    {
      currentThrottle = map(pulseWidth[3], pulseMaxNeutral[3], pulseMax[3], 0, 500);
    }
    else if (pulseWidth[3] < pulseMinNeutral[3])
    {
      currentThrottle = map(pulseWidth[3], pulseMinNeutral[3], pulseMin[3], 0, 500);
    }
    else
    {
      currentThrottle = 0;
    }
  }
#endif


#if not defined EXCAVATOR_MODE

  if (!escIsBraking && escIsDriving && shiftingAutoThrottle && !automatic && !doubleClutch)
  {
    if (gearUpShiftingInProgress && !doubleClutchInProgress)
      currentThrottle = 0;
    if (gearDownShiftingInProgress || doubleClutchInProgress)
      currentThrottle = 500;
    currentThrottle = constrain(currentThrottle, 0, 500);
  }
#endif




  static unsigned long throttleFaderMicros;
  static boolean blowoffLock;
  if (micros() - throttleFaderMicros > 500)
  {
    throttleFaderMicros = micros();

    if (currentThrottleFaded < currentThrottle && !escIsBraking && currentThrottleFaded < 499)
      currentThrottleFaded += 2;
    if ((currentThrottleFaded > currentThrottle || escIsBraking) && currentThrottleFaded > 2)
      currentThrottleFaded -= 2;


    if (!escIsBraking && !brakeDetect && engineRunning)

      throttleDependentVolume = map(max(currentThrottleFaded, currentThrottleHydraulic), 0, 500, engineIdleVolumePercentage, fullThrottleVolumePercentage);

    else
    {
      if (throttleDependentVolume > engineIdleVolumePercentage)
        throttleDependentVolume--;
      else
        throttleDependentVolume = engineIdleVolumePercentage;
    }


    if (!escIsBraking && !brakeDetect && engineRunning)

      throttleDependentRevVolume = map(max(currentThrottleFaded, currentThrottleHydraulic), 0, 500, engineRevVolumePercentage, fullThrottleVolumePercentage);

    else
    {
      if (throttleDependentRevVolume > engineRevVolumePercentage)
        throttleDependentRevVolume--;
      else
        throttleDependentRevVolume = engineRevVolumePercentage;
    }


    if (!escIsBraking && !brakeDetect && engineRunning && (currentThrottleFaded > dieselKnockStartPoint))
      throttleDependentKnockVolume = map(currentThrottleFaded, dieselKnockStartPoint, 500, dieselKnockIdleVolumePercentage, 100);

    else
    {
      if (throttleDependentKnockVolume > dieselKnockIdleVolumePercentage)
        throttleDependentKnockVolume--;
      else
        throttleDependentKnockVolume = dieselKnockIdleVolumePercentage;
    }


    if (engineRunning)
      rpmDependentJakeBrakeVolume = map(currentRpm, 0, 500, jakeBrakeIdleVolumePercentage, 100);
    else
      rpmDependentJakeBrakeVolume = jakeBrakeIdleVolumePercentage;

#if defined RPM_DEPENDENT_KNOCK

    if (currentRpm > 400)
      rpmDependentKnockVolume = map(currentRpm, knockStartRpm, 500, minKnockVolumePercentage, 100);
    else
      rpmDependentKnockVolume = minKnockVolumePercentage;
#endif


    if (engineRunning)
      throttleDependentTurboVolume = map(currentRpm, 0, 500, turboIdleVolumePercentage, 100);
    else
      throttleDependentTurboVolume = turboIdleVolumePercentage;


    if (engineRunning && (currentRpm > fanStartPoint))
      throttleDependentFanVolume = map(currentRpm, fanStartPoint, 500, fanIdleVolumePercentage, 100);
    else
      throttleDependentFanVolume = fanIdleVolumePercentage;


    if (!escIsBraking && !brakeDetect && engineRunning && (currentRpm > chargerStartPoint))
      throttleDependentChargerVolume = map(currentThrottleFaded, chargerStartPoint, 500, chargerIdleVolumePercentage, 100);
    else
      throttleDependentChargerVolume = chargerIdleVolumePercentage;


    if (engineRunning)
      rpmDependentWastegateVolume = map(currentRpm, 0, 500, wastegateIdleVolumePercentage, 100);
    else
      rpmDependentWastegateVolume = wastegateIdleVolumePercentage;
  }


  engineLoad = currentThrottle - currentRpm;

  if (engineLoad < 0 || escIsBraking || brakeDetect)
    engineLoad = 0;
  if (engineLoad > 180)
    engineLoad = 180;




  uint8_t steeringAngle = 0;
  uint8_t brakeSquealVolume = 0;


  if (pulseWidth[1] < 1500)
    steeringAngle = map(pulseWidth[1], 1000, 1500, 100, 0);
  else if (pulseWidth[1] > 1500)
    steeringAngle = map(pulseWidth[1], 1500, 2000, 0, 100);
  else
    steeringAngle = 0;

  tireSquealVolume = steeringAngle * currentSpeed * currentSpeed / 125000;


  if ((driveState == 2 || driveState == 4) && currentSpeed > 50 && currentThrottle > 250)
  {
    tireSquealVolume += map(currentThrottle, 250, 500, 0, 100);
  }

  tireSquealVolume = constrain(tireSquealVolume, 0, 100);
}







void engineMassSimulation()
{

  static int32_t targetRpm = 0;
  static int32_t _currentRpm = 0;
  static int32_t _currentThrottle = 0;
  static int32_t lastThrottle;
  uint16_t converterSlip;
  static unsigned long throtMillis;
  static unsigned long wastegateMillis;
  static unsigned long blowoffMillis;
  uint8_t timeBase;

#ifdef SUPER_SLOW
  timeBase = 6;
#else
  timeBase = 2;
#endif

  _currentThrottle = currentThrottle;

  if (millis() - throtMillis > timeBase)
  {
    throtMillis = millis();

    if (_currentThrottle > 500)
      _currentThrottle = 500;


#if defined EXCAVATOR_MODE
    clutchDisengaged = true;

    targetRpm = _currentThrottle - hydraulicLoad;
    targetRpm = constrain(targetRpm, 0, 500);

#else

    if ((currentSpeed < clutchEngagingPoint && _currentRpm < maxClutchSlippingRpm) || gearUpShiftingInProgress || gearDownShiftingInProgress || neutralGear)
    {
      clutchDisengaged = true;
    }
    else
    {
      clutchDisengaged = false;
    }




    if (automatic)
    {

      if (selectedAutomaticGear < 2)
        converterSlip = engineLoad * torqueconverterSlipPercentage / 100 * 2;
      else
        converterSlip = engineLoad * torqueconverterSlipPercentage / 100;

      if (!neutralGear)
        targetRpm = currentSpeed * gearRatio[selectedAutomaticGear] / 10 + converterSlip;
      else
        targetRpm = reMap(curveLinear, _currentThrottle);
    }
    else if (doubleClutch)
    {

      if (!neutralGear)
        targetRpm = currentSpeed * gearRatio[selectedAutomaticGear] / 10;
      else
        targetRpm = reMap(curveLinear, _currentThrottle);
    }
    else
    {

      if (clutchDisengaged)
      {
#if defined VIRTUAL_16_SPEED_SEQUENTIAL
        targetRpm = _currentThrottle;
#else
        targetRpm = reMap(curveLinear, _currentThrottle);

#endif
      }
      else
      {

#if defined VIRTUAL_3_SPEED || defined VIRTUAL_16_SPEED_SEQUENTIAL
        targetRpm = reMap(curveLinear, (currentSpeed * virtualManualGearRatio[selectedGear] / 10));
        if (targetRpm > 500)
          targetRpm = 500;



#elif defined STEAM_LOCOMOTIVE_MODE
        targetRpm = currentSpeed;

#else
        targetRpm = reMap(curveLinear, currentSpeed);
#endif
      }
    }
#endif



    if (escIsBraking && currentSpeed < clutchEngagingPoint)
      targetRpm = 0;

#if defined LOADER_MODE || defined CRANE_MODE || defined DUMP_BED || defined HOOK_LIFT

    if (targetHydraulicRpm[0] > targetRpm)
      targetRpm = targetHydraulicRpm[0];

    if (targetRpm > 500)
      targetRpm = 500;
#endif


    if (targetRpm > (_currentRpm + acc) && (_currentRpm + acc) < maxRpm && engineState == RUNNING && engineRunning)
    {
      if (!airBrakeTrigger)
      {
        if (!gearDownShiftingInProgress)
          _currentRpm += acc;
        else
          _currentRpm += acc / 2;
        if (_currentRpm > maxRpm)
          _currentRpm = maxRpm;
      }
    }


    if (targetRpm < _currentRpm)
    {
      _currentRpm -= dec;
      if (_currentRpm < minRpm)
        _currentRpm = minRpm;
    }

#if (defined VIRTUAL_3_SPEED || defined VIRTUAL_16_SPEED_SEQUENTIAL) and not defined STEAM_LOCOMOTIVE_MODE

    if (!automatic && !doubleClutch)
      speedLimit = maxRpm * 10 / virtualManualGearRatio[selectedGear];
#endif


    engineSampleRate = map(_currentRpm, minRpm, maxRpm, maxSampleInterval, minSampleInterval);



    liveEngineRpmDirection = (_currentRpm > currentRpm) - (_currentRpm < currentRpm);
    currentRpm = _currentRpm;


  }


  if (gearDownShiftingInProgress)
    wastegateMillis = millis();


  if (lastThrottle - _currentThrottle > 70 && !escIsBraking && millis() - wastegateMillis > 1000)
  {
    wastegateMillis = millis();
    wastegateTrigger = true;
  }

#if defined JAKEBRAKE_ENGINE_SLOWDOWN && defined JAKE_BRAKE_SOUND


  if (!wastegateTrigger)
    blowoffMillis = millis();
  blowoffTrigger = ((gearUpShiftingInProgress || neutralGear) && millis() - blowoffMillis > 20 && millis() - blowoffMillis < 250);
#endif

  lastThrottle = _currentThrottle;
}







void engineOnOff()
{


  static unsigned long idleDelayMillis;


  if (currentThrottle > 80 || driveState != 0)
    idleDelayMillis = millis();

#ifdef AUTO_ENGINE_ON_OFF
  if (millis() - idleDelayMillis > 15000)
  {
    engineOn = false;
  }
#endif

#ifdef AUTO_LIGHTS
  if (millis() - idleDelayMillis > 10000)
  {
    lightsOn = false;
  }
#endif


  if (currentThrottle > 100 && !airBrakeTrigger)
  {
    engineOn = true;

#ifdef AUTO_LIGHTS
    lightsOn = true;
#endif
  }
}







uint8_t crankingDim;
uint8_t dipDim;
uint8_t xenonIgnitionFlash;
static unsigned long xenonMillis;
uint32_t indicatorFade = 300;


void sideLightsSub(uint8_t brightness)
{
  if (!taillightsAndIndicatorsCombined)
  {
    if (brightness > 0)
    {
      sideLight.pwm(constrain(brightness - crankingDim, (sideLightsBrightness / 2), 255));
    }
    else
    {
      sideLight.off();
    }
  }
}


void brakeLightsSub(uint8_t brightness)
{
  if (taillightsAndIndicatorsCombined)
  {
    if (escIsBraking)
    {
      if (!indicatorLon && !hazard && !unlock5thWheel && !batteryProtection)
        tailLight.pwm(255 - crankingDim);
      brakeLight.pwm(255 - crankingDim);
      if (!indicatorRon && !hazard && !unlock5thWheel && !batteryProtection)
        sideLight.pwm(255 - crankingDim);
    }
    else
    {
      if (!indicatorLon && !hazard && !unlock5thWheel && !batteryProtection)
        tailLight.pwm(constrain(brightness - (crankingDim / 2), (brightness / 2), 255));
      brakeLight.pwm(constrain(brightness - (crankingDim / 2), (brightness / 2), 255));
      if (!indicatorRon && !hazard && !unlock5thWheel && !batteryProtection)
        sideLight.pwm(constrain(brightness - (crankingDim / 2), (brightness / 2), 255));
    }
  }
  else
  {
    if (escIsBraking)
    {
      tailLight.pwm(255 - crankingDim);
      brakeLight.pwm(255 - crankingDim);

    }
    else
    {
      tailLight.pwm(constrain(brightness - (crankingDim / 2), (brightness / 2), 255));
      brakeLight.pwm(constrain(brightness - (crankingDim / 2), (brightness / 2), 255));

    }
  }
}


void headLightsSub(bool head, bool fog, bool roof, bool park)
{

  fogLightOn = fog;

  if (xenonLights)
  {
    if (millis() - xenonMillis > 50)
      xenonIgnitionFlash = 0;
    else
      xenonIgnitionFlash = 170;
  }

  if (separateFullBeam)
  {

    if (!head && !park)
    {
      headLight.off();
      xenonMillis = millis();
      if (!headLightsFlasherOn)
        headLightsHighBeamOn = false;
    }
    else if (park)
    {
      headLight.pwm(constrain(headlightParkingBrightness - crankingDim, (headlightParkingBrightness / 2), 255));
      xenonMillis = millis();
      if (!headLightsFlasherOn)
        headLightsHighBeamOn = false;
    }
    else
    {
      headLight.pwm(constrain(255 - crankingDim - 170 + xenonIgnitionFlash, 0, 255));
    }

    if (headLightsFlasherOn || (headLightsHighBeamOn && head))
      roofLight.pwm(200 - crankingDim);
    else
      roofLight.off();
  }
  else
  {

    if (!head && !park)
    {
      if (!headLightsFlasherOn)
        headLight.off();
      else
        headLight.on();
      xenonMillis = millis();
      headLightsHighBeamOn = false;
    }
    else if (park)
    {
      if (!headLightsFlasherOn)
        headLight.pwm(constrain(headlightParkingBrightness - crankingDim, (headlightParkingBrightness / 2), 255));
      else
        headLight.on();
      xenonMillis = millis();
      headLightsHighBeamOn = false;
    }
    else
    {
      headLight.pwm(constrain(255 - crankingDim - dipDim + xenonIgnitionFlash, 0, 255));
    }


    if (!roof)
      roofLight.off();
    else
      roofLight.pwm(130 - crankingDim);
  }


  if (!fog || noFogLights)
    fogLight.off();
  else
    fogLight.pwm(fogLightBrightness - crankingDim);
}


void led()
{

  if (ledIndicators)
  {
    indicatorFade = 0;
  }
  else
  {
    indicatorFade = 300;
  }


  if (flickeringWileCranking)
  {
    static unsigned long flickerMillis;
    if (millis() - flickerMillis > 30)
    {
      flickerMillis = millis();
      if (engineStart)
        crankingDim = random(35, 55);
      else
        crankingDim = 0;
    }
  }
  else
  {
    if (engineStart)
      crankingDim = 50;
    else
      crankingDim = 0;
  }

  if (headLightsFlasherOn || headLightsHighBeamOn)
    dipDim = 10;
  else
    dipDim = 170;


  if ((engineRunning || engineStart) && escInReverse)
    reversingLight.pwm(reversingLightBrightness - crankingDim);
  else
    reversingLight.off();

#if not defined SPI_DASHBOARD

#if not defined TRACKED_MODE && not defined ROTATINGBEACON_ON_B1
  if (blueLightTrigger)
  {
    if (flashingBlueLight)
    {
      beaconLight1.flash(30, 80, 400, 2);
      beaconLight2.flash(30, 80, 400, 2, 330);
    }
    else
    {
      beaconLight1.flash(30, 500, 0, 0);
      beaconLight2.flash(30, 500, 0, 0, 100);
    }
  }
  else
  {
    beaconLight2.off();
    beaconLight1.off();
  }
#else
  if (cannonFlash || rotatingBeaconTrigger)
    beaconLight1.on();
  else
    beaconLight1.off();
#endif
#endif


  uint8_t indicatorOffBrightness = 0;
  uint8_t indicatorPauseBrightness = 0;
  if (indicatorsAsSidemarkers)
  {
    if (lightsState > 1)
      indicatorOffBrightness = constrain(rearlightDimmedBrightness - crankingDim / 2, 3, 255);
    else
      indicatorOffBrightness = 0;
  }
  else
  {
    indicatorOffBrightness = 0;
  }

  if (!hazard && !unlock5thWheel && !batteryProtection && hazardsWhile5thWheelUnlocked || !hazard && !batteryProtection && !hazardsWhile5thWheelUnlocked)
  {

    if (indicatorLon)
    {
      if (indicatorL.flash(375, 375, 0, 0, 0, indicatorFade, indicatorPauseBrightness))
        indicatorSoundOn = true;
    }
    else
    {
      if (lightsState > 1)
        indicatorL.pwm(indicatorOffBrightness);
      else
        indicatorL.off(indicatorFade);
    }


    if (indicatorRon)
    {
      if (indicatorR.flash(375, 375, 0, 0, 0, indicatorFade, indicatorPauseBrightness))
        indicatorSoundOn = true;
    }
    else
    {
      if (lightsState > 1)
        indicatorR.pwm(indicatorOffBrightness);
      else
        indicatorR.off(indicatorFade);
    }
  }
  else
  {
    if (indicatorL.flash(375, 375, 0, 0, 0, indicatorFade, indicatorPauseBrightness))
      indicatorSoundOn = true;
    indicatorR.flash(375, 375, 0, 0, 0, indicatorFade, indicatorPauseBrightness);
  }


#ifdef AUTO_LIGHTS

  if (xenonLights)
  {
    if (millis() - xenonMillis > 50)
      xenonIgnitionFlash = 0;
    else
      xenonIgnitionFlash = 170;
  }
  if (lightsOn && (engineRunning || engineStart))
  {
    headLight.pwm(constrain(255 - crankingDim - dipDim + xenonIgnitionFlash, 0, 255));
    brakeLightsSub(rearlightDimmedBrightness);
  }

  else
  {
    headLight.off();
    tailLight.off();
    brakeLight.off();
    xenonMillis = millis();
    headLightsHighBeamOn = false;
  }


  if (lightsOn && engineRunning)
  {
    fogLight.pwm(200 - crankingDim);
    fogLightOn = true;
  }
  else
  {
    fogLight.off();
    fogLightOn = false;
  }


  if (lightsOn)
    roofLight.pwm(130 - crankingDim);
  else
    roofLight.off();


  if (engineOn)
    sideLight.pwm(200 - crankingDim);
  else
    sideLight.off();


  if (!lightsOn)
    cabLight.pwm(255 - crankingDim);
  else
    cabLight.off();

#else

#if defined EXCAVATOR_MODE

  if (pulseWidth[9] > 1900 && pulseWidth[9] < pulseMaxLimit[9])
  {
    headLightsSub(true, true, false, false);
    sideLight.pwm(constrain(sideLightsBrightness - crankingDim, (sideLightsBrightness / 2), 255));
    tailLight.pwm(255 - crankingDim);
  }
  else if (pulseWidth[9] > 1400 && pulseWidth[9] < pulseMaxLimit[9])
  {
    headLightsSub(true, false, false, false);
    sideLight.off();
    tailLight.pwm(255 - crankingDim);
  }
  else if (pulseWidth[9] > 1200 && pulseWidth[9] < pulseMaxLimit[9])
  {
    headLightsSub(false, false, false, false);
    sideLight.off();
    tailLight.pwm(255 - crankingDim);
  }
  else
  {
    headLightsSub(false, false, false, false);
    sideLight.off();
    tailLight.off();
  }
#else

  switch (lightsState)
  {

  case 0:
    cabLight.off();
    sideLightsSub(0);
    lightsOn = false;
    headLightsSub(false, false, false, false);
    brakeLightsSub(0);
    break;

  case 1:
    if (noCabLights)
    {
      lightsState = 2;
    }
    else
    {
      cabLight.pwm(cabLightsBrightness - crankingDim);
    }
    sideLightsSub(0);
    headLightsSub(false, false, false, false);
    brakeLightsSub(0);
    break;

  case 2:
    if (!noCabLights)
    {
      cabLight.pwm(cabLightsBrightness - crankingDim);
    }
    sideLightsSub(sideLightsBrightness);
    headLightsSub(false, false, true, true);
    fogLight.off();
    brakeLightsSub(rearlightParkingBrightness);
    break;

  case 3:
    cabLight.off();
    sideLightsSub(sideLightsBrightness);
    lightsOn = true;
    headLightsSub(true, false, true, false);
    brakeLightsSub(rearlightDimmedBrightness);
    break;

  case 4:
    if (noFogLights)
    {
      lightsState = 5;
    }
    cabLight.off();
    sideLightsSub(sideLightsBrightness);
    headLightsSub(true, true, true, false);
    brakeLightsSub(rearlightDimmedBrightness);
    break;

  case 5:
    if (noCabLights)
    {
      lightsState = 0;
    }
    cabLight.pwm(cabLightsBrightness - crankingDim);
    sideLightsSub(sideLightsBrightness);
    headLightsSub(true, true, true, false);
    brakeLightsSub(rearlightDimmedBrightness);
    break;

  }

#endif


  if (taillightsAndIndicatorsCombined)
  {
    if (indicatorLon || hazard || unlock5thWheel || batteryProtection)
      tailLight.pwm(ledcRead(3));
    if (indicatorRon || hazard || unlock5thWheel || batteryProtection)
      sideLight.pwm(ledcRead(4));
  }

#endif
}







void shaker()
{
  int32_t shakerRpm = 0;


  if (engineRunning)
    shakerRpm = map(currentRpm, minRpm, maxRpm, shakerIdle, shakerFullThrottle);
  if (engineStart)
    shakerRpm = shakerStart;
  if (engineStop)
    shakerRpm = shakerStop;


  if (engineRunning || engineStart || engineStop)
    shakerMotor.pwm(shakerRpm);
  else
    shakerMotor.off();
}







void gearboxDetection()
{

  static uint8_t previousGear = 1;
  static bool previousReverse;
  static bool sequentialLock;
  static bool overdrive = false;
  static unsigned long upShiftingMillis;
  static unsigned long downShiftingMillis;
  static unsigned long lastShiftingMillis;

#if defined TRACKED_MODE or defined STEAM_LOCOMOTIVE_MODE
  selectedGear = 2;

#else

#if defined OVERDRIVE && defined VIRTUAL_3_SPEED
  if (!crawlerMode)
  {

    if (currentRpm > 490 && selectedGear == 3 && engineLoad < 5 && currentThrottle > 490 && millis() - lastShiftingMillis > 2000)
    {
      overdrive = true;
    }
    if (!escIsBraking)
    {
      if (currentRpm < 200 && millis() - lastShiftingMillis > 2000)
      {
        overdrive = false;
      }
    }
    else
    {
      if ((currentRpm < 400 || engineLoad > 150) && millis() - lastShiftingMillis > 2000)
      {
        overdrive = false;
      }
    }
    if (selectedGear < 3)
      overdrive = false;
  }
#endif

#if not defined VIRTUAL_16_SPEED_SEQUENTIAL && not defined SEMI_AUTOMATIC

  if (pulseWidth[2] > 1700)
    selectedGear = 3;
  else if (pulseWidth[2] < 1300)
    selectedGear = 1;
  else
    selectedGear = 2;
  if (overdrive && selectedGear == 3)
    selectedGear = 4;
#endif

#if defined VIRTUAL_16_SPEED_SEQUENTIAL
  if (pulseWidth[2] > 1700 && selectedGear < 16 && !sequentialLock)
  {
    sequentialLock = true;
    selectedGear++;
  }
  else if (pulseWidth[2] < 1300 && selectedGear > 1 && !sequentialLock)
  {
    sequentialLock = true;
    selectedGear--;
  }
  if (pulseWidth[2] > 1400 && pulseWidth[2] < 1600)
    sequentialLock = false;
#endif

#if defined SEMI_AUTOMATIC
  if (currentRpm > 490 && selectedGear < 3 && engineLoad < 5 && currentThrottle > 490 && millis() - lastShiftingMillis > 2000)
  {
    selectedGear++;
  }
  if (!escIsBraking)
  {
    if (currentRpm < 200 && selectedGear > 1 && millis() - lastShiftingMillis > 2000)
    {
      selectedGear--;
    }
  }
  else
  {
    if ((currentRpm < 400 || engineLoad > 150) && selectedGear > 1 && millis() - lastShiftingMillis > 2000)
    {
      selectedGear--;
    }
  }
  if (neutralGear || escInReverse)
    selectedGear = 1;
#endif


  if (selectedGear > previousGear)
  {
    gearUpShiftingInProgress = true;
    gearUpShiftingPulse = true;
    shiftingTrigger = true;
    previousGear = selectedGear;
    lastShiftingMillis = millis();
  }


  static uint16_t upshiftingDuration = 700;
  if (!gearUpShiftingInProgress)
    upShiftingMillis = millis();
  if (millis() - upShiftingMillis > upshiftingDuration)
  {
    gearUpShiftingInProgress = false;
  }

#if defined DOUBLE_CLUTCH
  upshiftingDuration = 900;
  doubleClutchInProgress = (millis() - upShiftingMillis >= 500 && millis() - upShiftingMillis < 600);
#endif


  if (selectedGear < previousGear)
  {
    gearDownShiftingInProgress = true;
    gearDownShiftingPulse = true;
    shiftingTrigger = true;
    previousGear = selectedGear;
    lastShiftingMillis = millis();
  }


  if (!gearDownShiftingInProgress)
    downShiftingMillis = millis();
  if (millis() - downShiftingMillis > 300)
  {
    gearDownShiftingInProgress = false;
  }


  if (escInReverse != previousReverse)
  {
    previousReverse = escInReverse;
    shiftingTrigger = true;
  }

#ifdef MANUAL_TRANS_DEBUG
  static unsigned long manualTransDebugMillis;
  if (millis() - manualTransDebugMillis > 100)
  {
    manualTransDebugMillis = millis();
    Serial.printf("MANUAL_TRANS_DEBUG:\n");
    Serial.printf("currentThrottle: %i\n", currentThrottle);
    Serial.printf("selectedGear: %i\n", selectedGear);
    Serial.printf("overdrive: %i\n", overdrive);
    Serial.printf("engineLoad: %i\n", engineLoad);
    Serial.printf("sequentialLock: %s\n", sequentialLock ? "true" : "false");
    Serial.printf("currentRpm: %i\n", currentRpm);
    Serial.printf("currentSpeed: %i\n", currentSpeed);
    Serial.printf("---------------------------------\n");
  }
#endif

#endif
}







void automaticGearSelector()
{

  static unsigned long gearSelectorMillis;
  static unsigned long lastUpShiftingMillis;
  static unsigned long lastDownShiftingMillis;
  uint16_t downShiftPoint = 200;
  uint16_t upShiftPoint = 490;
  static int32_t _currentRpm = 0;



  _currentRpm = currentRpm;



  if (millis() - gearSelectorMillis > 100)
  {
    gearSelectorMillis = millis();


    upShiftPoint = map(engineLoad, 0, 180, 390, 490);
    downShiftPoint = map(engineLoad, 0, 180, 150, 250);

    if (escInReverse)
    {
      selectedAutomaticGear = 0;
    }
    else
    {


      if (millis() - lastDownShiftingMillis > 500 && _currentRpm >= upShiftPoint && engineLoad < 5)
      {
        selectedAutomaticGear++;
        lastUpShiftingMillis = millis();
      }
      if (millis() - lastUpShiftingMillis > 600 && selectedAutomaticGear > 1 && (_currentRpm <= downShiftPoint || engineLoad > 100))
      {
        selectedAutomaticGear--;
        lastDownShiftingMillis = millis();
      }

      selectedAutomaticGear = constrain(selectedAutomaticGear, 1, NumberOfAutomaticGears);
    }

#ifdef AUTO_TRANS_DEBUG
    Serial.printf("AUTO_TRANS_DEBUG:\n");
    Serial.printf("currentThrottle: %i\n", currentThrottle);
    Serial.printf("selectedAutomaticGear: %i\n", selectedAutomaticGear);
    Serial.printf("engineLoad: %i\n", engineLoad);
    Serial.printf("upShiftPoint: %i\n", upShiftPoint);
    Serial.printf("_currentRpm: %i\n", _currentRpm);
    Serial.printf("downShiftPoint: %i\n", downShiftPoint);
    Serial.printf("-----------------------------------\n");
#endif
  }
}







static uint16_t escPulseWidth = 1500;
static uint16_t escPulseWidthOut = 1500;
static uint16_t escSignal = 1500;
static uint8_t motorDriverDuty = 0;
static unsigned long escMillis;
static unsigned long lastStateTime;


static int8_t driveRampRate;
static int8_t driveRampGain;
static int8_t brakeRampRate;
uint16_t escRampTime;



int8_t pulse()
{
  int8_t pulse;
  if (pulseWidth[3] > pulseMaxNeutral[3] && pulseWidth[3] < pulseMaxLimit[3])
    pulse = 1;
  else if (pulseWidth[3] < pulseMinNeutral[3] && pulseWidth[3] > pulseMinLimit[3])
    pulse = -1;
  else
    pulse = 0;
  return pulse;
}
int8_t escPulse()
{
  int8_t escPulse;
  if (escPulseWidth > pulseMaxNeutral[3] && escPulseWidth < pulseMaxLimit[3])
    escPulse = 1;
  else if (escPulseWidth < pulseMinNeutral[3] && escPulseWidth > pulseMinLimit[3])
    escPulse = -1;
  else
    escPulse = 0;
  return escPulse;
}

boolean lowThrottle()
{
  if (pulseWidth[3] < (pulseMaxNeutral[3] + directionChangeLimit) && pulseWidth[3] > (pulseMinNeutral[3] - directionChangeLimit))
    return true;
  else
    return false;
}





void esc()
{


#if defined BATTERY_PROTECTION
  static unsigned long lastBatteryTime;
  static bool outOfFuelMessageLock;
  if (millis() - lastBatteryTime > 300)
  {
    lastBatteryTime = millis();
    batteryVoltage = batteryVolts();
    if (batteryVoltage < batteryCutoffvoltage)
    {
      Serial.printf("Battery protection triggered, slowing down! Battery: %.2f V Threshold: %.2f V \n", batteryVoltage, batteryCutoffvoltage);
      Serial.printf("Disconnect battery to prevent it from overdischarging!\n", batteryVoltage, batteryCutoffvoltage);
      batteryProtection = true;
    }
    if (batteryVoltage > batteryCutoffvoltage + (FULLY_CHARGED_VOLTAGE * numberOfCells))
    {
      batteryProtection = false;
    }

    if (batteryProtection && !outOfFuelMessageLock)
    {
      outOfFuelMessageTrigger = true;
      outOfFuelMessageLock = true;
    }
  }
#endif

#if not defined TRACKED_MODE && not defined AIRPLANE_MODE

#if defined VIRTUAL_3_SPEED
  escRampTime = escRampTimeThirdGear * 10 / virtualManualGearRatio[selectedGear];

#elif defined VIRTUAL_16_SPEED_SEQUENTIAL
  escRampTime = escRampTimeThirdGear * virtualManualGearRatio[selectedGear] / 5;

#elif defined STEAM_LOCOMOTIVE_MODE
  escRampTime = escRampTimeSecondGear;

#else
  if (selectedGear == 1)
    escRampTime = escRampTimeFirstGear;
  if (selectedGear == 2)
    escRampTime = escRampTimeSecondGear;
  if (selectedGear == 3)
    escRampTime = escRampTimeThirdGear;
#endif

  if (automatic || doubleClutch)
  {
    escRampTime = escRampTimeSecondGear;
    if (escInReverse)
      escRampTime = escRampTime * 100 / automaticReverseAccelerationPercentage;
  }


  escRampTime = escRampTime * 100 / globalAccelerationPercentage;


  if (lowRange)
    escRampTime = escRampTime * lowRangePercentage / 100;



  crawlerMode = (masterVolume <= masterVolumeCrawlerThreshold);

  if (crawlerMode)
  {
    escRampTime = crawlerEscRampTime;
    brakeRampRate = map(currentThrottle, 0, 500, 1, 10);
    driveRampRate = 10;
  }
  else
  {
#if defined LOADER_MODE || defined CRANE_MODE

    brakeRampRate = map(currentThrottle, 0, 500, escAccelerationSteps, escBrakeSteps);
    driveRampRate = map(currentThrottle, 0, 500, escAccelerationSteps, escAccelerationSteps);
#else

    brakeRampRate = map(currentThrottle, 0, 500, 1, escBrakeSteps);
    driveRampRate = map(currentThrottle, 0, 500, 1, escAccelerationSteps);
#endif
  }


  if (failSafe)
  {
    brakeRampRate = escBrakeSteps;
    driveRampRate = escBrakeSteps;
  }


  brakeDetect = ((pulse() == 1 && escPulse() == -1) || (pulse() == -1 && escPulse() == 1));

#ifdef ESC_DEBUG
  if (millis() - lastStateTime > 300)
  {
    lastStateTime = millis();
    Serial.printf("ESC_DEBUG:\n");
    Serial.printf("driveState:            %i\n", driveState);
    Serial.printf("pulse():               %i\n", pulse());
    Serial.printf("escPulse():            %i\n", escPulse());
    Serial.printf("brakeDetect:           %s\n", brakeDetect ? "true" : "false");
    Serial.printf("escPulseMin:           %i\n", escPulseMin);
    Serial.printf("escPulseMinNeutral:    %i\n", escPulseMinNeutral);
    Serial.printf("escPulseMaxNeutral:    %i\n", escPulseMaxNeutral);
    Serial.printf("escPulseMax:           %i\n", escPulseMax);
    Serial.printf("brakeRampRate:         %i\n", brakeRampRate);
    Serial.printf("lowRange:              %s\n", lowRange ? "true" : "false");
    Serial.printf("currentRpm:            %i\n", currentRpm);
    Serial.printf("escPulseWidth:         %i\n", escPulseWidth);
    Serial.printf("escPulseWidthOut:      %i\n", escPulseWidthOut);
    Serial.printf("escSignal:             %i\n", escSignal);
    Serial.printf("motorDriverDuty:       %i\n", motorDriverDuty);
    Serial.printf("currentSpeed:          %i\n", currentSpeed);
    Serial.printf("speedLimit:            %i\n", speedLimit);
    Serial.printf("escRampTime:           %i\n", escRampTime);
    Serial.printf("batteryProtection:     %s\n", batteryProtection ? "true" : "false");
    Serial.printf("batteryVoltage:        %.2f\n", batteryVoltage);
    Serial.printf("--------------------------------------\n");
  }
#endif

  if (millis() - escMillis > escRampTime)
  {
    escMillis = millis();


    switch (driveState)
    {

    case 0:
      escIsBraking = false;
      escInReverse = false;
      escIsDriving = false;
      escPulseWidth = pulseZero[3];
#ifdef VIRTUAL_16_SPEED_SEQUENTIAL
      selectedGear = 1;
#endif

      if (pulse() == 1 && engineRunning && !neutralGear)
        driveState = 1;
      if (pulse() == -1 && engineRunning && !neutralGear)
        driveState = 3;
      break;

    case 1:
      escIsBraking = false;
      escInReverse = false;
      escIsDriving = true;
      if (escPulseWidth < pulseWidth[3] && currentSpeed < speedLimit && !batteryProtection)
      {
        if (escPulseWidth >= escPulseMaxNeutral)
          escPulseWidth += (driveRampRate * driveRampGain);
        else
          escPulseWidth = escPulseMaxNeutral;
      }
      if ((escPulseWidth > pulseWidth[3] || batteryProtection) && escPulseWidth > pulseZero[3])
        escPulseWidth -= (driveRampRate * driveRampGain);

      if (gearUpShiftingPulse && shiftingAutoThrottle && !automatic && !doubleClutch)
      {
#if not defined VIRTUAL_3_SPEED && not defined VIRTUAL_16_SPEED_SEQUENTIAL
        escPulseWidth -= currentSpeed / 4;

#endif
        gearUpShiftingPulse = false;
        escPulseWidth = constrain(escPulseWidth, pulseZero[3], pulseMax[3]);
      }
      if (gearDownShiftingPulse && shiftingAutoThrottle && !automatic && !doubleClutch)
      {
#if not defined VIRTUAL_3_SPEED && not defined VIRTUAL_16_SPEED_SEQUENTIAL
        escPulseWidth += 50;

#endif
        gearDownShiftingPulse = false;
        escPulseWidth = constrain(escPulseWidth, pulseZero[3], pulseMax[3]);
      }

      if (pulse() == -1 && escPulse() == 1)
        driveState = 2;
      if (pulse() == -1 && escPulse() == 0)
        driveState = 3;
      if (pulse() == 0 && escPulse() == 0)
        driveState = 0;
      break;

    case 2:
      escIsBraking = true;
      escInReverse = false;
      escIsDriving = false;
      if (escPulseWidth > pulseZero[3])
        escPulseWidth -= brakeRampRate;
      if (escPulseWidth < pulseZero[3] + brakeMargin && pulse() == -1)
        escPulseWidth = pulseZero[3] + brakeMargin;
      if (escPulseWidth < pulseZero[3] && pulse() == 0)
        escPulseWidth = pulseZero[3];

#if not defined HYDROSTATIC_MODE
      if (pulse() == 0 && escPulse() == 1 && !neutralGear)
#else
      if (escPulse() == 0 && lowThrottle() && !neutralGear)
#endif
      {
        driveState = 1;
        airBrakeTrigger = true;
      }
      if (pulse() == 0 && escPulse() == 0)
      {
        driveState = 0;
        airBrakeTrigger = true;
      }
      break;

    case 3:
      escIsBraking = false;
      escInReverse = true;
      escIsDriving = true;
      if (escPulseWidth > pulseWidth[3] && currentSpeed < speedLimit && !batteryProtection)
      {
        if (escPulseWidth <= escPulseMinNeutral)
          escPulseWidth -= (driveRampRate * driveRampGain);
        else
          escPulseWidth = escPulseMinNeutral;
      }
      if ((escPulseWidth < pulseWidth[3] || batteryProtection) && escPulseWidth < pulseZero[3])
        escPulseWidth += (driveRampRate * driveRampGain);

      if (gearUpShiftingPulse && shiftingAutoThrottle && !automatic && !doubleClutch)
      {
#if not defined VIRTUAL_3_SPEED && not defined VIRTUAL_16_SPEED_SEQUENTIAL
        escPulseWidth += currentSpeed / 4;
#endif
        gearUpShiftingPulse = false;
        escPulseWidth = constrain(escPulseWidth, pulseMin[3], pulseZero[3]);
      }
      if (gearDownShiftingPulse && shiftingAutoThrottle && !automatic && !doubleClutch)
      {
#if not defined VIRTUAL_3_SPEED && not defined VIRTUAL_16_SPEED_SEQUENTIAL
        escPulseWidth -= 50;
#endif
        gearDownShiftingPulse = false;
        escPulseWidth = constrain(escPulseWidth, pulseMin[3], pulseZero[3]);
      }

      if (pulse() == 1 && escPulse() == -1)
        driveState = 4;
      if (pulse() == 1 && escPulse() == 0)
        driveState = 1;
      if (pulse() == 0 && escPulse() == 0)
        driveState = 0;
      break;

    case 4:
      escIsBraking = true;
      escInReverse = true;
      escIsDriving = false;
      if (escPulseWidth < pulseZero[3])
        escPulseWidth += brakeRampRate;
      if (escPulseWidth > pulseZero[3] - brakeMargin && pulse() == 1)
        escPulseWidth = pulseZero[3] - brakeMargin;
      if (escPulseWidth > pulseZero[3] && pulse() == 0)
        escPulseWidth = pulseZero[3];

#if not defined HYDROSTATIC_MODE
      if (pulse() == 0 && escPulse() == -1 && !neutralGear)
#else
      if (escPulse() == 0 && lowThrottle() && !neutralGear)
#endif
      {
        driveState = 3;
        airBrakeTrigger = true;
      }
      if (pulse() == 0 && escPulse() == 0)
      {
        driveState = 0;
        airBrakeTrigger = true;
      }
      break;

    }


    if (currentSpeed < clutchEngagingPoint)
    {
      if (!automatic && !doubleClutch)
        driveRampGain = 2;
      else
        driveRampGain = 4;
    }
    else
      driveRampGain = 1;


#ifdef QUICRUN_FUSION
    escPulseWidthOut = reMap(curveQuicrunFusion, escPulseWidth);
#elif defined QUICRUN_16BL30
    escPulseWidthOut = reMap(curveQuicrun16BL30, escPulseWidth);
#else
    escPulseWidthOut = escPulseWidth;
#endif


#ifndef ESC_DIR

    escSignal = map(escPulseWidthOut, escPulseMin, escPulseMax, 1000, 2000);
#else
    escSignal = map(escPulseWidthOut, escPulseMax, escPulseMin, 1000, 2000);
#endif

#if not defined SERVOS_HYDRAULIC_EXCAVATOR && not defined SERVOS_KABOLITE_K336_EXCAVATOR
#if not defined RZ7886_DRIVER_MODE
    mcpwm_set_duty_in_us(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, escSignal);

#else




    if (escSignal > 1500)
    {
      motorDriverDuty = map(escSignal, 1500, 2000, 0, 100);
      mcpwm_set_signal_high(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A);
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B, motorDriverDuty);
      mcpwm_set_duty_type(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_1);
    }
    else if (escSignal < 1500)
    {
      motorDriverDuty = map(escSignal, 1500, 1000, 0, 100);
      mcpwm_set_signal_high(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B);
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, motorDriverDuty);
      mcpwm_set_duty_type(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_1);
    }
    else
    {
      motorDriverDuty = 0;


      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, RZ7886_DRAGBRAKE_DUTY);
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B, RZ7886_DRAGBRAKE_DUTY);
      mcpwm_set_duty_type(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
      mcpwm_set_duty_type(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM_OPR_B, MCPWM_DUTY_MODE_0);
    }
#endif
#endif


    if (escPulseWidth > pulseMaxNeutral[3])
    {
      currentSpeed = map(escPulseWidth, pulseMaxNeutral[3], pulseMax[3], 0, 500);
    }
    else if (escPulseWidth < pulseMinNeutral[3])
    {
      currentSpeed = map(escPulseWidth, pulseMinNeutral[3], pulseMin[3], 0, 500);
    }
    else
      currentSpeed = 0;
  }
#endif
}
# 5332 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void tone(uint8_t pin, unsigned int frequency, unsigned long duration, uint8_t unused = 0)
{


  const uint8_t ledcChannel = 15;
  const uint8_t ledcResolution = 8;


  ledcSetup(ledcChannel, frequency, ledcResolution);
  ledcAttachPin(pin, ledcChannel);
  ledcWrite(ledcChannel, 128);


  delay(duration);


  ledcWrite(ledcChannel, 0);
  ledcDetachPin(pin);
}







float batteryVolts()
{
  static float raw[6];
  static bool initDone = false;
#define VOLTAGE_CALIBRATION (RESISTOR_TO_BATTTERY_PLUS + RESISTOR_TO_GND) / RESISTOR_TO_GND + DIODE_DROP

  if (!initDone)
  {
    for (uint8_t i = 0; i <= 5; i++)
    {
      raw[i] = battery.readVoltage();
    }
    initDone = true;
  }

  raw[5] = raw[4];
  raw[4] = raw[3];
  raw[3] = raw[2];
  raw[2] = raw[1];
  raw[1] = raw[0];

  raw[0] = battery.readVoltage();

  float voltage = (raw[0] + raw[1] + raw[2] + raw[3] + raw[4] + raw[5]) / 6 * VOLTAGE_CALIBRATION;
  return voltage;
}







unsigned long loopDuration()
{
  static unsigned long timerOld;
  unsigned long loopTime;
  unsigned long timer = millis();
  loopTime = timer - timerOld;
  timerOld = timer;
  return loopTime;
}







void triggerHorn()
{
#ifndef CRANE_MODE
  if (!winchEnabled && !unlock5thWheel && !hazard)
#else
  if (!winchEnabled)
#endif
  {
    winchPull = false;
    winchRelease = false;
    legsUp = false;
    legsDown = false;
    rampsUp = false;
    rampsDown = false;


    if (pulseWidth[4] > 1900 && pulseWidth[4] < pulseMaxLimit[4])
    {
      hornTrigger = true;
      hornLatch = true;
    }
    else
    {
      hornTrigger = false;
    }

#if not defined EXCAVATOR_MODE
#ifndef NO_SIREN

    if (pulseWidth[4] < 1100 && pulseWidth[4] > pulseMinLimit[4])
    {
      sirenTrigger = true;
      sirenLatch = true;
    }
    else
    {
      sirenTrigger = false;
    }
#endif
#endif


    static uint32_t bluelightOffDelay = millis();
    if ((pulseWidth[4] < 1300 && pulseWidth[4] > pulseMinLimit[4]) || sirenLatch)
    {
      bluelightOffDelay = millis();
      blueLightTrigger = true;
    }
    if (millis() - bluelightOffDelay > 50)
    {
      blueLightTrigger = false;
    }
  }

  else if (unlock5thWheel)
  {
    winchPull = false;
    winchRelease = false;
    rampsUp = false;
    rampsDown = false;


    if (pulseWidth[4] > 1900 && pulseWidth[4] < pulseMaxLimit[4])
      legsDown = true;
    else
      legsDown = false;


    if (pulseWidth[4] < 1100 && pulseWidth[4] > pulseMinLimit[4])
      legsUp = true;
    else
      legsUp = false;
  }

  else if (hazard)
  {
    winchPull = false;
    winchRelease = false;
    legsUp = false;
    legsDown = false;


    if (pulseWidth[4] > 1900 && pulseWidth[4] < pulseMaxLimit[4])
      rampsDown = true;
    else
      rampsDown = false;


    if (pulseWidth[4] < 1100 && pulseWidth[4] > pulseMinLimit[4])
      rampsUp = true;
    else
      rampsUp = false;
  }

  else
  {
    legsUp = false;
    legsDown = false;
    rampsUp = false;
    rampsDown = false;


    if (pulseWidth[4] > 1900 && pulseWidth[4] < pulseMaxLimit[4])
      winchPull = true;
    else
      winchPull = false;


    if (pulseWidth[4] < 1100 && pulseWidth[4] > pulseMinLimit[4])
      winchRelease = true;
    else
      winchRelease = false;


    if (pulseWidth[4] > pulseMaxNeutral[4] + 120)
      winchSpeed = map(pulseWidth[4], pulseMaxNeutral[4] + 120, pulseMax[4], 1, 100);
    else if (pulseWidth[4] < pulseMinNeutral[4] - 120)
      winchSpeed = map(pulseWidth[4], pulseMinNeutral[4] - 120, pulseMin[4], -1, -100);
    else
      winchSpeed = 0;

    winchSpeed = constrain(winchSpeed, -100, 100);
  }
}







void triggerIndicators()
{

#if not defined EXCAVATOR_MODE

#ifdef AUTO_INDICATORS

  if (pulseWidth[1] > (1500 + indicatorOn))
  {
    L = true;
    R = false;
  }
  if (pulseWidth[1] < (1500 + indicatorOn / 3))
    L = false;


  if (pulseWidth[1] < (1500 - indicatorOn))
  {
    R = true;
    L = false;
  }
  if (pulseWidth[1] > (1500 - indicatorOn / 3))
    R = false;

#else
#if not defined INDICATOR_TOGGLING_MODE


  if (pulseWidth[6] > 1900)
  {
    L = true;
    R = false;
  }
  if (pulseWidth[6] < (1500 - indicatorOn / 3))
    L = false;


  if (pulseWidth[6] < 1100)
  {
    R = true;
    L = false;
  }
  if (pulseWidth[6] > (1500 + indicatorOn / 3))
    R = false;


  static int steeringOld;

  if (pulseWidth[1] < steeringOld - 50)
  {
    if (invertIndicatorResetDirection)
      R = false;
    else
      L = false;
    steeringOld = pulseWidth[1];
  }

  if (pulseWidth[1] > steeringOld + 50)
  {

    if (invertIndicatorResetDirection)
      L = false;
    else
      R = false;
    steeringOld = pulseWidth[1];
  }

#else

  static bool lockL = false;
  static bool lockR = false;


  if (pulseWidth[6] < 2200 && pulseWidth[6] > 1900 && !lockL)
  {
    lockL = true;
    L = !L;
    R = false;
  }
  if (pulseWidth[6] < 1600)
    lockL = false;


  if (pulseWidth[6] > 800 && pulseWidth[6] < 1100 && !lockR)
  {
    lockR = true;
    R = !R;
    L = false;
  }
  if (pulseWidth[6] > 1400)
    lockR = false;

#endif

#endif


  if (swap_L_R_indicators)
  {
    indicatorLon = L;
    indicatorRon = R;
  }
  else
  {
    indicatorLon = R;
    indicatorRon = L;
  }

  if (indicatorLon || indicatorRon)
    hazard = false;

#endif
}







void rcTriggerRead()
{

#if not defined EXCAVATOR_MODE







  static bool lightsStateLock;
  if (functionR75u.toggleLong(pulseWidth[5], 1150) != lightsStateLock)
  {
    if (lightsState >= 5)
      lightsState = 0;
    else
      lightsState++;
    lightsStateLock = !lightsStateLock;
  }


  static bool beamStateLock;
  if (functionR100u.toggleLong(pulseWidth[5], 1000) != beamStateLock)
  {
    headLightsHighBeamOn = !headLightsHighBeamOn;
    beamStateLock = !beamStateLock;
  }


  headLightsFlasherOn = functionR100u.momentary(pulseWidth[5], 1000);


#ifdef JAKE_BRAKE_SOUND
  jakeBrakeRequest = functionR100d.momentary(pulseWidth[5], 2000) && currentRpm > jakeBrakeMinRpm;
#endif


  static bool volumeStateLock;
  static uint8_t volumeIndex = 0;
  if (driveState == 0)
  {
    if (functionR100d.toggleLong(pulseWidth[5], 2000) != volumeStateLock)
    {
      if (volumeIndex < numberOfVolumeSteps - 1)
        volumeIndex++;
      else
        volumeIndex = 0;
      volumeStateLock = !volumeStateLock;
    }
    masterVolume = masterVolumePercentage[volumeIndex];
  }


#ifndef AUTO_ENGINE_ON_OFF
  static bool engineStateLock;
  if (driveState == 0 && (engineState == OFF || engineState == RUNNING))
  {
    if (functionR75d.toggleLong(pulseWidth[5], 1850) != engineStateLock)
    {
      engineOn = !engineOn;
      engineStateLock = !engineStateLock;
    }
  }
#endif






#ifndef AUTO_INDICATORS
  static bool hazardStateLock;
  if (functionL75l.toggleLong(pulseWidth[6], 1150) != hazardStateLock)
  {
    hazard = !hazard;
    hazardStateLock = !hazardStateLock;
  }
#endif


  static bool RotatingBeaconStateLock;
  if (functionL50l.toggleLong(pulseWidth[6], 1750) != RotatingBeaconStateLock)
  {
    rotatingBeaconTrigger = !rotatingBeaconTrigger;
    RotatingBeaconStateLock = !RotatingBeaconStateLock;
  }


  static bool fifthWheelStateLock;
  if (driveState == 0)
  {
    if (functionL75r.toggleLong(pulseWidth[6], 1850) != fifthWheelStateLock)
    {
      unlock5thWheel = !unlock5thWheel;
      fifthWheelStateLock = !fifthWheelStateLock;
    }
  }


#if not defined CRANE_MODE

  mode1 = mode1Trigger.onOff(pulseWidth[8], 1800, 1200);
#ifdef TRANSMISSION_NEUTRAL
  neutralGear = mode1;
#endif


  mode2 = mode2Trigger.onOff(pulseWidth[9], 1800, 1200);
#endif

#if defined MODE2_WINCH
  if (mode2)
    winchEnabled = true;
  else
    winchEnabled = false;

#elif defined MODE2_HYDRAULIC
  if (mode2)
    winchEnabled = true;
  else
    winchEnabled = false;

#elif defined MODE2_TRAILER_UNLOCKING
  static bool fifthWheelStateLock2;
  if (driveState == 0)
  {
    if (mode2 != fifthWheelStateLock2)
    {
      unlock5thWheel = !unlock5thWheel;
      fifthWheelStateLock2 = !fifthWheelStateLock2;
    }
  }

#else
  if (mode2)
    sound1trigger = true;
#endif



#ifndef AUTO_ENGINE_ON_OFF
  static bool engineStateLock2;
  if (driveState == 0 && (engineState == OFF || engineState == RUNNING))
  {
    if (momentary1Trigger.toggleLong(pulseWidth[10], 2000) != engineStateLock2)
    {
      engineOn = !engineOn;
      engineStateLock2 = !engineStateLock2;
    }
  }
#endif


#ifndef AUTO_INDICATORS


#else
  hazard = hazardsTrigger.onOff(pulseWidth[11], 1800, 1200);
#endif

#endif
}







void trailerPresenceSwitchRead()
{
#if not defined THIRD_BRAKELIGHT and not defined RZ7886_DRIVER_MODE
  static unsigned long switchMillis;
  static boolean couplerSwitchStateLatch;

  if (couplerSwitchInteruptLatch)
  {
    switchMillis = millis();
    couplerSwitchInteruptLatch = false;
    couplerSwitchStateLatch = true;
  }

  if (couplerSwitchStateLatch && millis() - switchMillis > 10)
  {
    if (digitalRead(COUPLER_SWITCH_PIN))
    {
      couplingTrigger = true;
      trailerDetected = true;
      couplerSwitchStateLatch = false;
    }
    else
    {
      uncouplingTrigger = true;
      trailerDetected = false;
      couplerSwitchStateLatch = false;
    }
  }
#endif
}
# 5872 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
bool engineStartAnimation()
{
  static bool dirUp = true;
  static uint32_t lastFrameTime = millis();
  static uint16_t rpm = 0;
  static uint16_t speed = 0;
  static int16_t fuel = 0;
  static uint16_t adblue = 0;
  static int16_t currentStep = 0;

  if (millis() - lastFrameTime > 14)
  {
    dashboard.setSpeed(speed);
    dashboard.setRPM(rpm);
    dashboard.setFuelLevel(fuel);
    dashboard.setAdBlueLevel(adblue);

    speed += (dirUp ? 1 : -1) * (SPEED_MAX - SPEED_MIN) / 50;
    rpm += (dirUp ? 1 : -1) * (RPM_MAX - RPM_MIN) / 50;
    fuel += (dirUp ? 1 : -1) * (FUEL_MAX - FUEL_MIN) / 50;
    adblue += (dirUp ? 1 : -1) * (ADBLUE_MAX - ADBLUE_MIN) / 50;
    currentStep = currentStep + (dirUp ? 1 : -1);

    lastFrameTime = millis();

    if (dirUp && currentStep >= 50)
    {
      speed = SPEED_MAX;
      rpm = RPM_MAX;
      fuel = FUEL_MAX;
      adblue = ADBLUE_MAX;
      currentStep = 50;
      dirUp = false;
    }
    else if (!dirUp && currentStep <= 0)
    {
      speed = 0;
      rpm = 0;
      fuel = 0;
      adblue = 0;
      currentStep = 0;
      dirUp = true;
      return true;
    }
  }
  return false;
}


void updateDashboard()
{
  static uint16_t lastFrameTime = millis();
  static bool startAnimationFinished = false;

  static uint16_t rpmNeedle = 0;
  static uint16_t speedNeedle = 0;
  static uint16_t fuelNeedle = 0;
  static uint16_t adblueNeedle = 0;

  if (millis() - lastFrameTime > 40)
  {


    if ((engineState == STARTING || engineState == RUNNING) && !startAnimationFinished)
    {
      startAnimationFinished = engineStartAnimation();
      return;
    }
    else if (engineState == OFF)
    {
      startAnimationFinished = false;
    }

    const DashboardValues values = calculateDashboardValues();

    if (values.speedAvailable && !gearUpShiftingInProgress && !gearDownShiftingInProgress)
    {
      dashboard.setSpeed(values.speed);
    }


#if defined BATTERY_PROTECTION
    dashboard.setVolt(batteryVoltage, CUTOFF_VOLTAGE * numberOfCells);
#endif

    dashboard.setGear(values.gear);


    dashboard.setLeftIndicator(values.leftIndicator);
    dashboard.setRightIndicator(values.rightIndicator);
    dashboard.setLowBeamIndicator(values.lowBeam);
    dashboard.setHighBeamIndicator(values.highBeam);
    dashboard.setFogLightIndicator(values.fogLight);


    if (engineState == RUNNING)
    {
      rpmNeedle = values.rpm;
    }
    else
    {
      if (values.rpm > rpmNeedle)
        rpmNeedle++;
      if (values.rpm < rpmNeedle)
        rpmNeedle--;
    }

    if (values.fuelAvailable && values.fuel > fuelNeedle)
      fuelNeedle++;
    if (values.fuelAvailable && values.fuel < fuelNeedle)
      fuelNeedle--;

    if (values.adblue > adblueNeedle)
      adblueNeedle++;
    if (values.adblue < adblueNeedle)
      adblueNeedle--;

    dashboard.setRPM(rpmNeedle);
    dashboard.setFuelLevel(fuelNeedle);
    dashboard.setAdBlueLevel(adblueNeedle);
    lastFrameTime = millis();
  }
}







void updateRGBLEDs()
{
#if defined NEOPIXEL_ENABLED

  static uint32_t lastNeopixelTime = millis();
  static bool knightRiderLatch = false;
  static bool unionJackLatch = false;
  static bool neopixelShow = false;

#ifdef NEOPIXEL_HIGHBEAM
  static uint32_t lastNeopixelHighbeamTime = millis();
  if (millis() - lastNeopixelHighbeamTime > 20)
  {
    lastNeopixelHighbeamTime = millis();

    if (!knightRiderLatch && !sirenTrigger && !blueLightTrigger && !unionJackLatch)
    {
      if (headLightsHighBeamOn || headLightsFlasherOn)
        fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::White);
      else
        fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::Black);
    }
    neopixelShow = true;
  }
#endif

  switch (neopixelMode)
  {

  case 1:
    if (millis() - lastNeopixelTime > 20)
    {
      lastNeopixelTime = millis();

      uint8_t hue = map(pulseWidth[1], 1000, 2000, 0, 255);

      rgbLEDs[0] = CHSV(hue, hue < 255 ? 255 : 0, hue > 0 ? 255 : 0);
      rgbLEDs[1] = CRGB::Red;
      rgbLEDs[2] = CRGB::White;
      rgbLEDs[3] = CRGB::Yellow;
      rgbLEDs[4] = CRGB::Blue;
      rgbLEDs[5] = CRGB::Green;
      neopixelShow = true;
    }
    break;

  case 2:
    static int16_t increment = 1;
    static int16_t counter = 0;

    if (millis() - lastNeopixelTime > 91)
    {
      lastNeopixelTime = millis();

      if (sirenTrigger || knightRiderLatch)
      {
        if (counter >= NEOPIXEL_COUNT - 1)
          increment = -1;
        if (counter <= 0)
          increment = 1;
        knightRiderLatch = (counter > 0);
        rgbLEDs[counter] = CRGB::Red;
        counter += increment;
      }
      else
      {
        counter = 0;
      }
      for (int i = 0; i < NEOPIXEL_COUNT; i++)
      {
        rgbLEDs[i].nscale8(160);
      }
      neopixelShow = true;
    }
    break;

  case 3:
    static uint32_t lastNeopixelBluelightTime = millis();

    if (millis() - lastNeopixelTime > 20)
    {
      lastNeopixelTime = millis();
      if (blueLightTrigger)
      {
        if (millis() - lastNeopixelBluelightTime > 0)
        {
          rgbLEDs[0] = CRGB::Red;
          rgbLEDs[1] = CRGB::Blue;
          rgbLEDs[3] = CRGB::Red;
          rgbLEDs[4] = CRGB::Blue;
          rgbLEDs[6] = CRGB::Red;
          rgbLEDs[7] = CRGB::Blue;
        }
        if (millis() - lastNeopixelBluelightTime > 160)
        {
          fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::Black);
        }
        if (millis() - lastNeopixelBluelightTime > 300)
        {
          rgbLEDs[0] = CRGB::Blue;
          rgbLEDs[1] = CRGB::Red;
          rgbLEDs[3] = CRGB::Blue;
          rgbLEDs[4] = CRGB::Red;
          rgbLEDs[6] = CRGB::Blue;
          rgbLEDs[7] = CRGB::Red;
        }
        if (millis() - lastNeopixelBluelightTime > 460)
        {
          fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::Black);
        }
        if (millis() - lastNeopixelBluelightTime > 600)
        {
          lastNeopixelBluelightTime = millis();
        }
      }
      else
        fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::Black);
      neopixelShow = true;
    }
    break;

  case 4:
    static uint32_t lastNeopixelUnionJackTime = millis();
    static uint8_t animationStep = 1;

    if (sirenTrigger || unionJackLatch)
    {
      unionJackLatch = true;
      if (millis() - lastNeopixelUnionJackTime > 789)
      {
        lastNeopixelUnionJackTime = millis();
        if (animationStep == 1 || animationStep == 9)
        {
          rgbLEDs[0] = CRGB::Red;
          rgbLEDs[1] = CRGB::Blue;
          rgbLEDs[2] = CRGB::Blue;
          rgbLEDs[3] = CRGB::Red;
          rgbLEDs[4] = CRGB::Red;
          rgbLEDs[5] = CRGB::Blue;
          rgbLEDs[6] = CRGB::Blue;
          rgbLEDs[7] = CRGB::Red;
        }
        if (animationStep == 2 || animationStep == 8)
        {
          rgbLEDs[0] = CRGB::White;
          rgbLEDs[1] = CRGB::Red;
          rgbLEDs[2] = CRGB::Blue;
          rgbLEDs[3] = CRGB::Red;
          rgbLEDs[4] = CRGB::Red;
          rgbLEDs[5] = CRGB::Blue;
          rgbLEDs[6] = CRGB::Red;
          rgbLEDs[7] = CRGB::White;
        }
        if (animationStep == 3 || animationStep == 7)
        {
          rgbLEDs[0] = CRGB::Blue;
          rgbLEDs[1] = CRGB::White;
          rgbLEDs[2] = CRGB::Red;
          rgbLEDs[3] = CRGB::Red;
          rgbLEDs[4] = CRGB::Red;
          rgbLEDs[5] = CRGB::Red;
          rgbLEDs[6] = CRGB::White;
          rgbLEDs[7] = CRGB::Blue;
        }
        if (animationStep == 4 || animationStep == 5 || animationStep == 6)
        {
          rgbLEDs[0] = CRGB::Red;
          rgbLEDs[1] = CRGB::Red;
          rgbLEDs[2] = CRGB::Red;
          rgbLEDs[3] = CRGB::Red;
          rgbLEDs[4] = CRGB::Red;
          rgbLEDs[5] = CRGB::Red;
          rgbLEDs[6] = CRGB::Red;
          rgbLEDs[7] = CRGB::Red;
        }
        if (animationStep == 10)
        {
          fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::Black);
          animationStep = 0;
          unionJackLatch = false;
        }
        animationStep++;
        neopixelShow = true;
      }
    }
    else
    {
      animationStep = 1;
      lastNeopixelUnionJackTime = millis();
    }
    break;

  case 5:
    if (millis() - lastNeopixelTime > 20)
    {
      lastNeopixelTime = millis();

      uint8_t hue = map(pulseWidth[7], 1000, 2000, 0, 255);
      if (hue <= 20)
      {
        fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::Black);
      }
      else if (hue > 20 && hue < 235)
      {
        for (int i = 0; i < NEOPIXEL_COUNT; i++)
        {
          rgbLEDs[i] = CHSV(hue, hue < 255 ? 255 : 0, hue > 0 ? 255 : 0);
        }
      }
      else if (hue >= 235 && hue < 250)
      {
        rgbLEDs[0] = CRGB::Red;
        rgbLEDs[1] = CRGB::White;
        rgbLEDs[2] = CRGB::Red;
      }
      else
      {
        fill_solid(rgbLEDs, NEOPIXEL_COUNT, CRGB::White);
      }
      neopixelShow = true;
    }
    break;
  }


  static uint32_t lastNeopixelRefreshTime = millis();
  if (millis() - lastNeopixelRefreshTime > 20 && neopixelShow)
  {
    lastNeopixelRefreshTime = millis();
    FastLED.show();
    neopixelShow = false;
  }
#endif
}







void excavatorControl()
{
#if defined EXCAVATOR_MODE

  static uint32_t lastFrameTime = millis();
  static uint16_t hydraulicPumpVolumeInternal[17];
  static uint16_t hydraulicPumpVolumeInternalUndelayed;
  static uint16_t hydraulicFlowVolumeInternalUndelayed;
  static uint16_t trackRattleVolumeInternal[9];
  static uint16_t trackRattleVolumeInternalUndelayed;
  static uint16_t lastBucketPulseWidth = pulseWidth[1];
  static uint16_t lastDipperPulseWidth = pulseWidth[2];
  static boolean trackLisRotating = false;
  static boolean trackRisRotating = false;

  if (millis() - lastFrameTime > 4)
  {
    lastFrameTime = millis();



    if (pulseWidth[1] > pulseMaxNeutral[1])
      hydraulicPumpVolumeInternal[1] = map(pulseWidth[1], pulseMaxNeutral[1], pulseMax[1], 0, 100);
    else if (pulseWidth[1] < pulseMinNeutral[1])
      hydraulicPumpVolumeInternal[1] = map(pulseWidth[1], pulseMinNeutral[1], pulseMin[1], 0, 100);
    else
      hydraulicPumpVolumeInternal[1] = 0;


    if (pulseWidth[2] > pulseMaxNeutral[2])
      hydraulicPumpVolumeInternal[2] = map(pulseWidth[2], pulseMaxNeutral[2], pulseMax[2], 0, 100);
    else if (pulseWidth[2] < pulseMinNeutral[2])
      hydraulicPumpVolumeInternal[2] = map(pulseWidth[2], pulseMinNeutral[2], pulseMin[2], 0, 100);
    else
      hydraulicPumpVolumeInternal[2] = 0;


    if (reverseBoomSoundDirection)
    {
      pulseWidth[5] = map(pulseWidth[5], 0, 3000, 3000, 0);
    }

    if (!boomDownwardsHydraulic)
    {
      if (pulseWidth[5] < pulseMinNeutral[5])
        hydraulicPumpVolumeInternal[5] = map(pulseWidth[5], pulseMinNeutral[5], (pulseMin[5] + 200), 0, 100);
      else
        hydraulicPumpVolumeInternal[5] = 0;
    }
    else
    {
      if (pulseWidth[5] > pulseMaxNeutral[5])
        hydraulicPumpVolumeInternal[5] = map(pulseWidth[5], pulseMaxNeutral[5], pulseMax[5], 0, 100);
      else if (pulseWidth[5] < pulseMinNeutral[5])
        hydraulicPumpVolumeInternal[5] = map(pulseWidth[5], pulseMinNeutral[5], pulseMin[5], 0, 100);
      else
        hydraulicPumpVolumeInternal[5] = 0;
    }


    if (pulseWidth[8] > pulseMaxNeutral[8])
      hydraulicPumpVolumeInternal[8] = map(pulseWidth[8], pulseMaxNeutral[8], (pulseMax[8] - 150), 0, 100);
    else if (pulseWidth[8] < pulseMinNeutral[8])
      hydraulicPumpVolumeInternal[8] = map(pulseWidth[8], pulseMinNeutral[8], (pulseMin[8] + 150), 0, 100);
    else
      hydraulicPumpVolumeInternal[8] = 0;


    if (pulseWidth[15] > pulseMaxNeutral[15])
      hydraulicPumpVolumeInternal[15] = map(pulseWidth[15], pulseMaxNeutral[15], (pulseMax[15] - 150), 0, 50);
    else if (pulseWidth[15] < pulseMinNeutral[15])
      hydraulicPumpVolumeInternal[15] = map(pulseWidth[15], pulseMinNeutral[15], (pulseMin[15] + 150), 0, 50);
    else
      hydraulicPumpVolumeInternal[15] = 0;


    if (pulseWidth[16] > pulseMaxNeutral[16])
      hydraulicPumpVolumeInternal[16] = map(pulseWidth[16], pulseMaxNeutral[16], (pulseMax[16] - 150), 0, 50);
    else if (pulseWidth[16] < pulseMinNeutral[16])
      hydraulicPumpVolumeInternal[16] = map(pulseWidth[16], pulseMinNeutral[16], (pulseMin[16] + 150), 0, 50);
    else
      hydraulicPumpVolumeInternal[16] = 0;

#if defined HYDROSTATIC_TRACK_MOTORS


    if (pulseWidth[6] > pulseMaxNeutral[6])
      hydraulicPumpVolumeInternal[6] = map(pulseWidth[6], pulseMaxNeutral[6], pulseMax[6], 0, 95);
    else if (pulseWidth[6] < pulseMinNeutral[6])
      hydraulicPumpVolumeInternal[6] = map(pulseWidth[6], pulseMinNeutral[6], pulseMin[6], 0, 95);
    else
      hydraulicPumpVolumeInternal[6] = 0;


    if (pulseWidth[7] > pulseMaxNeutral[7])
      hydraulicPumpVolumeInternal[7] = map(pulseWidth[7], pulseMaxNeutral[7], pulseMax[7], 0, 95);
    else if (pulseWidth[7] < pulseMinNeutral[7])
      hydraulicPumpVolumeInternal[7] = map(pulseWidth[7], pulseMinNeutral[7], pulseMin[7], 0, 95);
    else
      hydraulicPumpVolumeInternal[7] = 0;
#endif


    hydraulicPumpVolumeInternalUndelayed = constrain(hydraulicPumpVolumeInternal[1] + hydraulicPumpVolumeInternal[2] + hydraulicPumpVolumeInternal[5] + hydraulicPumpVolumeInternal[6] + hydraulicPumpVolumeInternal[7] + hydraulicPumpVolumeInternal[8] + hydraulicPumpVolumeInternal[15] + hydraulicPumpVolumeInternal[16], 0, 100) * map(currentRpm, 0, 500, 30, 100) / 100;

    if (hydraulicPumpVolumeInternalUndelayed < hydraulicPumpVolume)
      hydraulicPumpVolume--;
    if (hydraulicPumpVolumeInternalUndelayed > hydraulicPumpVolume)
      hydraulicPumpVolume++;



    if (pulseWidth[5] > pulseMaxNeutral[5])
      hydraulicFlowVolumeInternalUndelayed = map(pulseWidth[5], pulseMaxNeutral[5], (pulseMax[5] - 200), 0, 100);
    else
      hydraulicFlowVolumeInternalUndelayed = 0;

    if (hydraulicFlowVolumeInternalUndelayed < hydraulicFlowVolume)
      hydraulicFlowVolume--;
    if (hydraulicFlowVolumeInternalUndelayed > hydraulicFlowVolume)
      hydraulicFlowVolume++;



    if (pulseWidth[6] > (1500 + pwmStrokeChainDriveStartRotation))
    {
      trackRattleVolumeInternal[6] = map(pulseWidth[6], (1500 + pwmStrokeChainDriveStartRotation), (1500 + pwmStrokeChainDriveTopSpeed), 0, 100);
      trackLisRotating = true;
    }
    else if (pulseWidth[6] < (1500 - pwmStrokeChainDriveStartRotation))
    {
      trackRattleVolumeInternal[6] = map(pulseWidth[6], (1500 - pwmStrokeChainDriveStartRotation), (1500 - pwmStrokeChainDriveTopSpeed), 0, 100);
      trackLisRotating = true;
    }
    else
    {
      trackRattleVolumeInternal[6] = 0;
      trackLisRotating = false;
    }


    if (pulseWidth[7] > (1500 + pwmStrokeChainDriveStartRotation))
    {
      trackRattleVolumeInternal[7] = map(pulseWidth[7], (1500 + pwmStrokeChainDriveStartRotation), (1500 + pwmStrokeChainDriveTopSpeed), 0, 100);
      trackRisRotating = true;
    }
    else if (pulseWidth[7] < (1500 - pwmStrokeChainDriveStartRotation))
    {
      trackRattleVolumeInternal[7] = map(pulseWidth[7], (1500 - pwmStrokeChainDriveStartRotation), (1500 - pwmStrokeChainDriveTopSpeed), 0, 100);
      trackRisRotating = true;
    }
    else
    {
      trackRattleVolumeInternal[7] = 0;
      trackRisRotating = false;
    }

    if (trackLisRotating || trackRisRotating)
      tracksAreRotating = true;
    else
      tracksAreRotating = false;

    if (engineRunning)
    {
      trackRattleVolumeInternalUndelayed = constrain(trackRattleVolumeInternal[6] + trackRattleVolumeInternal[7], 0, 100) * map(currentRpm, 0, 500, 100, 150) / 100;
      trackRattle2TriggerInterval = max(trackRattleVolumeInternal[6], trackRattleVolumeInternal[7]);
    }
    else
    {
      trackRattleVolumeInternalUndelayed = 0;
      trackRattle2TriggerInterval = 0;
    }

    if (trackRattleVolumeInternalUndelayed < trackRattleVolume)
      trackRattleVolume--;
    if (trackRattleVolumeInternalUndelayed > trackRattleVolume)
      trackRattleVolume++;


    static uint32_t lastTrackRattle2Time = millis();
    trackRattle2TriggerInterval = constrain(trackRattle2TriggerInterval, 0, 100);
    trackRattle2TriggerInterval = map(trackRattle2TriggerInterval, 0, 100, trackRattleIntervalMax, trackRattleIntervalMin);

    if (millis() - lastTrackRattle2Time > trackRattle2TriggerInterval)
    {
      trackRattle2Trigger = true;
      lastTrackRattle2Time = millis();
    }


    hydraulicDependentKnockVolume = map(hydraulicPumpVolume, 0, 100, 50, 100);


    hydraulicLoad = map(hydraulicPumpVolume, 0, 100, 0, 40);


    if (engineRunning && currentRpm > 400)
    {

      if (abs(pulseWidth[1] - lastBucketPulseWidth > 100))
      {
        bucketRattleTrigger = true;
      }
      lastBucketPulseWidth = pulseWidth[1];


      if (abs(pulseWidth[2] - lastDipperPulseWidth > 100))
      {
        bucketRattleTrigger = true;
      }
      lastDipperPulseWidth = pulseWidth[2];
    }
  }
#endif
}







void loaderControl()
{




  if (pulseWidth[2] < pulseMinNeutral[2])
    targetHydraulicRpm[2] = map(pulseWidth[2], pulseMinNeutral[2], (pulseMin[2]), 0, 300);
  else
    targetHydraulicRpm[2] = 0;


  if (pulseWidth[1] < pulseMinNeutral[1])
    targetHydraulicRpm[1] = map(pulseWidth[1], pulseMinNeutral[1], (pulseMin[1]), 0, 150);
  else
    targetHydraulicRpm[1] = 0;

  targetHydraulicRpm[0] = targetHydraulicRpm[1] + targetHydraulicRpm[2];
  currentThrottleHydraulic = targetHydraulicRpm[0];




  if (pulseWidth[2] > pulseMaxNeutral[2])
    hydraulicFlowVolume = map(pulseWidth[2], pulseMaxNeutral[2], (pulseMax[2] - 200), 0, 100);
  else
    hydraulicFlowVolume = 0;
}
# 6501 "C:/Users/tj/scr/Rc_Engine_Sound_ESP32-master/Rc_Engine_Sound_ESP32-master/src/src.ino"
void hydraulicSound(int i, int rpm, int rpmRev, int vol, int volRev)
{
  if (pulseWidth[i] < pulseMinNeutral[i])
  {
    targetHydraulicRpm[i] = map(pulseWidth[i], pulseMinNeutral[i], (pulseMin[i]), 0, rpm);
    hydraulicPumpVolumeArray[i] = map(pulseWidth[i], pulseMinNeutral[i], (pulseMin[i]), 0, vol);
  }
  else if (pulseWidth[i] > pulseMaxNeutral[i])
  {
    targetHydraulicRpm[i] = map(pulseWidth[i], pulseMaxNeutral[i], pulseMax[i], 0, rpmRev);
    hydraulicPumpVolumeArray[i] = map(pulseWidth[i], pulseMaxNeutral[i], pulseMax[i], 0, volRev);
  }
  else
  {
    targetHydraulicRpm[i] = 0;
    hydraulicPumpVolumeArray[i] = 0;
  }
}

void craneControl()
{

  hydraulicSound(1, 300, 0, 50, 0);
  hydraulicSound(2, 300, 300, 50, 50);
  hydraulicSound(8, 250, 250, 50, 50);
  hydraulicSound(7, 300, 300, 50, 50);
  hydraulicSound(9, 200, 200, 50, 50);
  hydraulicSound(12, 1400, 1400, 120, 120);
  hydraulicSound(13, 100, 100, 10, 10);
  hydraulicSound(14, 100, 100, 10, 10);
  hydraulicSound(15, 100, 100, 10, 10);
  hydraulicSound(16, 100, 100, 10, 10);

  targetHydraulicRpm[0] = targetHydraulicRpm[1] + targetHydraulicRpm[2] + targetHydraulicRpm[7] + targetHydraulicRpm[8] + targetHydraulicRpm[9] + targetHydraulicRpm[12] + targetHydraulicRpm[13] + targetHydraulicRpm[14] + targetHydraulicRpm[15] + targetHydraulicRpm[16];
  currentThrottleHydraulic = targetHydraulicRpm[0];
  hydraulicPumpVolume = hydraulicPumpVolumeArray[1] + hydraulicPumpVolumeArray[2] + hydraulicPumpVolumeArray[7] + hydraulicPumpVolumeArray[8] + hydraulicPumpVolumeArray[9] + hydraulicPumpVolumeArray[12] + hydraulicPumpVolumeArray[13] + hydraulicPumpVolumeArray[14] + hydraulicPumpVolumeArray[15] + hydraulicPumpVolumeArray[16];



  if (pulseWidth[1] > pulseMaxNeutral[1])
    hydraulicFlowVolume = map(pulseWidth[1], pulseMaxNeutral[1], (pulseMax[1] - 200), 0, 100);
  else
    hydraulicFlowVolume = 0;


  hydraulicDependentKnockVolume = map(targetHydraulicRpm[0], 0, 100, 50, 100);
}







void dumpBedControl()
{



  if (pulseWidth[7] < pulseMinNeutral[7])
    targetHydraulicRpm[0] = map(pulseWidth[7], pulseMinNeutral[7], (pulseMin[7]), 0, 350);
  else
    targetHydraulicRpm[0] = 0;



  if (targetHydraulicRpm[0] > 100)
    hydraulicPumpVolume = map(targetHydraulicRpm[0], 100, 350, 0, 30);
  else
    hydraulicPumpVolume = 0;



  if (pulseWidth[7] > pulseMaxNeutral[7])
    hydraulicFlowVolume = map(pulseWidth[7], pulseMaxNeutral[7], (pulseMax[7] - 200), 0, 100);
  else
    hydraulicFlowVolume = 0;


  hydraulicDependentKnockVolume = map(targetHydraulicRpm[0], 0, 80, 50, 100);
  currentThrottleHydraulic = targetHydraulicRpm[0];
}







void hookLiftControl()
{

  hydraulicSound(7, 350, 350, 30, 30);
  hydraulicSound(16, 250, 250, 20, 20);

  targetHydraulicRpm[0] = targetHydraulicRpm[1] + targetHydraulicRpm[2] + targetHydraulicRpm[7] + targetHydraulicRpm[8] + targetHydraulicRpm[9] + targetHydraulicRpm[12] + targetHydraulicRpm[13] + targetHydraulicRpm[14] + targetHydraulicRpm[15] + targetHydraulicRpm[16];
  currentThrottleHydraulic = targetHydraulicRpm[0];
  hydraulicPumpVolume = hydraulicPumpVolumeArray[1] + hydraulicPumpVolumeArray[2] + hydraulicPumpVolumeArray[7] + hydraulicPumpVolumeArray[8] + hydraulicPumpVolumeArray[9] + hydraulicPumpVolumeArray[12] + hydraulicPumpVolumeArray[13] + hydraulicPumpVolumeArray[14] + hydraulicPumpVolumeArray[15] + hydraulicPumpVolumeArray[16];


  hydraulicDependentKnockVolume = map(targetHydraulicRpm[0], 0, 100, 50, 100);
}







void steamLocomotiveControl()
{
#if defined STEAM_LOCOMOTIVE_MODE
  static uint32_t lastFrameTime = millis();
  if (millis() - lastFrameTime > 4)
  {
    lastFrameTime = millis();


    if (currentSpeed > 1)
      trackRattleVolume = map(currentSpeed, 1, 500, 10, trackRattleVolumePercentage);
    else
      trackRattleVolume = 0;
  }
#endif
}







void trailerControl()
{
#if defined ENABLE_WIRELESS

  static unsigned long espNowMillis;

  uint8_t taillightOld = 0;
  uint8_t sidelightOld = 0;
  uint8_t reversingLightOld = 0;
  uint8_t indicatorLOld = 0;
  uint8_t indicatorROld = 0;
  bool legsUpOld = false;
  bool legsdownOld = false;
  bool rampsUpOld = false;
  bool rampsdownOld = false;
  bool beaconsOnOld = false;

  if (millis() - espNowMillis > pollRate)
  {
    espNowMillis = millis();


    taillightOld = trailerData.tailLight;
    sidelightOld = trailerData.sideLight;
    reversingLightOld = trailerData.reversingLight;
    indicatorLOld = trailerData.indicatorL;
    indicatorROld = trailerData.indicatorR;
    legsUpOld = trailerData.legsUp;
    legsdownOld = trailerData.legsDown;
    rampsUpOld = trailerData.rampsUp;
    rampsdownOld = trailerData.rampsDown;
    beaconsOnOld = trailerData.beaconsOn;



#ifdef TRAILER_LIGHTS_TRAILER_PRESENCE_SWITCH_DEPENDENT
    if (trailerDetected)
    {
      trailerData.tailLight = constrain(ledcRead(2), 0, 255);
      trailerData.sideLight = constrain(ledcRead(8), 0, 255);
      trailerData.reversingLight = constrain(ledcRead(6), 0, 255);
      trailerData.indicatorL = constrain(ledcRead(3), 0, 255);
      trailerData.indicatorR = constrain(ledcRead(4), 0, 255);
    }
    else
    {
      trailerData.tailLight = 0;
      trailerData.sideLight = 0;
      trailerData.reversingLight = 0;
      trailerData.indicatorL = 0;
      trailerData.indicatorR = 0;
    }
#else
    trailerData.tailLight = constrain(ledcRead(2), 0, 255);
    trailerData.sideLight = constrain(ledcRead(8), 0, 255);
    trailerData.reversingLight = constrain(ledcRead(6), 0, 255);
    trailerData.indicatorL = constrain(ledcRead(3), 0, 255);
    trailerData.indicatorR = constrain(ledcRead(4), 0, 255);
#endif

    trailerData.legsUp = legsUp;
    trailerData.legsDown = legsDown;
    trailerData.rampsUp = rampsUp;
    trailerData.rampsDown = rampsDown;
    trailerData.beaconsOn = blueLightTrigger;


    if (taillightOld != trailerData.tailLight ||
        sidelightOld != trailerData.sideLight ||
        reversingLightOld != trailerData.reversingLight ||
        indicatorLOld != trailerData.indicatorL ||
        indicatorROld != trailerData.indicatorR ||
        legsUpOld != trailerData.legsUp ||
        legsdownOld != trailerData.legsDown ||
        rampsUpOld != trailerData.rampsUp ||
        rampsdownOld != trailerData.rampsDown ||
        beaconsOnOld != trailerData.beaconsOn)
    {


      esp_err_t result = esp_now_send(0, (uint8_t *)&trailerData, sizeof(trailerData));

#ifdef ESPNOW_DEBUG


      Serial.printf("ESP-NOW data sent: %s\n", result == ESP_NOW_SEND_SUCCESS ? "OK" : "FAILED");
#endif
    }
  }
#endif
}







void loop()
{

#if defined SBUS_COMMUNICATION
  readSbusCommands();
  mcpwmOutput();

#elif defined IBUS_COMMUNICATION
  readIbusCommands();
  mcpwmOutput();

#elif defined SUMD_COMMUNICATION
  readSumdCommands();
  mcpwmOutput();

#elif defined PPM_COMMUNICATION
  readPpmCommands();
  mcpwmOutput();

#else

  readPwmSignals();
#endif


  triggerHorn();


  triggerIndicators();

  if (xSemaphoreTake(xRpmSemaphore, portMAX_DELAY))
  {

    mapThrottle();


    rcTriggerRead();


#if defined EXCAVATOR_MODE
    excavatorControl();
#endif


#if defined LOADER_MODE
    loaderControl();
#endif


#if defined CRANE_MODE
    craneControl();
#endif


#if defined DUMP_BED
    dumpBedControl();
#endif


#if defined HOOK_LIFT
    hookLiftControl();
#endif


#if defined STEAM_LOCOMOTIVE_MODE
    steamLocomotiveControl();
#endif


#if defined SPI_DASHBOARD
    updateDashboard();
#endif
    xSemaphoreGive(xRpmSemaphore);
  }


#if not defined THIRD_BRAKELIGHT and not defined RZ7886_DRIVER_MODE and not defined SERVOS_HYDRAULIC_EXCAVATOR and not defined SERVOS_KABOLITE_K336_EXCAVATOR
  trailerPresenceSwitchRead();
#endif


#if defined NEOPIXEL_ENABLED
  updateRGBLEDs();
#endif


  trailerControl();


  webInterface();


  serialInterface();


#if defined CORE_DEBUG
  Serial.print("Running on core ");
  Serial.println(coreId);
#endif


  rtc_wdt_feed();
}







void Task1code(void *pvParameters)
{
  for (;;)
  {




    dacOffsetFade();

    if (xSemaphoreTake(xRpmSemaphore, portMAX_DELAY))
    {

      engineMassSimulation();


      if (automatic || doubleClutch)
        automaticGearSelector();
      xSemaphoreGive(xRpmSemaphore);
    }


    engineOnOff();


    if (autoZeroDone)
      led();

#if not defined SPI_DASHBOARD

    shaker();
#endif


    gearboxDetection();


    esc();


    loopTime = loopDuration();


    rtc_wdt_feed();
  }
}