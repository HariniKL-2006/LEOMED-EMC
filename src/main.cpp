#include <Nextion.h>
#include "freertos/queue.h"
#include <EEPROM.h>

// =====================================================================
//  1. HARDWARE
// =====================================================================
#define SENSOR_PIN        4      // MP3V5050V VOUT (analog)
#define MOTOR_PIN         6      // vacuum motor PWM, inverted: 255 = OFF
#define FLUID_PIN         38      // fluid pump / valve (ON/OFF)  <-- CHECK THIS PIN
#define BUZZER_PIN        7      // buzzer (tone)
#define MUTE_PIN          11     // mute button (to GND, internal pull-up)
#define BATT_ADC_PIN      15     // battery divider
#define NEXTION_TX        17     // ESP32 TX -> display RX (via level shifter)
#define NEXTION_RX        18     // ESP32 RX <- display TX (via level shifter)
#define LEVEL_SHIFTER_EN  9      // level shifter enable (HIGH = on)

#define MOTOR_PWM_OFF     255
#define BUZZER_FREQ       500    // Hz
#define BEEP_MS           1000   // beep on/off time

// Battery divider: R1 = 30k (top), R2 = 10k (bottom)
#define ADC_REF_VOLTAGE   3.3
#define ADC_RESOLUTION    4095.0
const float R1 = 30000.0, R2 = 10000.0;
const float BATT_CAL_OFFSET = 0.55f;   // old calibration, re-check with a multimeter

#define PRESSURE_SETPOINT_MIN 5     // mmHg
#define PRESSURE_SETPOINT_MAX 250   // mmHg

#define nexSerial nextionSerial
HardwareSerial nextionSerial(1);

// ---- EEPROM map ----
#define EEPROM_SIZE                  64
#define EEPROM_ADDR_MASTER_MODE      0
#define EEPROM_ADDR_BRIGHTNESS       1
#define EEPROM_ADDR_PRESVAA_PRESSURE 10
#define EEPROM_ADDR_FRESVAA_PRESSURE 20   // 4 bytes each
#define EEPROM_ADDR_FRESVAA_RUN_H    24
#define EEPROM_ADDR_FRESVAA_RUN_M    28
#define EEPROM_ADDR_FRESVAA_DWELL_H  32
#define EEPROM_ADDR_FRESVAA_DWELL_M  36
#define EEPROM_ADDR_FRESVAA_FLUID_VOL 40
#define EEPROM_ADDR_FRESVAA_COUNT    44
#define EEPROM_ADDR_PRESVAAI_PRESSURE 50
#define EEPROM_ADDR_PRESVAAI_RUN_H   51
#define EEPROM_ADDR_PRESVAAI_RUN_M   52
#define EEPROM_ADDR_PRESVAAI_REST_H  53
#define EEPROM_ADDR_PRESVAAI_REST_M  54
#define EEPROM_ADDR_ATM_MV           56   // 2 bytes: saved atmosphere mV

enum OperatingMode { MODE_STOPPED = 0, MODE_PRESVAA = 1, MODE_FRESVAA = 2, MODE_PRESVAAI = 3 };

// ---- RTOS ----
struct NexCmd { char s[56]; };
QueueHandle_t     nextionCommandQueue;
SemaphoreHandle_t nextionMutex;

// =====================================================================
//  2. SENSOR + PID PARAMETERS (same values as your working PID sketch)
// =====================================================================
const float SENSOR_VS    = 3.3f;
const float MV_PER_MMHG  = SENSOR_VS * 0.018f * 1000.0f / 7.50062f;   // ~7.92

const uint32_t PID_DT_MS      = 50;
const float OVER_VAC          = 300;      // emergency cutoff (mmHg)
const float MIN_EFFORT        = 60;       // lowest PWM effort where motor spins
const float RESTART_BAND      = 5.0f;     // restart pump when vacuum falls this far below setpoint
const float GOOD_TOL          = 8;        // |error| (mmHg) counted as "on target"
const uint32_t LEAK_ALARM_MS  = 60000;    // off-target this long -> buzzer

float Kp = 2.5f, Ki = 0.8f, Kd = 0.15f;

float vAtmMv   = 3100;
float vac      = 0;
float setpoint = 0;
float integ = 0, lastMeas = 0, dFilt = 0, effort = 0;
bool  holding  = false;                   // true = target reached, motor off
volatile bool sensorFault = false;
volatile bool pressureOk  = true;

// =====================================================================
//  3. GLOBAL STATE
// =====================================================================
unsigned long startupTime = 0;
volatile int  motorflag = 0;
volatile bool motorRunning = false;
volatile int  buzzeron = 0;
volatile bool buzzerSilenced = false;
volatile bool countdown_active = false;

int p = 0;                       // user setpoint (mmHg)
int mutePressCount = 0;
unsigned long badSince = 0;

enum PresvaaiState { IDLE, PRESVAAI_RUNNING, PRESVAAI_RESTING };
volatile PresvaaiState presvaaiCurrentState = IDLE;
uint32_t presvaai_set_pressure = 0;
uint32_t presvaai_run_hours = 0, presvaai_run_minutes = 0;
uint32_t presvaai_rest_hours = 0, presvaai_rest_minutes = 0;

int  freshva_activate = 0;
int  count = 0;
int  d = 0;
bool fluid_running = false;
uint32_t presvaa_val = 0, ho = 0, mi = 0, h1 = 0, m1 = 0, fv = 0;
uint32_t hours = 0, minutes = 0, seconds = 0;

// =====================================================================
//  4. NEXTION OBJECTS (unchanged)
// =====================================================================
NexButton setBtn = NexButton(3, 2, "set");
NexNumber setval = NexNumber(3, 6, "sval");

NexNumber ppres = NexNumber(4, 3, "ppres");
NexNumber ap = NexNumber(4, 4, "ap");
NexText   s1 = NexText(4, 5, "s1");
NexButton end = NexButton(4, 5, "end");

NexNumber presvaa_i_pressure_set = NexNumber(5, 3, "n16");
NexNumber runtime_hour = NexNumber(5, 5, "h1");
NexNumber runtime_min = NexNumber(5, 6, "m1");
NexNumber resttime_hour = NexNumber(5, 8, "h2");
NexNumber resttime_min = NexNumber(5, 7, "m2");
NexButton presvaai_set = NexButton(5, 11, "b0");

NexButton endPresvaaiRun = NexButton(6, 2, "b2");
NexButton endPresvaaiRest = NexButton(7, 2, "b2");

NexNumber fresvaa_pressure_1 = NexNumber(8, 4, "n17");
NexNumber set_time_hour = NexNumber(8, 6, "h1");
NexNumber set_time_min = NexNumber(8, 7, "m1");
NexNumber dwell_time_hour = NexNumber(8, 8, "h2");
NexNumber dwell_time_min = NexNumber(8, 9, "m2");
NexNumber fluid_volume = NexNumber(8, 10, "f0");
NexButton fresvaaset = NexButton(8, 5, "fresvaaset");
NexButton prime = NexButton(8, 12, "prime");
NexButton endfresvaamotor = NexButton(8, 11, "b1");

NexButton endfresvaa = NexButton(9, 6, "b1");
NexButton end_flow = NexButton(10, 4, "b1");
NexButton end_dwell = NexButton(11, 3, "b1");

NexSlider h0 = NexSlider(13, 2, "h0");
NexButton mainMenuButton = NexButton(13, 3, "b0");

NexTouch* nex_listen_list[] = {
  &setBtn, &end, &fresvaaset, &prime, &endfresvaa, &end_flow, &end_dwell,
  &presvaai_set, &endPresvaaiRun, &endPresvaaiRest, &h0, &mainMenuButton,
  &endfresvaamotor, NULL
};

// =====================================================================
//  5. PROTOTYPES
// =====================================================================
void queueNextionCommand(const String& cmd);
void sendNextionCommand(const char* cmd);
void fresvaa_task();
void stopAllModesAndSaveState();
int  computeBatteryLevel();
int  getBatteryLevel();
void setBtnCallback(void* ptr);
void endAllCallback(void* ptr);
void endfresvaamotorcallback(void* ptr);
void primecallback(void* ptr);
void fresvaasetcallback(void* ptr);
void presvaai_setcallback(void* ptr);
void h0PopCallback(void* ptr);
void b0PopCallback(void* ptr);
void nextionListenerTask(void* pv);
void nextionSenderTask(void* pv);
void mainControlTask(void* pv);
void countdownTask(void* pv);
void batteryMonitorTask(void* pv);
void buzzerAndMuteTask(void* pv);

// =====================================================================
//  6. EEPROM HELPERS
// =====================================================================
bool performEepromUpdate(int address, uint8_t value) {
  if (EEPROM.read(address) != value) { EEPROM.write(address, value); return true; }
  return false;
}

template <typename T>
bool performEepromPut(int address, const T& newValue) {
  T oldValue;
  EEPROM.get(address, oldValue);
  if (memcmp(&oldValue, &newValue, sizeof(T)) != 0) { EEPROM.put(address, newValue); return true; }
  return false;
}

// =====================================================================
//  7. SENSOR + MOTOR + PID
// =====================================================================
void setMotor(float e) {                       // effort 0..255 (0 = off)
  e = constrain(e, 0.0f, 255.0f);
  analogWrite(MOTOR_PIN, MOTOR_PWM_OFF - (int)e);
}
void motorOff() { effort = 0; analogWrite(MOTOR_PIN, MOTOR_PWM_OFF); }

float readMv() {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(SENSOR_PIN);
  return s / 16.0f;
}

void tare() {                                  // motor off, system vented
  motorOff();
  delay(300);
  float s = 0;
  for (int i = 0; i < 32; i++) { s += readMv(); delay(5); }
  vAtmMv = s / 32.0f;
  Serial.printf("Tare: atmosphere = %.0f mV\n", vAtmMv);
}

// Stopped at boot -> tare and save. Resuming a therapy -> the wound may still
// hold vacuum, so use the last saved atmosphere value instead of re-taring.
void initAtmosphere(bool allowTare) {
  uint16_t saved = 0;
  EEPROM.get(EEPROM_ADDR_ATM_MV, saved);
  if (allowTare) {
    tare();
    if (vAtmMv >= 2800 && vAtmMv <= 3250) {
      uint16_t v = (uint16_t)vAtmMv;
      if (performEepromPut(EEPROM_ADDR_ATM_MV, v)) EEPROM.commit();
      return;
    }
  }
  vAtmMv = (saved >= 2800 && saved <= 3250) ? saved : 3100;
  Serial.printf("Using saved atmosphere = %.0f mV\n", vAtmMv);
}

void readVacuum() {
  float mv = readMv();
  if (mv < 40 || mv > 3250) { sensorFault = true; return; }
  sensorFault = false;
  vac = 0.7f * vac + 0.3f * ((vAtmMv - mv) / MV_PER_MMHG);
}

void resetPid() { integ = 0; dFilt = 0; lastMeas = vac; holding = false; }

void setTargetMmHg(float mmHg) {
  setpoint = constrain(mmHg, (float)PRESSURE_SETPOINT_MIN, (float)PRESSURE_SETPOINT_MAX);
  resetPid();
}

void controlStep(float dt) {
  readVacuum();

  if (motorflag != 1) {                        // not running
    motorRunning = false; motorOff(); resetPid(); pressureOk = true; return;
  }
  motorRunning = true;

  if (sensorFault || vac > OVER_VAC) {         // safety
    motorOff(); resetPid(); pressureOk = false; return;
  }

  float err = setpoint - vac;

  // reached target -> motor OFF and stay off
  if (!holding && vac >= setpoint) { holding = true; integ = 0; dFilt = 0; }
  // leak: vacuum dropped RESTART_BAND below target -> PID again
  if (holding && vac < setpoint - RESTART_BAND) { holding = false; integ = 0; dFilt = 0; lastMeas = vac; }

  pressureOk = holding || fabsf(err) <= GOOD_TOL;

  if (holding) { motorOff(); lastMeas = vac; return; }

  // pumping down: PID
  float dMeas = (vac - lastMeas) / dt;         // derivative on measurement
  lastMeas = vac;
  dFilt = 0.7f * dFilt + 0.3f * dMeas;

  float out = Kp * err + integ - Kd * dFilt;
  float sat = constrain(out, 0.0f, 255.0f);
  if (out == sat || (out > 255 && err < 0) || (out < 0 && err > 0)) integ += Ki * err * dt;  // anti-windup
  integ = constrain(integ, 0.0f, 255.0f);

  effort = (sat < 1) ? 0 : MIN_EFFORT + sat * (255 - MIN_EFFORT) / 255.0f;
  setMotor(effort);
}

// Status text (s1/t0 visible when off target) + leak/fault alarm + display values
void updateStatusAndAlarm() {
  static unsigned long lastUi = 0;
  bool bad = (motorflag == 1) && !pressureOk;

  if (!bad) badSince = millis();
  if (motorflag == 1 && (sensorFault || (bad && millis() - badSince >= LEAK_ALARM_MS))) {
    if (buzzeron == 0) { buzzeron = 1; buzzerSilenced = false; }
  } else {
    buzzeron = 0; buzzerSilenced = false;
  }

  if (millis() - lastUi < 500) return;
  lastUi = millis();

  queueNextionCommand(bad ? "vis s1,1" : "vis s1,0");
  queueNextionCommand(bad ? "vis t0,1" : "vis t0,0");

  if (motorflag == 1) {                        // setpoint when on target, real value otherwise
    int shown = pressureOk ? p : (int)max(vac, 0.0f);
    queueNextionCommand("ap.val=" + String(shown));
    queueNextionCommand("ap2.val=" + String(shown));
  }
  Serial.printf("%s set:%.0f meas:%.1f effort:%.0f\n", holding ? "HOLD" : "RUN ", setpoint, vac, effort);
}

// =====================================================================
//  8. MODE STOP / RESUME
// =====================================================================
void stopAllModesAndSaveState() {
  motorflag = 0;
  motorRunning = false;
  fluid_running = false;
  countdown_active = false;
  motorOff();
  digitalWrite(FLUID_PIN, LOW);
  freshva_activate = 0;
  presvaaiCurrentState = IDLE;
  count = 0;
  d = 0;
  buzzeron = 0;
  mutePressCount = 1;
  if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) EEPROM.commit();
  Serial.println("[SYSTEM] All modes stopped. State saved.");
  queueNextionCommand("page 2");
}

void resumePresvaaState(int speed) {
  Serial.println("Resuming Presvaa state...");
  p = constrain(speed, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  presvaa_val = p;
  setTargetMmHg(p);
  motorflag = 1;
  motorRunning = true;
  badSince = millis();
  startupTime = millis();
  buzzeron = 0;
  mutePressCount = 1;
  queueNextionCommand("page 4");
  vTaskDelay(pdMS_TO_TICKS(100));
  queueNextionCommand("ppres.val=" + String(p));
}

void resumeFresvaaState() {
  Serial.println("Resuming FRESVAA mode (RUN phase).");
  EEPROM.get(EEPROM_ADDR_FRESVAA_PRESSURE, presvaa_val);
  EEPROM.get(EEPROM_ADDR_FRESVAA_RUN_H, ho);
  EEPROM.get(EEPROM_ADDR_FRESVAA_RUN_M, mi);
  EEPROM.get(EEPROM_ADDR_FRESVAA_DWELL_H, h1);
  EEPROM.get(EEPROM_ADDR_FRESVAA_DWELL_M, m1);
  EEPROM.get(EEPROM_ADDR_FRESVAA_FLUID_VOL, fv);
  EEPROM.get(EEPROM_ADDR_FRESVAA_COUNT, count);
  hours = ho; minutes = mi; seconds = 0;
  fresvaa_task();
}

void resumePresvaaiState() {
  Serial.println("Resuming PRESVAAi mode...");
  presvaai_set_pressure  = EEPROM.read(EEPROM_ADDR_PRESVAAI_PRESSURE);
  presvaai_run_hours     = EEPROM.read(EEPROM_ADDR_PRESVAAI_RUN_H);
  presvaai_run_minutes   = EEPROM.read(EEPROM_ADDR_PRESVAAI_RUN_M);
  presvaai_rest_hours    = EEPROM.read(EEPROM_ADDR_PRESVAAI_REST_H);
  presvaai_rest_minutes  = EEPROM.read(EEPROM_ADDR_PRESVAAI_REST_M);
  startupTime = millis();

  p = constrain((int)presvaai_set_pressure, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  setTargetMmHg(p);
  motorflag = 1;
  badSince = millis();
  hours = presvaai_run_hours; minutes = presvaai_run_minutes; seconds = 0;
  buzzeron = 0;

  queueNextionCommand("page 6");
  vTaskDelay(pdMS_TO_TICKS(50));
  queueNextionCommand("n16.val=" + String(p));
  queueNextionCommand("runh.val=" + String(hours));
  queueNextionCommand("runm.val=" + String(minutes));

  presvaaiCurrentState = PRESVAAI_RUNNING;
  countdown_active = true;
}

// =====================================================================
//  9. SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);

  nextionCommandQueue = xQueueCreate(40, sizeof(NexCmd));
  nextionMutex = xSemaphoreCreateMutex();
  EEPROM.begin(EEPROM_SIZE);
  if (nextionCommandQueue == NULL || nextionMutex == NULL) {
    Serial.println("FATAL ERROR: Could not create RTOS objects!");
    while (1);
  }

  analogReadResolution(12);
  analogSetPinAttenuation(BATT_ADC_PIN, ADC_11db);
  analogSetPinAttenuation(SENSOR_PIN, ADC_11db);

  // Outputs off first
  pinMode(MUTE_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(MOTOR_PIN, OUTPUT);
  pinMode(FLUID_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(FLUID_PIN, LOW);
  motorOff();

  // Level shifter ON, then start the display UART
  pinMode(LEVEL_SHIFTER_EN, OUTPUT);
  digitalWrite(LEVEL_SHIFTER_EN, HIGH);
  delay(100);
  nexSerial.begin(9600, SERIAL_8N1, NEXTION_RX, NEXTION_TX);
  nexInit();

  // Callbacks: every END button runs the same stop routine
  setBtn.attachPush(setBtnCallback);
  end.attachPush(endAllCallback);
  fresvaaset.attachPush(fresvaasetcallback);
  prime.attachPush(primecallback);
  endfresvaa.attachPush(endAllCallback);
  end_flow.attachPush(endAllCallback);
  end_dwell.attachPush(endAllCallback);
  presvaai_set.attachPush(presvaai_setcallback);
  endPresvaaiRun.attachPush(endAllCallback);
  endPresvaaiRest.attachPush(endAllCallback);
  h0.attachPop(h0PopCallback);
  endfresvaamotor.attachPush(endfresvaamotorcallback);
  mainMenuButton.attachPush(b0PopCallback);

  queueNextionCommand("j0.val=20");
  delay(500);
  int savedBrightness = EEPROM.read(EEPROM_ADDR_BRIGHTNESS);
  if (savedBrightness < 20 || savedBrightness > 100) {
    savedBrightness = 75;
    performEepromUpdate(EEPROM_ADDR_BRIGHTNESS, savedBrightness);
    EEPROM.commit();
  }
  char dimsCommand[15];
  sprintf(dimsCommand, "dims=%d", savedBrightness);
  sendNextionCommand(dimsCommand);
  delay(1500);

  int savedMode = EEPROM.read(EEPROM_ADDR_MASTER_MODE);
  Serial.printf("Found saved mode on startup: %d\n", savedMode);
  initAtmosphere(savedMode == MODE_STOPPED || savedMode > MODE_PRESVAAI);
  vac = 0;
  readVacuum();

  switch (savedMode) {
    case MODE_STOPPED:  break;
    case MODE_PRESVAA:  resumePresvaaState(EEPROM.read(EEPROM_ADDR_PRESVAA_PRESSURE)); break;
    case MODE_FRESVAA:  resumeFresvaaState(); break;
    case MODE_PRESVAAI: resumePresvaaiState(); break;
    default:
      performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED);
      EEPROM.commit();
      break;
  }

  xTaskCreatePinnedToCore(nextionListenerTask, "NexListener",   4096, NULL, 6, NULL, 0);
  xTaskCreatePinnedToCore(nextionSenderTask,   "NexSender",     3072, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(mainControlTask,     "MainControl",   6144, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(countdownTask,       "CountdownTask", 3072, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(batteryMonitorTask,  "BatteryMon",    3072, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(buzzerAndMuteTask,   "BuzzerMute",    3072, NULL, 1, NULL, 1);
}

void loop() { vTaskDelete(NULL); }

// =====================================================================
//  10. RTOS TASKS
// =====================================================================
void nextionListenerTask(void* pv) {
  for (;;) { nexLoop(nex_listen_list); vTaskDelay(pdMS_TO_TICKS(20)); }
}

void nextionSenderTask(void* pv) {
  NexCmd c;
  for (;;) {
    if (xQueueReceive(nextionCommandQueue, &c, portMAX_DELAY) == pdPASS) sendNextionCommand(c.s);
  }
}

void dwell() {
  hours = h1; minutes = m1; seconds = 0;
  buzzeron = 0;
  countdown_active = true;
  d = 1;
  count++;
  if (performEepromPut(EEPROM_ADDR_FRESVAA_COUNT, count)) EEPROM.commit();
}

void fluid(int fv) {
  buzzeron = 0;
  if (!fluid_running) return;

  queueNextionCommand("page10.f0.val=" + String(fv));
  vTaskDelay(pdMS_TO_TICKS(500));
  digitalWrite(FLUID_PIN, HIGH);

  for (uint32_t i = 1; i <= (uint32_t)fv; i++) {
    if (!fluid_running) break;
    queueNextionCommand("vis page10.n0,0");
    vTaskDelay(pdMS_TO_TICKS(30));
    queueNextionCommand("page10.n0.val=" + String(i));
    vTaskDelay(pdMS_TO_TICKS(30));
    queueNextionCommand("vis page10.n0,1");
    vTaskDelay(pdMS_TO_TICKS(480));
  }
  digitalWrite(FLUID_PIN, LOW);

  if (fluid_running) {
    vTaskDelay(pdMS_TO_TICKS(400));
    queueNextionCommand("page 11");
    dwell();
  }
}

void fresvaa_task() {
  startupTime = millis();
  p = constrain((int)presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  setTargetMmHg(p);

  queueNextionCommand("page10.f0.val=" + String(fv));
  queueNextionCommand("page page9");
  vTaskDelay(pdMS_TO_TICKS(150));
  queueNextionCommand("n18.val=" + String(p));
  queueNextionCommand("n0.val=" + String(count));

  seconds = 0;
  countdown_active = true;
  motorflag = 1;
  motorRunning = true;
  badSince = millis();
  buzzeron = 0;
  mutePressCount = 1;
  freshva_activate = 1;
}

void mainControlTask(void* pv) {
  uint32_t lastPid = millis();
  for (;;) {
    uint32_t now = millis();
    if (now - lastPid >= PID_DT_MS) {
      float dt = (now - lastPid) / 1000.0f;
      lastPid = now;
      controlStep(dt);
      updateStatusAndAlarm();
    }

    // ---- PRESVAAi state machine ----
    if (presvaaiCurrentState != IDLE) {
      if (!countdown_active && hours == 0 && minutes == 0 && seconds == 0) {
        if (presvaaiCurrentState == PRESVAAI_RUNNING) {
          Serial.println("[PRESVAAi] Run done -> REST");
          presvaaiCurrentState = PRESVAAI_RESTING;
          motorflag = 0;
          motorOff();
          hours = presvaai_rest_hours; minutes = presvaai_rest_minutes; seconds = 0;
          countdown_active = true;
          buzzeron = 0;
          queueNextionCommand("page 7");
          vTaskDelay(pdMS_TO_TICKS(50));
          queueNextionCommand("resth.val=" + String(hours));
          queueNextionCommand("restm.val=" + String(minutes));
        } else {
          Serial.println("[PRESVAAi] Rest done -> RUN");
          presvaaiCurrentState = PRESVAAI_RUNNING;
          setTargetMmHg(p);
          motorflag = 1;
          badSince = millis();
          hours = presvaai_run_hours; minutes = presvaai_run_minutes; seconds = 0;
          countdown_active = true;
          buzzeron = 0;
          queueNextionCommand("page 6");
          vTaskDelay(pdMS_TO_TICKS(50));
          queueNextionCommand("n16.val=" + String(p));
          queueNextionCommand("runh.val=" + String(hours));
          queueNextionCommand("runm.val=" + String(minutes));
        }
      }
    }

    // ---- FRESVAA: RUN -> FLUID ----
    if (freshva_activate == 1 && !countdown_active && hours == 0 && minutes == 0 && seconds == 0) {
      Serial.println("[FRESVAA] Run done -> Fluid");
      motorflag = 0;
      motorOff();
      queueNextionCommand("page 10");
      vTaskDelay(pdMS_TO_TICKS(20));
      queueNextionCommand("page10.f0.val=" + String(fv));
      fluid_running = true;
      freshva_activate = 0;
      fluid(fv);
    }

    // ---- FRESVAA: DWELL -> RUN ----
    if (!countdown_active && hours == 0 && minutes == 0 && seconds == 0 && d == 1) {
      Serial.println("[FRESVAA] Dwell done -> Run");
      hours = ho; minutes = mi;
      d = 0;
      fresvaa_task();
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void countdownTask(void* pv) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(1000);

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    if (!countdown_active) continue;

    if (hours == 0 && minutes == 0 && seconds == 0) {
      countdown_active = false;
    } else if (seconds == 0) {
      if (minutes == 0) { if (hours > 0) { hours--; minutes = 59; } }
      else minutes--;
      seconds = 59;
    } else {
      seconds--;
    }

    if (freshva_activate == 1) {
      queueNextionCommand("page9.fh.val=" + String(hours));
      queueNextionCommand("page9.fm.val=" + String(minutes));
    } else if (d == 1) {                                   // dwell page (anti-flicker)
      queueNextionCommand("vis page11.f0,0");
      vTaskDelay(pdMS_TO_TICKS(10));
      queueNextionCommand("page11.f0.val=" + String(hours));
      vTaskDelay(pdMS_TO_TICKS(10));
      queueNextionCommand("vis page11.f0,1");
      queueNextionCommand("vis page11.n0,0");
      vTaskDelay(pdMS_TO_TICKS(10));
      queueNextionCommand("page11.n0.val=" + String(minutes));
      vTaskDelay(pdMS_TO_TICKS(10));
      queueNextionCommand("vis page11.n0,1");
    } else if (presvaaiCurrentState == PRESVAAI_RUNNING) {
      queueNextionCommand("page6.runh.val=" + String(hours));
      queueNextionCommand("page6.runm.val=" + String(minutes));
    } else if (presvaaiCurrentState == PRESVAAI_RESTING) {
      buzzeron = 0;
      queueNextionCommand("page7.resth.val=" + String(hours));
      queueNextionCommand("page7.restm.val=" + String(minutes));
    }
  }
}

void batteryMonitorTask(void* pv) {
  for (;;) {
    int level = getBatteryLevel();
    if (level != -1) queueNextionCommand("j0.val=" + String(level));
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// Mute button + beeping buzzer (tone, BEEP_MS on / BEEP_MS off)
void buzzerAndMuteTask(void* pv) {
  int lastButtonState = HIGH;
  bool toneOn = false;

  for (;;) {
    int cur = digitalRead(MUTE_PIN);
    if (cur == HIGH && lastButtonState == LOW && buzzeron == 1 && !buzzerSilenced) {
      buzzerSilenced = true;
      Serial.println("[Buzzer] Muted.");
    }
    lastButtonState = cur;

    bool alarm = (buzzeron == 1 && !buzzerSilenced);
    if (alarm && !toneOn)       { tone(BUZZER_PIN, BUZZER_FREQ); toneOn = true; }
    else if (!alarm && toneOn)  { noTone(BUZZER_PIN);            toneOn = false; }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}
// =====================================================================
//  11. NEXTION CALLBACKS
// =====================================================================
void setBtnCallback(void* ptr) {
  vTaskDelay(pdMS_TO_TICKS(200));
  uint32_t tempVal = 0;
  while (!setval.getValue(&tempVal)) vTaskDelay(pdMS_TO_TICKS(150));

  p = constrain((int)tempVal, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  bool changed = false;
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAA_PRESSURE, p);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_PRESVAA);
  if (changed) EEPROM.commit();

  resumePresvaaState(p);
}

void endAllCallback(void* ptr) { stopAllModesAndSaveState(); }

void endfresvaamotorcallback(void* ptr) {
  digitalWrite(FLUID_PIN, LOW);
  queueNextionCommand("page 2");
}

void primecallback(void* ptr) {
  digitalWrite(FLUID_PIN, digitalRead(FLUID_PIN) == LOW ? HIGH : LOW);
}

void fresvaasetcallback(void* ptr) {
  vTaskDelay(pdMS_TO_TICKS(200));
  digitalWrite(FLUID_PIN, LOW);
  presvaa_val = ho = mi = h1 = m1 = fv = 0;
  count = 0;
  startupTime = millis();
  vTaskDelay(pdMS_TO_TICKS(300));
  sendNextionCommand("page 8");

  const TickType_t xRetry = pdMS_TO_TICKS(200);
  while (!fresvaa_pressure_1.getValue(&presvaa_val)) vTaskDelay(xRetry);
  while (!set_time_hour.getValue(&ho))               vTaskDelay(xRetry);
  while (!set_time_min.getValue(&mi))                vTaskDelay(xRetry);
  while (!dwell_time_hour.getValue(&h1))             vTaskDelay(xRetry);
  while (!dwell_time_min.getValue(&m1))              vTaskDelay(xRetry);
  while (!fluid_volume.getValue(&fv))                vTaskDelay(xRetry);

  bool changed = false;
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_PRESSURE, presvaa_val);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_RUN_H, ho);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_RUN_M, mi);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_DWELL_H, h1);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_DWELL_M, m1);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_FLUID_VOL, fv);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_COUNT, count);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_FRESVAA);
  if (changed) EEPROM.commit();

  hours = ho; minutes = mi;
  queueNextionCommand("page9.fh.val=" + String(ho));
  queueNextionCommand("page9.fm.val=" + String(mi));
  fresvaa_task();
}

void presvaai_setcallback(void* ptr) {
  vTaskDelay(pdMS_TO_TICKS(200));
  uint32_t p_val = 0, rh = 0, rm = 0, th = 0, tm = 0;
  const TickType_t xRetry = pdMS_TO_TICKS(100);

  while (!presvaa_i_pressure_set.getValue(&p_val)) vTaskDelay(xRetry);
  while (!runtime_hour.getValue(&rh))              vTaskDelay(xRetry);
  while (!runtime_min.getValue(&rm))               vTaskDelay(xRetry);
  while (!resttime_hour.getValue(&th))             vTaskDelay(xRetry);
  while (!resttime_min.getValue(&tm))              vTaskDelay(xRetry);

  bool changed = false;
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_PRESSURE, (uint8_t)p_val);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_RUN_H, (uint8_t)rh);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_RUN_M, (uint8_t)rm);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_REST_H, (uint8_t)th);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_REST_M, (uint8_t)tm);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_PRESVAAI);
  if (changed) EEPROM.commit();

  resumePresvaaiState();     // reads the saved values and starts the first RUN
}

// ---- Settings ----
void h0PopCallback(void* ptr) {
  uint32_t sliderValue = 0;
  h0.getValue(&sliderValue);
  int brightness = map(sliderValue, 0, 100, 20, 100);
  char command[15];
  sprintf(command, "dims=%d", brightness);
  EEPROM.write(EEPROM_ADDR_BRIGHTNESS, brightness);
  sendNextionCommand(command);
  EEPROM.commit();
}

void b0PopCallback(void* ptr) { sendNextionCommand("page 1"); }

// =====================================================================
//  12. NEXTION SEND HELPERS
// =====================================================================
// Queue holds fixed char buffers (copying String objects through a queue is unsafe).
void queueNextionCommand(const String& cmd) {
  NexCmd c;
  strlcpy(c.s, cmd.c_str(), sizeof(c.s));
  xQueueSend(nextionCommandQueue, &c, 0);
}

void sendNextionCommand(const char* cmd) {
  if (xSemaphoreTake(nextionMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    nexSerial.print(cmd);
    nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
    xSemaphoreGive(nextionMutex);
  }
}

// =====================================================================
//  13. BATTERY (R1 = 30k, R2 = 10k -> divider ratio 4.0)
//      0-100 % in 1 % steps: trimmed-mean ADC -> EMA filter -> % -> hysteresis/slew
// =====================================================================
const float BATT_EMPTY_V   = 9.5f;     // voltage shown as 0 %
const float BATT_FULL_V    = 11.9f;    // voltage shown as 100 %
const float BATT_EMA_ALPHA = 0.15f;    // 0.05 = very smooth/slow ... 0.5 = fast/jittery
const float BATT_HYST_PCT  = 1.5f;     // shown % only changes once the real % is this far away
#define BATT_SAMPLES       32          // ADC samples per reading
#define BATT_TRIM          4           // lowest/highest samples thrown away
#define BATT_UPDATE_MS     200         // reading interval
#define BATT_SETTLE_MS     500         // wait after a pump stops (battery voltage recovers)

int getBatteryLevel() {
  static int cachedLevel = -1;
  static unsigned long lastSampleTime = 0, lastLoadTime = 0;

  // Pumps load the battery and sag its voltage: hold the last value while they run
  if (effort > 0 || digitalRead(FLUID_PIN) == HIGH) lastLoadTime = millis();
  if (cachedLevel != -1 && millis() - lastLoadTime < BATT_SETTLE_MS) return cachedLevel;

  if (cachedLevel == -1 || millis() - lastSampleTime >= BATT_UPDATE_MS) {
    lastSampleTime = millis();
    cachedLevel = computeBatteryLevel();
  }
  return cachedLevel;
}

int computeBatteryLevel() {
  // --- 1. Sample the ADC, sort, drop the extremes, average the middle ---
  uint16_t s[BATT_SAMPLES];
  for (int i = 0; i < BATT_SAMPLES; i++) { s[i] = analogRead(BATT_ADC_PIN); delayMicroseconds(100); }
  for (int i = 1; i < BATT_SAMPLES; i++) {                      // insertion sort
    uint16_t k = s[i]; int j = i - 1;
    while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
    s[j + 1] = k;
  }
  uint32_t sum = 0;
  for (int i = BATT_TRIM; i < BATT_SAMPLES - BATT_TRIM; i++) sum += s[i];
  float avgADC = sum / (float)(BATT_SAMPLES - 2 * BATT_TRIM);

  // --- 2. ADC -> battery voltage ---
  float pinVoltage = (avgADC / ADC_RESOLUTION) * ADC_REF_VOLTAGE;
  float batteryVoltage = pinVoltage * ((R1 + R2) / R2) - BATT_CAL_OFFSET;
  batteryVoltage = constrain(batteryVoltage, 0.0f, 12.6f);

  // --- 3. Exponential moving average ---
  static bool firstRun = true;
  static float filtered = 0;
  if (firstRun) { filtered = batteryVoltage; firstRun = false; }
  else filtered += BATT_EMA_ALPHA * (batteryVoltage - filtered);

  // --- 4. Voltage -> percent (linear between empty and full) ---
  float pct = (filtered - BATT_EMPTY_V) * 100.0f / (BATT_FULL_V - BATT_EMPTY_V);
  pct = constrain(pct, 0.0f, 100.0f);

  // --- 5. Hysteresis + slew: shown value only moves when the real value has really moved ---
  static int shown = -1;
  if (shown == -1) {
    shown = (int)(pct + 0.5f);
  } else {
    float diff = pct - shown;
    if (fabsf(diff) >= BATT_HYST_PCT) {
      int step = max(1, (int)(fabsf(diff) / 5.0f));             // bigger gap -> faster catch-up
      shown += (diff > 0) ? step : -step;
    }
  }
  shown = constrain(shown, 0, 100);
  return shown;
}