// ESP32-S3-WROOM-1U-N16R8 Arduino bench migration. Not validated for clinical use.
#include <Arduino.h>
#include <Nextion.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <cstring>
#include "freertos/queue.h"
#include <EEPROM.h>

// =======================================================================================
//                                 1. HARDWARE DEFINITIONS
// =======================================================================================

unsigned long startupTime = 0;  
unsigned long operationStartTime = 0;
unsigned long previousMilliscase = 0;

// --- Pinout Definitions ---
#define BATT_ADC_PIN  9
#define ADC_REF_VOLTAGE 3.3
#define ADC_RESOLUTION 4095.0 // For ESP32's 12-bit ADC
#define BATTERY_MIN_VOLTAGE 9.5 // Minimum battery voltage (e.g., 3.0V)
#define BATTERY_MAX_VOLTAGE 11.9 // Maximum battery voltage (e.g., 4.2V)
float smoothedBatteryVoltage = -1.0;

#define PRESSURE_SETPOINT_MIN   5    // Minimum settable pressure in mmHg
#define PRESSURE_SETPOINT_MAX   250  // NEW: Maximum settable pressure in mmHg

const float R1 = 27000.0;
const float R2 = 10000.0;

//unsigned long startupTime = 0;         // When system started or GOOD came back
bool alarmActive = false;              // Global flag to indicate TEST state


#define EEPROM_SIZE 64 // We only need a few bytes, so 64 is plenty.

// --- CORRECTED EEPROM ADDRESS MAP ---
// The previous map had overlapping addresses, causing data corruption.
// This new layout ensures each value has its own dedicated space.

// --- Master Control Addresses ---
#define EEPROM_ADDR_MASTER_MODE         0 // (1 byte) Stores the currently active mode.
#define EEPROM_ADDR_BRIGHTNESS          1 // (1 byte) Brightness setting.

// --- Block for PRESVAA settings (starts at 10) ---
#define EEPROM_ADDR_PRESVAA_PRESSURE    10 // (1 byte)

// --- Block for FRESVAA settings (starts at 20) ---
// Note: FRESVAA uses EEPROM.put/get for 4-byte uint32_t values.
#define EEPROM_ADDR_FRESVAA_PRESSURE    20 // (4 bytes) uses 20-23
#define EEPROM_ADDR_FRESVAA_RUN_H       24 // (4 bytes) uses 24-27
#define EEPROM_ADDR_FRESVAA_RUN_M       28 // (4 bytes) uses 28-31
#define EEPROM_ADDR_FRESVAA_DWELL_H     32 // (4 bytes) uses 32-35
#define EEPROM_ADDR_FRESVAA_DWELL_M     36 // (4 bytes) uses 36-39
#define EEPROM_ADDR_FRESVAA_FLUID_VOL   40 // (4 bytes) uses 40-43
#define EEPROM_ADDR_FRESVAA_COUNT       44 // (4 bytes) uses 44-47

// --- Block for PRESVAAi settings (starts at 50) ---
// Note: PRESVAAi stores single-byte values (0-255)
#define EEPROM_ADDR_PRESVAAI_PRESSURE   50 // (1 byte)
#define EEPROM_ADDR_PRESVAAI_RUN_H      51 // (1 byte)
#define EEPROM_ADDR_PRESVAAI_RUN_M      52 // (1 byte)
#define EEPROM_ADDR_PRESVAAI_REST_H     53 // (1 byte)
#define EEPROM_ADDR_PRESVAAI_REST_M     54 // (1 byte)


// --- NEW: Define our modes for clarity ---
enum OperatingMode {
  MODE_STOPPED = 0,
  MODE_PRESVAA = 1,
  MODE_FRESVAA = 2,
  MODE_PRESVAAI = 3
};

#define NEXTION_RX           44   // ESP32 pin receiving data from Nextion's TX
#define NEXTION_TX           43   // ESP32 pin sending data to Nextion's RX
#define PRESSURE_ADC_PIN     4
// Nominal supply; measure and update for bench calibration.
constexpr float PRESSURE_SENSOR_VS = 3.0f;
#define BUZZER               8    // Pin connected to the alarm buzzer
#define PUSH_BUTTON          7    // Pin connected to the physical mute/stop button
#define MOTOR_PIN_1          1    // PWM pin for the pressure/vacuum motor
#define MOTOR_PIN_2          2    // Digital pin for the fluid pump/valve (ON/OFF)

// --- Serial Port & Communication ---
// ITEAD Nextion library defaults to Serial2 (UART2).
// Explicit GPIO assignment below; do not redefine nexSerial locally.
struct NextionMessage { char text[128]; };
#ifndef BENCH_ENABLE_ACTUATORS
#define BENCH_ENABLE_ACTUATORS 0
#endif

// --- RTOS Handles ---
QueueHandle_t     nextionCommandQueue; // Queue to buffer commands for the Nextion display
SemaphoreHandle_t nextionMutex;        // Mutex to protect the Nextion serial port from concurrent access

// =======================================================================================
//                                 2. CONTROL SYSTEM PARAMETERS
// =======================================================================================

// --- PI Controller Tuning Constants ---

float Kp = 0.5;                  // Proportional gain: How strongly the controller reacts to current error.
float Ki = 0.1;                  // Integral gain: How strongly it reacts to past, accumulated error.
float kd = 0.0;

// --- Motor & Pressure System Constants ---
#define MOTOR_PWM_OFF  255  // The PWM value that corresponds to the motor being fully OFF.
const float deadband = 100;        // Acceptable error range around the target pressure where the motor can be off.
const unsigned long interval = 400; // The interval in milliseconds at which the motor control loop runs.
const unsigned long statusMaxThresholdTime = 60000; // 60 seconds. If pressure error persists this long, trigger leak alarm.

// =======================================================================================
//                                 3. GLOBAL STATE VARIABLES
// =======================================================================================

// --- Master Control Flags (Volatile: accessed by multiple tasks) ---
volatile int motorflag = 0;             // Master switch for the motor control system (0=OFF, 1=ON).
volatile bool motorRunning = false;     // True if the PI controller is actively managing the motor.
volatile int buzzeron = 0;              // Master switch for the buzzer (0=OFF, 1=ON).
volatile bool countdown_active = false; // Master switch for the global countdown timer.

float currentPressure = 0;
// EEPROM addresses for storing motor speed and running flag
const int speedAddress = 0;
const int flagAddress = 1;
const int numReadings = 10;
float readings[numReadings];
int readIndex = 0;
bool fullspeed = false;
// --- PI Controller State Variables ---
float desiredPressure = 0;              // The target raw pressure value for the PI controller.
float integral = 0;                     // The current accumulated error for the Integral term.
float previousError = 0;                // The error value from the previous control loop cycle.

// --- General System State & Timers ---
unsigned long statusPreviousMillis = 0; // Timer variable for the leak detection logic.
unsigned long previousMillis = 0;       // Timer variable for the main motor control loop.
int actualPressure;                     // Stores the latest raw reading from the pressure sensor.
unsigned long int valueToSend;          // The target pressure value, mapped from user input to the sensor's raw scale.
int p = 0;                              // Stores the user-friendly pressure setpoint (e.g., 120 mmHg).
int mutePressCount = 0;                 // Counter for the physical mute button presses.
int lastMuteButtonState = HIGH;         // Stores the previous state of the mute button to detect a press.

// =======================================================================================
//                           4. MODE-SPECIFIC STATE & SETTINGS
// =======================================================================================

// --- PRESVAAi (Intermittent Pressure) Mode ---
enum PresvaaiState {
    IDLE,
    PRESVAAI_RUNNING,
    PRESVAAI_RESTING
};

volatile PresvaaiState presvaaiCurrentState = IDLE; // Holds the current state of the PRESVAAi state machine.

// Settings storage for the PRESVAAi cycle
uint32_t presvaai_set_pressure = 0;
uint32_t presvaai_run_hours = 0, presvaai_run_minutes = 0;
uint32_t presvaai_rest_hours = 0, presvaai_rest_minutes = 0;

volatile bool buzzerSilenced = false; 
bool displaysend = false;
// --- FRESVAA (Fluid/Dwell) Mode ---
int freshva_activate = 0; // Flag to indicate the FRESVAA cycle is running.
int count = 0;            // Cycle counter for FRESVAA mode.
int d = 0;                // Flag used in the FRESVAA cycle to signal dwell phase completion.
bool fluid_running = false; // True when the fluid pump is supposed to be active.

// Temporary storage for FRESVAA settings read from the Nextion
uint32_t presvaa_val = 0; // Pressure setpoint
uint32_t ho = 0, mi = 0;  // Run time (hours, minutes)
uint32_t h1 = 0, m1 = 0;  // Dwell time (hours, minutes)
uint32_t fv;              // Fluid volume

// --- Global Countdown Timer Variables ---
// These are loaded by the active mode (PRESVAAi or FRESVAA) and used by countdownTask.
uint32_t hours = 0, minutes = 0, seconds = 0;

// --- Legacy/Unused Variables ---
// Kept for reference but may not be in active use.
int ft = 0;
int h=0;
int m=0;
int f=1;
unsigned long startTime2 = 0;
unsigned long runTime2 = 0;
bool motorRunning2 = false;
int inputTime2 = 0;
volatile bool startPressureReading = false;
int presvaaiyes = 0;
uint32_t se = 0; // seconds are already defined above.
int eeprom_fresvaa = 0;
// =============================================================================================
//                                 NEXTION OBJECTS (from your old code)
// =============================================================================================

//page 3
NexButton setBtn = NexButton(3, 2, "set");
NexNumber setval = NexNumber(3, 6, "sval");

//page 4
NexNumber ppres = NexNumber(4, 3, "ppres");
NexNumber ap = NexNumber(4, 4, "ap");
NexText s1 = NexText(4, 5, "s1");
NexButton end = NexButton(4, 5, "end");

//page 5
NexNumber presvaa_i_pressure_set = NexNumber(5, 3, "n16");
NexNumber runtime_hour = NexNumber(5, 5, "h1");
NexNumber runtime_min = NexNumber(5, 6, "m1");
NexNumber resttime_hour = NexNumber(5, 8, "h2");
NexNumber resttime_min = NexNumber(5, 7, "m2");
NexButton presvaai_set = NexButton(5, 11, "b0");

// === MODIFIED: Page 6 (PRESVAAi Run) based on your new definitions ===
NexNumber presvaa_i_pressure_1 = NexNumber(6, 3, "n16");
NexNumber actual_pressure_2_1 = NexNumber(6, 4, "ap2");
NexNumber presvaa_i_runtime_h = NexNumber(6, 5, "runh");
NexNumber presvaa_i_runtime_m = NexNumber(6, 8, "runm");
NexText presvaa_i_status_1 = NexText(6, 6, "t0");
NexButton endPresvaaiRun = NexButton(6, 2, "b2");

// === MODIFIED: Page 7 (PRESVAAi Rest) based on your new definitions ===
NexNumber presvaa_i_rest_h = NexNumber(7, 3, "resth");
NexNumber presvaa_i_rest_m = NexNumber(7, 4, "restm");
NexButton endPresvaaiRest = NexButton(7, 2, "b2");

//page 8
NexNumber fresvaa_pressure_1 = NexNumber(8, 4, "n17");
NexNumber set_time_hour = NexNumber(8, 6, "h1");
NexNumber set_time_min = NexNumber(8, 7, "m1");
NexNumber dwell_time_hour = NexNumber(8, 8, "h2");
NexNumber dwell_time_min = NexNumber(8, 9, "m2");
NexNumber fluid_volume = NexNumber(8, 10, "f0");
NexButton fresvaaset = NexButton(8, 5, "fresvaaset");
NexButton prime = NexButton(8, 12, "prime");
NexButton endfresvaamotor = NexButton(8,11,"b1");



//page 9
NexNumber fresvaa_pressure_2 = NexNumber(9, 2, "n18");
NexNumber fresvaa_actual_pressure = NexNumber(9, 3, "ap");
NexNumber run_time_left_hour = NexNumber(9, 7, "fh");
NexNumber run_time_left_min = NexNumber(9, 8, "fm");
NexNumber cycle_count = NexNumber(9, 5, "n0");
NexText fresvaa_status = NexText(9, 4, "s1");
NexButton endfresvaa = NexButton(9,6,"b1");


//page 10
NexNumber flow_volume = NexNumber(10, 2, "f0");
NexNumber flow_time = NexNumber(10, 3, "n0");
NexButton end_flow = NexButton(10,4,"b1");


//page 11
NexNumber dwell_time_left_hour = NexNumber(11, 3, "f0");
NexNumber dwell_time_left_min = NexNumber(11, 4, "n0");
NexButton end_dwell = NexButton(11,3,"b1");

//page 13
NexSlider h0 = NexSlider(13, 2, "h0");
NexButton mainMenuButton = NexButton(13, 3, "b0");


NexTouch* nex_listen_list[] = {
    // --- Simple Pressure Mode (PRESVAA) ---
    &setBtn,             // The "SET" button on the simple pressure setup screen (Page 3).
    &end,                // The "END" button on the simple pressure run screen (Page 4).

    // --- Fluid/Dwell Mode (FRESVAA) ---
    &fresvaaset,         // The "SET" button on the FRESVAA setup screen (Page 8).
    &prime,              // The "PRIME" button on the FRESVAA setup screen (Page 8).
    &endfresvaa,         // The "END" button on the FRESVAA pressure phase screen (Page 9).
    &end_flow,           // The "END" button on the FRESVAA fluid delivery screen (Page 10).
    &end_dwell,          // The "END" button on the FRESVAA dwell screen (Page 11).
    
    // --- Intermittent Pressure Mode (PRESVAAi) ---
    &presvaai_set,       // The "SET" button on the PRESVAAi setup screen (Page 5).
    &endPresvaaiRun,     // The "END" button on the PRESVAAi RUN screen (Page 6).
    &endPresvaaiRest,    // The "END" button on the PRESVAAi REST screen (Page 7).
    &h0,
    &mainMenuButton,

    &endfresvaamotor,

    // --- List Terminator ---
    NULL                 // This MUST be the last element in the array.
};

/**
 * =============================================================================================
 *                                 FUNCTION PROTOTYPES
 * ============================================================================================= 
 */

// Bench-only output interlock; the original polarity is retained (verify driver hardware).
static void writePressureMotor(int duty) {
  (void)duty;
  analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);
}
static void writeFluidMotor(uint8_t level) {
  (void)level;
  digitalWrite(MOTOR_PIN_2, LOW);
}

// --- Core Device Logic ---
void MotorStart();                     // Timer-based trigger for the motor control loop.
void controlMotor(float currentPressure); // PI controller that calculates motor speed from pressure error.
void checkMillis();                    // Air leak detection timer.
void checkMute();                      // Manages the mute button and status text updates.
void printActualPressure();            // Updates the global variable with the current pressure reading.
float readPressure();                  // Low-level function to get a reading from the pressure sensor.

// --- Nextion Button Callbacks ---
void setBtnCallback(void* ptr);          // Callback for "SET" in simple pressure mode.
void endcallback(void* ptr);             // Callback for "END" in simple pressure mode.
void fresvaasetcallback(void* ptr);      // Callback for "SET" in FRESVAA mode.
void primecallback(void* ptr);           // Callback for the "PRIME" fluid pump button.
void endfresvaacallback(void* ptr);      // Callback for "END" during FRESVAA pressure phase.
void end_flowcallback(void* ptr);        // Callback for "END" during FRESVAA fluid phase.
void end_dwellcallback(void* ptr);       // Callback for "END" during FRESVAA dwell phase.
void presvaai_setcallback(void* ptr);    // Callback for "SET" in PRESVAAi mode.
void endPresvaaiRunCallback(void* ptr);  // Callback for "END" during PRESVAAi RUN phase.
void endPresvaaiRestCallback(void* ptr); // Callback for "END" during PRESVAAi REST phase.
void h0PopCallback(void *ptr);
void b0PopCallback(void *ptr);
void endfresvaamotorcallback(void *ptr);
int computeBatteryLevel();
// --- Mode Helpers ---
void stopPresvaaiCycle();                // Safely stops the PRESVAAi run/rest cycle.
void fresvaa_task();
void resumeFresvaaState();
// --- Nextion Communication ---
void sendNextionCommand(const String& cmd); // Sends a command string to the Nextion (uses a mutex).
void queueNextionCommand(const String& cmd); // Adds a command to a queue for safe, non-blocking UI updates.

// --- FreeRTOS Tasks ---
void nextionListenerTask(void* pvParameters); // Task: Listens for touch events from the Nextion.
void nextionSenderTask(void* pvParameters);   // Task: Sends queued commands to the Nextion.
void mainControlTask(void* pvParameters);     // Task: Main application logic and state machines.
void countdownTask(void *parameter);          // Task: A general-purpose 1-second time
void batteryMonitorTask(void* pvParameters); 
void buzzerAndMuteTask(void* pvParameters);  


void initializeEEPROM() {
  EEPROM.write(speedAddress, 0); // Default speed is 0
  EEPROM.write(flagAddress, 1);   // Default flag is 1 (motor stopped)
  EEPROM.commit(); // Save the default values
}

// Efficiently writes a single byte to EEPROM, only if it has changed.
bool performEepromUpdate(int address, uint8_t value) {
  if (EEPROM.read(address) != value) {
    EEPROM.write(address, value);
    return true;
  }
  return false;
}

// NEW: Efficiently writes any data type to EEPROM using .put(), only if it has changed.
// This is crucial for saving multi-byte values like the FRESVAA settings correctly.
template <typename T>
bool performEepromPut(int address, const T& newValue) {
    T oldValue;
    EEPROM.get(address, oldValue);
    // Use memcmp for a robust, byte-by-byte comparison.
    if (memcmp(&oldValue, &newValue, sizeof(T)) != 0) {
        EEPROM.put(address, newValue);
        return true;
    }
    return false;
}


// --- NEW: A centralized function to stop all modes and save state ---
void stopAllModesAndSaveState() {
  // Stop all physical outputs
  motorflag = 0;
  motorRunning = false;
  fluid_running = false;
  countdown_active = false;
  writePressureMotor(MOTOR_PWM_OFF);
  writeFluidMotor(LOW);

  // Reset all state machine variables
  freshva_activate = 0;
  presvaaiCurrentState = IDLE;
  count = 0;
  d = 0;
  // Reset timers and warnings
  buzzeron = 0;
  mutePressCount = 1;
  statusPreviousMillis = 0;

  // Save the "STOPPED" state to EEPROM
  if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) {
    EEPROM.commit();
  }
  Serial.println("[SYSTEM] All modes stopped. State saved.");

  // Go back to a main menu
  queueNextionCommand("page 2");
}


// --- MODIFIED: Resume function for Presvaa ---
void resumePresvaaState(int speed) {
  Serial.println("Resuming Presvaa state...");
  p = speed;
  presvaa_val = speed;
  valueToSend = map(speed, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);
  motorflag = 1;
  motorRunning = true;
  statusPreviousMillis = millis();
  startupTime = millis();
  integral = 0;
  previousError = 0;
  queueNextionCommand("page 4");
  vTaskDelay(pdMS_TO_TICKS(100));
  queueNextionCommand("ppres.val=" + String(p));
}

// --- FRESVAA Resume function ---
// This function was already correct in its use of EEPROM.get().
// It will now work because the data being written is no longer corrupt.
void resumeFresvaaState() {
    Serial.println("Resuming FRESVAA mode, always starting from the RUN phase.");

    // Read all the saved settings needed for the entire cycle
    EEPROM.get(EEPROM_ADDR_FRESVAA_PRESSURE, presvaa_val);
    EEPROM.get(EEPROM_ADDR_FRESVAA_RUN_H, ho);
    EEPROM.get(EEPROM_ADDR_FRESVAA_RUN_M, mi);
    EEPROM.get(EEPROM_ADDR_FRESVAA_DWELL_H, h1);
    EEPROM.get(EEPROM_ADDR_FRESVAA_DWELL_M, m1);
    EEPROM.get(EEPROM_ADDR_FRESVAA_FLUID_VOL, fv);
    EEPROM.get(EEPROM_ADDR_FRESVAA_COUNT, count);
    // queueNextionCommand("n0.val=" + String(count));
    startupTime = millis();
    p = presvaa_val;
    valueToSend = map(presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);
    queueNextionCommand("page 9");
    queueNextionCommand("n0.val=" + String(count));
    Serial.println("Count : " +  String(count));

    // Set the timer for the RUN phase
    hours = ho;
    minutes = mi;
    seconds = 0;
    //count = 0; // Always reset cycle count on resume
    Serial.println("Fresvaa resume");

    // Unconditionally activate the pressure run task
    fresvaa_task();
}


// --- NEW: Resume function for Presvaai ---
void resumePresvaaiState() {
    Serial.println("Resuming PRESVAAi mode...");
    // Read all saved values from their new, non-conflicting addresses
    presvaai_set_pressure = EEPROM.read(EEPROM_ADDR_PRESVAAI_PRESSURE);
    presvaai_run_hours = EEPROM.read(EEPROM_ADDR_PRESVAAI_RUN_H);
    presvaai_run_minutes = EEPROM.read(EEPROM_ADDR_PRESVAAI_RUN_M);
    presvaai_rest_hours = EEPROM.read(EEPROM_ADDR_PRESVAAI_REST_H);
    presvaai_rest_minutes = EEPROM.read(EEPROM_ADDR_PRESVAAI_REST_M);
    startupTime = millis();
    // Re-use the set callback logic to start the cycle
    // We need to manually set the global state before calling it
    p = presvaai_set_pressure;
    valueToSend = map(p, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);
    motorflag = 1;
    integral = 0;
    previousError = 0;
    hours = presvaai_run_hours;
    minutes = presvaai_run_minutes;
    seconds = 0;
    buzzeron = 0;

    queueNextionCommand("page 6");
    vTaskDelay(pdMS_TO_TICKS(50));
    queueNextionCommand("n16.val=" + String(p));
    queueNextionCommand("runh.val=" + String(hours));
    queueNextionCommand("runm.val=" + String(minutes));

    presvaaiCurrentState = PRESVAAI_RUNNING;
    countdown_active = true;
}


// =======================================================================================
//                                 SETUP
// =======================================================================================

void setup() {
  startupTime = millis();
  // Configure the direction for each GPIO pin.
  pinMode(PRESSURE_ADC_PIN, INPUT);
  pinMode(PUSH_BUTTON, INPUT_PULLUP); // Use internal pull-up resistor for the button.
  pinMode(BUZZER, OUTPUT);
  digitalWrite(MOTOR_PIN_1, HIGH);
  pinMode(MOTOR_PIN_1, OUTPUT);
  pinMode(MOTOR_PIN_2, OUTPUT);

  // Set the initial state of output pins to ensure everything is off at startup.
  digitalWrite(BUZZER, LOW);      // Buzzer off.
  writeFluidMotor(LOW); // Fluid pump off.
  writePressureMotor(MOTOR_PWM_OFF); // Pressure motor off.


  // Initialize the serial monitor for debugging output at 9600 baud.
  Serial.begin(115200);

  // --- Initialize FreeRTOS Objects ---
  // Create a queue that can hold up to 30 Nextion command strings.
  nextionCommandQueue = xQueueCreate(30, sizeof(NextionMessage));
  // Create a mutex to prevent conflicts when writing to the Nextion serial port.
  nextionMutex = xSemaphoreCreateRecursiveMutex();
  if (!EEPROM.begin(EEPROM_SIZE)) {
    Serial.println("EEPROM initialization failed; halted.");
    while (true) delay(1000);
  }
  // Halt the program if RTOS objects could not be created (critical memory issue).
  if (nextionCommandQueue == NULL || nextionMutex == NULL) {
    Serial.println("FATAL ERROR: Could not create RTOS objects!");
    while(true) delay(1000);
  }
  analogReadResolution(12);
  analogSetPinAttenuation(PRESSURE_ADC_PIN, ADC_11db);
  analogSetPinAttenuation(BATT_ADC_PIN, ADC_11db);

  // --- Initialize Hardware and Libraries ---
  // Start the serial communication with the Nextion display.
  Serial2.begin(9600, SERIAL_8N1, NEXTION_RX, NEXTION_TX);
  // Initialize the Nextion library itself.
  nexInit();
  Serial.begin(115200);

  // --- Attach Callbacks to Nextion Buttons ---
  // Link each Nextion button object to its corresponding C++ function.
  setBtn.attachPush(setBtnCallback);
  end.attachPush(endcallback);
  fresvaaset.attachPush(fresvaasetcallback);
  prime.attachPush(primecallback);
  endfresvaa.attachPush(endfresvaacallback);
  end_flow.attachPush(end_flowcallback);
  end_dwell.attachPush(end_dwellcallback);
  presvaai_set.attachPush(presvaai_setcallback);
  endPresvaaiRun.attachPush(endPresvaaiRunCallback);
  endPresvaaiRest.attachPush(endPresvaaiRestCallback);
  h0.attachPop(h0PopCallback);
  endfresvaamotor.attachPush(endfresvaamotorcallback);
  

  mainMenuButton.attachPush(b0PopCallback);
  String cmd = "j0.val=" + String(20);

    // Use your existing queue function to send the command safely.
  queueNextionCommand(cmd);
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
  
  delay(1500); // Give display and system time to settle
  
  // --- NEW UNIFIED RESUME LOGIC ---
  int savedMode = EEPROM.read(EEPROM_ADDR_MASTER_MODE);
  Serial.print("Found saved mode on startup: ");
  Serial.println(savedMode);

  // Bench migration: never automatically restart a saved treatment after reset.
  if (savedMode != MODE_STOPPED) {
    Serial.println("Saved operation not resumed; manual start required.");
    performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED);
    EEPROM.commit();
  }
  queueNextionCommand("page 2");

  // --- Create FreeRTOS Tasks ---
  // Launch each function as an independent, concurrent task.
  // xTaskCreatePinnedToCore(function, "name", stack_size, parameters, priority, handle, core_id)
  xTaskCreatePinnedToCore(nextionListenerTask, "NexListener", 2048, NULL, 6, NULL, 0); // Core 0: For UI tasks.
  xTaskCreatePinnedToCore(nextionSenderTask,   "NexSender",   2048, NULL, 4, NULL, 0);   // Core 0: For UI tasks.
  xTaskCreatePinnedToCore(mainControlTask,     "MainControl", 4096, NULL, 2, NULL, 1);   // Core 1: For main device logic.
  xTaskCreatePinnedToCore(countdownTask,       "CountdownTask", 2048, NULL, 4, NULL, 1); // Core 1: For timing.
  xTaskCreatePinnedToCore(batteryMonitorTask,  "BatteryMon",  2048, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(buzzerAndMuteTask,   "BuzzerMute",    2048, NULL, 1, NULL, 1);   // Core 1: For real-time I/O.
}

// =======================================================================================
//                                 MAIN LOOP (DELETED)
// =======================================================================================

void loop() {
  vTaskDelete(NULL);
}

// =======================================================================================
//                                 RTOS TASKS
// =======================================================================================

void nextionListenerTask(void* pvParameters) {
  for (;;) {
    if (xSemaphoreTakeRecursive(nextionMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      nexLoop(nex_listen_list);
      xSemaphoreGiveRecursive(nextionMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void nextionSenderTask(void* pvParameters) {
  NextionMessage cmdToSend{};
  for (;;) {
    if (xQueueReceive(nextionCommandQueue,  &cmdToSend, portMAX_DELAY) == pdPASS) {
      sendNextionCommand(String(cmdToSend.text));
    }
  }
}

void MotorStart() {
  // Legacy PI uses incompatible raw units: do not execute it with this sensor.
  writePressureMotor(MOTOR_PWM_OFF);
  if (millis() - previousMillis >= interval) {
    previousMillis = millis();
    currentPressure = readPressure();
    // Serial diagnostic is the authoritative bench reading, not therapy UI.
  }
}

// --- ADD THIS NEW LINE ---
volatile int pressureDisplayIsGood = 0; // Flag: 1 when 'ap' is set to 'p', 0 otherwise.
  
void controlMotor(float currentPressure) {

  Serial.println("Desired Pressure : " + String(desiredPressure));
  Serial.println("Current Pressure : " + String(currentPressure));
  float error = desiredPressure - currentPressure;
  Serial.println("Error : " + String(error));
  
  if (currentPressure >= desiredPressure) {

    if (abs(error) > deadband) {
      integral += error * 400.0 / 1000.0; // 400ms is the interval
      float derivative = (error - previousError) / (interval / 1000.0);
      float controlSignal = Kp * error + Ki * integral;

      int motorSpeed;
      
      if ((abs(error) <= 100)) {
        motorSpeed = constrain(map(abs(controlSignal), 10, 0, 100, 0), 100, 0); // Limit speed to half
        Serial.println("half speed");
        fullspeed = false;
      } else {
        motorSpeed = constrain(map(abs(controlSignal), 10, 0, 255, 0), 255, 0); // Full speed otherwise
        Serial.println("full speed");
        fullspeed = true;
      }

      // Update display values by QUEUEING commands, not sending them directly
      if ((abs(error) <= 150) || (int)currentPressure == 0 || fullspeed == false) {
        Serial.println("Motor running slow: Close to desired pressure");
        Serial.println("P : "+ String(p));
        queueNextionCommand("ap.val=" + String(p));
        queueNextionCommand("ap.val=" + String(p));
        queueNextionCommand("ap2.val=" + String(p));
        pressureDisplayIsGood = 1;

        // You can add the pi values here if needed
        // queueNextionCommand("ap2.val=" + String(pi));
      }
      else if(abs(error)>500){
        queueNextionCommand("ap.val=0");
        queueNextionCommand("ap.val=0");
        queueNextionCommand("ap2.val=0");
        pressureDisplayIsGood = 0;
      }
      
      else {
        int act = map(actualPressure, 760, 0, 0, 150);
        queueNextionCommand("ap.val=0");
        queueNextionCommand("ap.val=0");
        queueNextionCommand("ap2.val=0");
        pressureDisplayIsGood = 0;
      }

      writePressureMotor(motorSpeed);
      Serial.print("Motor running at speed: ");
      Serial.println(motorSpeed);
      
    }
    else {
      writePressureMotor(255);
      Serial.println("Motor stopped: Pressure within deadband");
      fullspeed = false;
      // integral = 0;
    }
  } 
  else {
    writePressureMotor(255);
    Serial.println("Motor stopped: Current pressure is below desired pressure");
    queueNextionCommand("ap.val=" + String(p));
    queueNextionCommand("ap2.val=" + String(p));
    pressureDisplayIsGood = 1; 
    fullspeed = false;
  }

  previousError = error;
}

// In Core Device Logic section
/*
void checkMillis() {
  float currentPressure = readPressure();
  unsigned long statusCurrentMillis = millis();
 
  if (motorRunning && pressureDisplayIsGood == 0) {
    if (statusCurrentMillis - statusPreviousMillis >= statusMaxThresholdTime) {
      // If the alarm was previously off, this is a NEW alarm event.
      if (buzzeron == 0 && (int)currentPressure > 0) {
        Serial.println("[checkMillis] Air leak detected!");
        buzzeron = 1;
        buzzerSilenced = false;
      }
    }
  } else {
        statusPreviousMillis = statusCurrentMillis;
        buzzeron = 0;
        buzzerSilenced = false; 
    
  }
}*/

void checkMillis() {
  float currentPressure = readPressure();
  unsigned long statusCurrentMillis = millis();

  if (motorRunning && alarmActive) {
    if (statusCurrentMillis - statusPreviousMillis >= statusMaxThresholdTime) {
      if (buzzeron == 0 && (int)currentPressure > 0) {
        Serial.println("[checkMillis] Air leak detected!");
        buzzeron = 1;
        buzzerSilenced = false;
      
      }
    }
  } else {
    statusPreviousMillis = statusCurrentMillis;
    buzzeron = 0;
    buzzerSilenced = false;
  }
}


//unsigned long startupTime = millis();  // Call this once at startup, outside of any function
/*
void checkMute() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < 500) {
    return; // Run this UI update only every 500ms
  }
  lastCheck = millis();

  float currentPressure = readPressure(); // Ensure this returns accurate value
  float error = desiredPressure - currentPressure;

  // Always show "GOOD" in green for the first 1 minute
  if (millis() - startupTime < 60000) {
    queueNextionCommand("s1.txt=\"GOOD\"");
    queueNextionCommand("s1.pco=2016"); // Green
    queueNextionCommand("t0.txt=\"GOOD\"");
    queueNextionCommand("t0.pco=2016");
    queueNextionCommand("page9.s1.txt=\"GOOD\"");
    queueNextionCommand("page9.s1.pco=2016");
    return;
  }

  // After 1 minute, show based on actual pressure state
  if (pressureDisplayIsGood == 0) {
    // ALARM STATE: The system has detected a problem
    queueNextionCommand("s1.txt=\"TEST\"");
    queueNextionCommand("s1.pco=63488"); // Red
    queueNextionCommand("t0.txt=\"TEST\"");
    queueNextionCommand("t0.pco=63488");
    queueNextionCommand("page9.s1.txt=\"TEST\"");
    queueNextionCommand("page9.s1.pco=63488");
  } else {
    // NORMAL STATE
    queueNextionCommand("s1.txt=\"GOOD\"");
    queueNextionCommand("s1.pco=2016"); // Green
    queueNextionCommand("t0.txt=\"GOOD\"");
    queueNextionCommand("t0.pco=2016");
    queueNextionCommand("page9.s1.txt=\"GOOD\"");
    queueNextionCommand("page9.s1.pco=2016");
  }
}
*/

void checkMute() {
  static unsigned long lastCheck = 0;
  static bool wasInAlarm = false; // Track if we were previously in TEST

  if (millis() - lastCheck < 500) {
    return; // Run this UI update only every 500ms
  }
  lastCheck = millis();

  float currentPressure = readPressure(); // Ensure this returns accurate value
  float error = desiredPressure - currentPressure;


  
  // Step 2: After the grace period, show real-time state
  if (pressureDisplayIsGood == 0) {
    // ALARM STATE: TEST
    wasInAlarm = true;
    alarmActive = true;
    if (fullspeed == true){
    //queueNextionCommand("s1.txt=\"ON PROC\"");
    queueNextionCommand("vis s1,1");
    queueNextionCommand("vis t0,1");
    
    }
  
  } else {
    
    alarmActive = false;
    // Show GOOD during new grace period or normal state
    
    queueNextionCommand("vis s1,0");
    queueNextionCommand("vis t0,0");

  }
}

void printActualPressure() {
  float currentPressure = readPressure();
  actualPressure = (int)currentPressure; // nominal mmHg; diagnostic only
}

float readPressure() {
  // MP3V5050VC6U nominal conversion; positive vacuum magnitude in mmHg.
  uint32_t sum = 0;
  for (int i = 0; i < 16; ++i) {
    sum += analogReadMilliVolts(PRESSURE_ADC_PIN);
  }
  const float volts = sum / 16000.0f;
  const float vacuum = (0.94f - volts / PRESSURE_SENSOR_VS) / 0.018f * 7.50062f;
  static unsigned long lastLog = 0;
  if (millis() - lastLog >= 500) {
    lastLog = millis();
    Serial.printf("BENCH ADC: %.3f V, nominal vacuum: %.2f mmHg\n", volts, vacuum);
  }
  return vacuum;
}

// =======================================================================================
//                                 CALLBACKS (Adapted for RTOS)
// =======================================================================================

template<class Component>
static bool readNextionValue(Component& component, uint32_t* value) {
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    if (component.getValue(value)) return true;
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  Serial.println("Nextion read failed; start request cancelled.");
  return false;
}

void setBtnCallback(void *ptr) {
  vTaskDelay(pdMS_TO_TICKS(200));
  uint32_t tempVal = 0;

  if (!readNextionValue(setval, &tempVal)) return;
  //setval.getValue(&tempVal);
  startupTime = millis();
  p = tempVal; // This is from your original code
  valueToSend = map(tempVal, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);

  // Use queueNextionCommand for all UI updates
  vTaskDelay(pdMS_TO_TICKS(200));


  queueNextionCommand("page 4");
  vTaskDelay(pdMS_TO_TICKS(150));
  queueNextionCommand("ppres.val=" + String(p));
  vTaskDelay(pdMS_TO_TICKS(50));

  // This line was in your original, setting the text immediately
  // queueNextionCommand("s1.txt=\"TEST\""); // You might want this to be "GOOD" initially

  // Update state flags
  motorflag = 1;
  statusPreviousMillis = millis();
  operationStartTime = millis();
  buzzeron = 0;
  mutePressCount = 1;
  integral = 0; // Reset integral on a new run
  previousError = 0;
  startPressureReading = true;
  bool changed = false;
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAA_PRESSURE, p);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_PRESVAA);
  if (changed) {
    EEPROM.commit();
  }
  resumePresvaaState(p);

}
void endfresvaamotorcallback(void *ptr){
  writeFluidMotor(LOW);
  queueNextionCommand("page 2");
  
}

void endcallback(void *ptr){
  motorflag = 0;
  motorRunning = false;
  fluid_running = false;
  countdown_active = false;
  writePressureMotor(MOTOR_PWM_OFF);
  writeFluidMotor(LOW);
  freshva_activate = 0;
  presvaaiCurrentState = IDLE;
  count = 0;
  d = 0;
  buzzeron = 0;
  mutePressCount = 1;
  statusPreviousMillis = 0;

  if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) {
    EEPROM.commit();
  }
  Serial.println("[SYSTEM] All modes stopped. State saved.");

  queueNextionCommand("page 2");
}

// =======================================================================================
//                                 HELPER FUNCTIONS
// =======================================================================================

void queueNextionCommand(const String& cmd) {
    NextionMessage message{};
    if (cmd.length() >= sizeof(message.text)) return;
    cmd.toCharArray(message.text, sizeof(message.text));
    if(xQueueSend(nextionCommandQueue, &message, 0) != pdPASS) {
      // This can happen if the UI is updated very rapidly.
      // Serial.println("[Queue] Nextion command queue full!");
    }
}

void sendNextionCommand(const String& cmd) {
  if (xSemaphoreTakeRecursive(nextionMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    Serial2.print(cmd);
    Serial2.write(0xFF);
    Serial2.write(0xFF);
    Serial2.write(0xFF);
    xSemaphoreGiveRecursive(nextionMutex);
  }
}

/*
void countdownTask(void *parameter) {
   TickType_t xLastWakeTime;
   const TickType_t xFrequency = pdMS_TO_TICKS(1000);
   xLastWakeTime = xTaskGetTickCount();
    while (1) {
       vTaskDelayUntil(&xLastWakeTime, xFrequency);
        if (countdown_active) {
            if (hours == 0 && minutes == 0 && seconds == 0) {
                countdown_active = false;
                Serial.println("Countdown finished!");
            } else {
                if (seconds == 0) {
                    if (minutes == 0) {
                        if (hours > 0) {
                            hours--;
                            minutes = 59;
                        }
                    } else {
                        minutes--;
                    }
                    seconds = 59;
                } else {
                    seconds--;
                }
            }
            Serial.println(hours);
            queueNextionCommand("fh.val=" + String(hours));
        queueNextionCommand("fm.val=" + String(minutes));

        // Update the dwell timer on Page 11
        // <-- Targets 'f0' on page 11
        queueNextionCommand("vis page11.f0,0");
      vTaskDelay(pdMS_TO_TICKS(10)); // Give Nextion time to process

      // Step 2: Send the new value in a single, complete command string.
       queueNextionCommand("f0.val=" + String(hours));  
      vTaskDelay(pdMS_TO_TICKS(10)); // Give Nextion time to process

      // Step 3: Make the component visible again. It will now show the correct number.
      queueNextionCommand("vis page11.f0,1");
      queueNextionCommand("page11.n0.val=" + String(minutes)); // Targets 'n0' on page 11


            Serial.printf("Time Left: %02d:%02d:%02d\n", hours, minutes, seconds);
        }

    }
}
*/
void countdownTask(void *parameter) {
   TickType_t xLastWakeTime;
   const TickType_t xFrequency = pdMS_TO_TICKS(1000); // 1-second interval
   xLastWakeTime = xTaskGetTickCount();

   while (1) {
       vTaskDelayUntil(&xLastWakeTime, xFrequency);

       if (countdown_active) {
           // --- Part 1: Decrement the timer ---
           if (hours == 0 && minutes == 0 && seconds == 0) {
               countdown_active = false;
           } else {
               if (seconds == 0) {
                   if (minutes == 0) {
                       if (hours > 0) {
                           hours--;
                           minutes = 59;
                       }
                   } else {
                       minutes--;
                   }
                   seconds = 59;
               } else {
                   seconds--;
               }
           }
           
           // --- Part 2: State-Aware UI Update ---
           // This logic now checks the system's state before sending any commands.

           if (freshva_activate == 1) {
               // STATE: FRESVAA Run is active. Update Page 9.
               queueNextionCommand("page9.fh.val=" + String(hours));
               queueNextionCommand("page9.fm.val=" + String(minutes));
           } 
           else if (d == 1) {
               // STATE: FRESVAA Dwell is active. Update Page 11 using the anti-flicker method.
               // Update hours ('f0')
               queueNextionCommand("vis page11.f0,0");
               vTaskDelay(pdMS_TO_TICKS(10));
               queueNextionCommand("page11.f0.val=" + String(hours));
               vTaskDelay(pdMS_TO_TICKS(10));
               queueNextionCommand("vis page11.f0,1");

               // Update minutes ('n0')
               queueNextionCommand("vis page11.n0,0");
               vTaskDelay(pdMS_TO_TICKS(10));
               queueNextionCommand("page11.n0.val=" + String(minutes));
               vTaskDelay(pdMS_TO_TICKS(10));
               queueNextionCommand("vis page11.n0,1");
           }
           else if (presvaaiCurrentState == PRESVAAI_RUNNING) {
                // STATE: PRESVAAi Run is active. Update Page 6.
                queueNextionCommand("page6.runh.val=" + String(hours));
                queueNextionCommand("page6.runm.val=" + String(minutes));
           }
            else if (presvaaiCurrentState == PRESVAAI_RESTING) { 
                // STATE: PRESVAAi Rest is active. Update Page 7.
                buzzeron = 0;
                queueNextionCommand("page7.resth.val=" + String(hours));
                queueNextionCommand("page7.restm.val=" + String(minutes));
           }
       }
   }
}
void fresvaasetcallback(void* ptr) {
  vTaskDelay(pdMS_TO_TICKS(200));
  writeFluidMotor(LOW);
  presvaa_val = 0;
  ho = 0; mi = 0;
  h1 = 0; m1 = 0;
  fv = 0;
  count = 0;
  startupTime = millis();
  vTaskDelay(300); 
  Serial.println("FRESVAA Set Callback Triggered on Page 8");
  sendNextionCommand("page 8");
  const TickType_t xRetryDelay = pdMS_TO_TICKS(200);

  // These calls will succeed because the display is currently on page 8.
  if (!readNextionValue(fresvaa_pressure_1, &presvaa_val)) return;
 if (!readNextionValue(set_time_hour, &ho)) return;
   if (!readNextionValue(set_time_min, &mi)) return;
    if (!readNextionValue(dwell_time_hour, &h1)) return;
    if (!readNextionValue(dwell_time_min, &m1)) return;
    if (!readNextionValue(fluid_volume, &fv)) return;

  Serial.println();
  vTaskDelay(pdMS_TO_TICKS(200));
  Serial.println("pressure val:" + (String)presvaa_val);
  Serial.println("hour :" + (String)ho);
  Serial.println("mins:" + (String)mi);
  Serial.println("hour1:" + (String)h1);
  Serial.println("min1:" + (String)m1);
  Serial.println("fv:" + (String)fv);
  vTaskDelay(100);
  // --- EEPROM SAVE LOGIC ---
  // This now uses the corrected addresses and the robust `performEepromPut` helper
  // to save the multi-byte values without corruption.
  bool changed = false;
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_PRESSURE, presvaa_val);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_RUN_H, ho);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_RUN_M, mi);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_DWELL_H, h1);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_DWELL_M, m1);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_FLUID_VOL, fv);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_COUNT, count); 
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_FRESVAA);
  
  if (changed) {
    EEPROM.commit();
    Serial.println("[FRESVAA] State saved to EEPROM.");
  }

  hours  = ho;
  minutes = mi;

  Serial.println(hours);
  Serial.println(minutes);
  vTaskDelay(200);

  queueNextionCommand("page9.fh.val=" + String(ho));
  queueNextionCommand("page9.fm.val=" + String(mi));

  //queueNextionCommand("page9.n0.val=" + String(count));
  queueNextionCommand("page10.f0.val=" + String(fv));

  // Go to the main run page
  queueNextionCommand("page page9");
  p = presvaa_val;

  // Set the pressure value on the run page
  queueNextionCommand("page9.n18.val=" + String(p));
  vTaskDelay(200);

  valueToSend = map(presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);

  // Start the very first RUN countdown
  seconds = 0; // Ensure countdown starts fresh
  countdown_active = true;

  // Activate the pressure motor
  motorflag = 1;
  motorRunning = true;
  statusPreviousMillis = millis();
  buzzeron = 0;
  mutePressCount = 1;
  // Start the cycle
  //count = 0; // Ensure cycle count starts at 0
  freshva_activate = 1;
  fresvaa_task();

  // Set the main flag to indicate a FRESVAA cycle is active
}

void primecallback(void* ptr){
  // Read the current state of the motor pin
  int currentState = digitalRead(MOTOR_PIN_2);

  if (currentState == LOW) {
    // If it's off, turn it on
    writeFluidMotor(HIGH);
    Serial.println("Prime pump ON");
  } else {
    // If it's on, turn it off
    writeFluidMotor(LOW);
    Serial.println("Prime pump OFF");
  }
}

void dwell(){
  hours = h1;
  minutes = m1;
  seconds = 0;
  buzzeron = 0;
  countdown_active = true;
  d = 1;
  count = count+1;
  //queueNextionCommand("page9.n0.val=" + String(count));
  if (performEepromPut(EEPROM_ADDR_FRESVAA_COUNT, count)) {
      EEPROM.commit();
  }

  //queueNextionCommand("page11.f0.val=" + String(h1));
  //queueNextionCommand("page11.n0.val=" + String(m1));
}

void fluid(int fv){
  buzzeron = 0;
  if(fluid_running){
    
    queueNextionCommand("page10.f0.val=" + String(fv));
    vTaskDelay(pdMS_TO_TICKS(500));
    Serial.println("Starting fluid delivery for " + String(fv) + " units/seconds.");

    // Turn on the fluid pump/valve
    writeFluidMotor(HIGH);
    Serial.println("Motor Running");

    // *** FIX 1: Change the loop to count from 1 up to fv ***
    for(uint32_t i = 1; i <= fv; i++){
      // Check if the user has cancelled the operation
      if (!fluid_running) {
        Serial.println("Fluid delivery cancelled during loop.");
        break; // Exit the loop early
      }


      queueNextionCommand("vis page10.n0,0");
      vTaskDelay(pdMS_TO_TICKS(30)); // Give Nextion time to process

      // Step 2: Send the new value in a single, complete command string.
      queueNextionCommand("page10.n0.val=" + String(i));
      vTaskDelay(pdMS_TO_TICKS(30)); // Give Nextion time to process

      // Step 3: Make the component visible again. It will now show the correct number.
      queueNextionCommand("vis page10.n0,1");



      Serial.println("Fluid count: " + String(i));
      if(i==fv){
        queueNextionCommand("page10.n0.val=" + String(fv));
      }

      // Wait for 1 second to dispense and for the user to see the number
      vTaskDelay(pdMS_TO_TICKS(480));
    }

    // Turn off the fluid pump/valve
    writeFluidMotor(LOW);
    Serial.println("Motor Off");


    // Only proceed if the loop wasn't cancelled
    if (fluid_running) {
        Serial.println("Fluid delivery complete.");

        // *** FIX 2: Pause AFTER the loop so the user can see the final number ***
        // This gives the user 2 seconds to see the final count before the page changes.
        vTaskDelay(pdMS_TO_TICKS(200));

        // Now reset the counter and switch to the next page
        //queueNextionCommand("page10.n0.val=0");
        vTaskDelay(pdMS_TO_TICKS(200));
        queueNextionCommand("page 11");
        dwell();
    }
  }
}

void end_fresvaa(){
  presvaaiyes=0;
  motorflag = 0;
  motorRunning = false;
  writePressureMotor(255);
  displaysend = false;
  buzzeron = 0;
  mutePressCount = 1;
  statusPreviousMillis = 0;
  stopAllModesAndSaveState();


}

void fresvaa_task(){
  startupTime = millis();
  
  queueNextionCommand("n0.val=" + String(count));
  Serial.println("Count : " +  String(count));
  queueNextionCommand("page10.f0.val=" + String(fv));

  // Go to the main run page
  queueNextionCommand("page page9");
  
  // FIX: Add a delay here to ensure the page has changed before sending the next command
  vTaskDelay(pdMS_TO_TICKS(150));
  
  // Set the pressure value on the run page
  Serial.println("p3: " + String(p));
  
  // FIX: The component 'n18' is on page 9. The Nextion command should reflect that.
  queueNextionCommand("n18.val=" + String(p));

  // The rest of the function is correct
  valueToSend = map(presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);

  // Start the very first RUN countdown
  seconds = 0;
  countdown_active = true;

  // Activate the pressure motor
  motorflag = 1;
  motorRunning = true;
  statusPreviousMillis = millis();
  buzzeron = 0;
  mutePressCount = 1;

  // Set the main flag to indicate a FRESVAA cycle is active
  freshva_activate = 1;
}

void mainControlTask(void* pvParameters) {
    unsigned long lastDisplayUpdate = 0;
    for (;;) {
        checkMute();
        printActualPressure();

        if (motorflag == 1) {
            MotorStart();
            checkMillis();
        } else {
            writePressureMotor(MOTOR_PWM_OFF);
        }
        
        // --- PRESVAAi STATE MACHINE ---
        if (presvaaiCurrentState != IDLE) {
            // Check if the current countdown has finished
            if (countdown_active == false && (hours == 0 && minutes == 0 && seconds == 0)) {
                if (presvaaiCurrentState == PRESVAAI_RUNNING) {
                    // --- RUN TIME FINISHED, TRANSITION TO REST ---
                    Serial.println("[PRESVAAi] Run time finished. Switching to REST state.");
                    presvaaiCurrentState = PRESVAAI_RESTING;

                    // Stop the motor
                    motorflag = 0;
                    writePressureMotor(MOTOR_PWM_OFF);
                    
                    // Set timer to REST duration
                    hours = presvaai_rest_hours;
                    minutes = presvaai_rest_minutes;
                    seconds = 0;
                    countdown_active = true;
                    alarmActive = false;
                    // Go to REST page and update display
                    buzzeron = 0;
                    queueNextionCommand("page 7");
                    vTaskDelay(pdMS_TO_TICKS(50));
                    queueNextionCommand("resth.val=" + String(hours));
                    queueNextionCommand("restm.val=" + String(minutes));

                } else if (presvaaiCurrentState == PRESVAAI_RESTING) {
                    // --- REST TIME FINISHED, TRANSITION TO RUN ---
                    Serial.println("[PRESVAAi] Rest time finished. Switching back to RUN state.");
                    presvaaiCurrentState = PRESVAAI_RUNNING;
                    pressureDisplayIsGood=1;
                    // Start the motor
                    motorflag = 1;
                    // Set timer to RUN duration
                    hours = presvaai_run_hours;
                    minutes = presvaai_run_minutes;
                    alarmActive = false;
                    seconds = 0;
                    countdown_active = true;
                    buzzeron = 0;
                    // Go to RUN page and update display
                    queueNextionCommand("page 6");
                    vTaskDelay(pdMS_TO_TICKS(50));
                    queueNextionCommand("n16.val=" + String(p)); // Re-send pressure setpoint
                    queueNextionCommand("runh.val=" + String(hours));
                    queueNextionCommand("runm.val=" + String(minutes));
                }
            }

            // --- CONTINUOUSLY UPDATE DISPLAY (non-blocking) ---
            if (millis() - lastDisplayUpdate > 900) { // Update roughly once per second
                lastDisplayUpdate = millis();
                if (presvaaiCurrentState == PRESVAAI_RUNNING) {
                    queueNextionCommand("runh.val=" + String(hours));
                    queueNextionCommand("runm.val=" + String(minutes));
                    // Also update actual pressure
                    int pi = map(actualPressure, 760, 0, 0, 150);
                    //queueNextionCommand("ap2.val=" + String(pi));

                } else if (presvaaiCurrentState == PRESVAAI_RESTING) {
                    buzzeron = 0;
                    queueNextionCommand("resth.val=" + String(hours));
                    queueNextionCommand("restm.val=" + String(minutes));
                }
            }
        }

       // Inside mainControlTask() - THE CORRECTED LOGIC

// --- FRESVAA STATE MACHINE ---
// This block handles the transition from RUN phase to FLUID phase.
if (freshva_activate == 1) {
    if (countdown_active == false && hours == 0 && minutes == 0 && seconds == 0) {
        
        // --- FIX: This is a state transition, not an "end" event. ---
        // The incorrect call to end_fresvaa() has been removed.
        
        Serial.println("[FRESVAA] Run phase complete. Transitioning to Fluid phase.");
        
        // Stop the pressure motor, but keep the mode active
        motorflag = 0;
        writePressureMotor(MOTOR_PWM_OFF);

        // Go to the fluid page and start fluid delivery
        queueNextionCommand("page 10");
        vTaskDelay(pdMS_TO_TICKS(20)); // Give Nextion time to change page
        queueNextionCommand("page10.f0.val=" + String(fv));
        
        fluid_running = true;
        fluid(fv); // Start the fluid delivery process
        
        // Deactivate this check, as we are no longer in the run phase.
        // The state machine will now be managed by the fluid() and dwell() functions.
        freshva_activate = 0; 
    }
}

// This block handles the transition from DWELL phase back to RUN phase.
if ((countdown_active == false && hours == 0 && minutes == 0 && seconds == 0) && d == 1) {
    
    Serial.println("[FRESVAA] Dwell phase complete. Restarting Run phase.");

    hours = ho;
    minutes = mi;
                       
    // FIX: Corrected Nextion command syntax from your previous code
    
    vTaskDelay(pdMS_TO_TICKS(20));
    //queueNextionCommand("page9.n0.val=" + String(count));
    //Serial.println("page9.n0.val=" + String(count));

    queueNextionCommand("page 9");
    
    fresvaa_task(); // Re-start the run task
    
    d = 0; // Reset the dwell completion flag
}

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void endfresvaacallback(void* ptr){
  queueNextionCommand("page 2");
  motorflag = 0;
  motorRunning = false;
  buzzeron = 0;
  statusPreviousMillis = 0;
  mutePressCount = 1;
  startPressureReading = false;
  freshva_activate=0;
  countdown_active = false;
  stopAllModesAndSaveState();
  d = 0;
 // count = 0;
  fluid_running = false;
  writeFluidMotor(LOW); // <-- ADD THIS LINE
};

void end_flowcallback(void* ptr){
  queueNextionCommand("page 2");
  motorflag = 0;
  motorRunning = false;
  buzzeron = 0;
  statusPreviousMillis = 0;
  mutePressCount = 1;
  startPressureReading = false;
  freshva_activate=0;
  countdown_active = false;
  d = 0;
  //count = 0;
  fluid_running = false;
  stopAllModesAndSaveState();
  writeFluidMotor(LOW); // <-- ADD THIS LINE
};

void end_dwellcallback(void* ptr){
  queueNextionCommand("page 2");
  motorflag = 0;
  motorRunning = false;
  buzzeron = 0;
  statusPreviousMillis = 0;
  mutePressCount = 1;
  startPressureReading = false;
  freshva_activate=0;
  countdown_active = false;
  d = 0;
  //count = 0;
  fluid_running = false;
  writeFluidMotor(LOW); // <-- ADD THIS LINE
  stopAllModesAndSaveState();
};


void presvaai_setcallback(void* ptr) {
    // Add a print statement to confirm the callback is entered
    vTaskDelay(pdMS_TO_TICKS(200));
    startupTime = millis();
    Serial.println("[CALLBACK TRIGGERED] presvaai_setcallback has been entered.");

    uint32_t p_val = 0, rh = 0, rm = 0, th = 0, tm = 0;
    const TickType_t xRetryDelay = pdMS_TO_TICKS(100);

    // --- GET ALL VALUES FROM NEXTION ---
    if (!readNextionValue(presvaa_i_pressure_set, &p_val)) return;if (!readNextionValue(runtime_hour, &rh)) return;if (!readNextionValue(runtime_min, &rm)) return;if (!readNextionValue(resttime_hour, &th)) return;if (!readNextionValue(resttime_min, &tm)) return;Serial.println("[PRESVAAi] All values received successfully.");
    Serial.printf("Read Values -> Pressure: %u, Run: %uh %um, Rest: %uh %um\n", p_val, rh, rm, th, tm);

    // --- STORE THE SETTINGS GLOBALLY ---
    presvaai_set_pressure = p_val;
    presvaai_run_hours = rh;
    presvaai_run_minutes = rm;
    presvaai_rest_hours = th;
    presvaai_rest_minutes = tm;

    // --- CONFIGURE AND START THE *FIRST* RUN CYCLE ---
    p = presvaai_set_pressure;
    valueToSend = map(p, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX, 150, 5);

    // Reset motor control parameters
    motorflag = 1;
    integral = 0;
    previousError = 0;
    statusPreviousMillis = millis();
    buzzeron = 0;
    mutePressCount = 1;

    // Set the countdown timer to the RUN duration
    hours = presvaai_run_hours;
    minutes = presvaai_run_minutes;
    seconds = 0; // Start countdown immediately

    // --- GO TO THE RUN PAGE AND DISPLAY INITIAL VALUES ---
    queueNextionCommand("page 6");
    vTaskDelay(pdMS_TO_TICKS(50)); // Small delay to allow page change
    queueNextionCommand("n16.val=" + String(p));
    queueNextionCommand("runh.val=" + String(hours));
    queueNextionCommand("runm.val=" + String(minutes));

    // Activate the state machine and countdown
    presvaaiCurrentState = PRESVAAI_RUNNING;
    countdown_active = true;

    // --- EEPROM SAVE LOGIC ---
    // Save values to the new, non-conflicting PRESVAAi addresses.
    // Cast to uint8_t is safe because pressure/time values will be < 255.
    bool changed = false;
    changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_PRESSURE, (uint8_t)presvaai_set_pressure);
    changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_RUN_H, (uint8_t)presvaai_run_hours);
    changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_RUN_M, (uint8_t)presvaai_run_minutes);
    changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_REST_H, (uint8_t)presvaai_rest_hours);
    changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_REST_M, (uint8_t)presvaai_rest_minutes);
    changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_PRESVAAI);

    if (changed) {
        EEPROM.commit();
        Serial.println("[PRESVAAi] State saved to EEPROM.");
    }

    // Start the cycle using the resume function
    resumePresvaaiState();

    Serial.println("[PRESVAAI] Cycle started. State: RUNNING.");
}

void stopPresvaaiCycle() {
    Serial.println("[PRESVAAi] Cycle stopped by user.");
    presvaaiCurrentState = IDLE;
    countdown_active = false; // Stop the timer
    motorflag = 0;            // Disable motor logic
    motorRunning = false;
    writePressureMotor(MOTOR_PWM_OFF); // Immediately stop the motor
    buzzeron = 0;
    mutePressCount = 1;
    stopAllModesAndSaveState();

    // Go back to a neutral menu page
    queueNextionCommand("page 2");
}

void endPresvaaiRunCallback(void* ptr) {
    stopPresvaaiCycle();
    stopAllModesAndSaveState();
}

void endPresvaaiRestCallback(void* ptr) {
    stopPresvaaiCycle();
    stopAllModesAndSaveState();
}


//Settings

void h0PopCallback(void *ptr) {
  uint32_t sliderValue = 0;
  if (!readNextionValue(h0, &sliderValue)) return;

  // No change here, this is correct
  int brightness = map(sliderValue, 0, 100, 20, 100);

  char command[15];
  sprintf(command, "dims=%d", brightness);

  // --- THIS IS THE FIX ---
  // Write the brightness to its new, unique address
  EEPROM.write(EEPROM_ADDR_BRIGHTNESS, brightness); // Use update for efficiency!

  sendNextionCommand(command);
  EEPROM.commit();
}

// --- Step 4: Callback Function for the Main Menu Button (Push Event) ---
// I've renamed the function to reflect it's for a Push event.
void b0PopCallback(void *ptr) {
  //dbSerialPrintln("Main Menu button pushed. Changing to page 2.");
  Serial.println("Main Menu button pushed. Changing to page 2.");

  // The action is the same: send the command to change the page.
  sendNextionCommand("page 1");
}
int getBatteryLevel() {
    static int cachedLevel = -1;
    static unsigned long lastSampleTime = 0;
    const unsigned long SAMPLE_INTERVAL_MS = 1000; // refresh every 1s

    unsigned long currentTime = millis();

    // Don't update battery reading if motor is running
    if (motorRunning) {
        return cachedLevel;
    }
    
    // Update only if enough time passed or never updated before
    if ((currentTime - lastSampleTime >= SAMPLE_INTERVAL_MS) || cachedLevel == -1) {
        int level = computeBatteryLevel();
        if (level != -1) {
            cachedLevel = level;
            lastSampleTime = currentTime;
        }
    }

    return cachedLevel;
}


int computeBatteryLevel() {
    // --- Take ADC readings ---
    uint32_t totalADC = 0;
    for (int i = 0; i < 50; i++) {
        totalADC += analogRead(BATT_ADC_PIN);
        delayMicroseconds(100);
    }
    int avgADC = totalADC / 50;

    // --- Convert to battery voltage ---
    float pinVoltage = (avgADC / ADC_RESOLUTION) * ADC_REF_VOLTAGE;
    float batteryVoltage = pinVoltage * ((R1 + R2) / R2);

    // Calibration correction
    batteryVoltage -= 0.55;
    batteryVoltage = constrain(batteryVoltage, 0.0, 12.6);

    // --- Exponential Moving Average (smooths readings) ---
    static bool firstRun = true;
    static float filteredVoltage = 0;
    if (firstRun) {
        filteredVoltage = batteryVoltage; // initialize filter
        firstRun = false;
    } else {
        filteredVoltage = 0.9 * filteredVoltage + 0.1 * batteryVoltage; 
    }

    Serial.println("Battery Voltage: " + String(filteredVoltage));

    // --- Hysteresis-based 3-bar mapping ---
    static int lastLevel = -1;
    float v = filteredVoltage;

    if (lastLevel == -1) {
        // Initial mapping
        if      (v >= 11.0) lastLevel = 100;
        else if (v >= 9.5)  lastLevel = 50;
        else                lastLevel = 0;
    }

    // Wider hysteresis rules (to reduce oscillation)
    if      (lastLevel == 100 && v < 10.3) lastLevel = 50;
    else if (lastLevel == 50  && v < 9.3)  lastLevel = 0;
    else if (lastLevel == 0   && v > 9.7)  lastLevel = 50;
    else if (lastLevel == 50  && v > 11.2) lastLevel = 100;

    return lastLevel;
}


void batteryMonitorTask(void* pvParameters) {
    static int lastGoodLevel = -1;

    for (;;) {
        int level = getBatteryLevel();

        if (level != -1) {
            lastGoodLevel = level;
            String cmd = "j0.val=" + String(lastGoodLevel); // Update progress bar or gauge
            queueNextionCommand(cmd);
        } else {
            // queueNextionCommand("t0.txt=\"Calculating...\"");
        }

        vTaskDelay(pdMS_TO_TICKS(200)); // Repeat every 200ms
    }
}

void buzzerAndMuteTask(void* pvParameters) {
    // This static variable is now local to this task
    // Serial.println(analogRead(BUZZER));
    int lastButtonState = HIGH; 
    const TickType_t xFrequency = pdMS_TO_TICKS(100); // Check button every 25ms for responsiveness
    
    for (;;) {
        // --- Part 1: Handle the physical mute button press ---
        int currentButtonState = digitalRead(PUSH_BUTTON);
        
        // Check for a button press (transition from LOW to HIGH because of PULLUP)
        if (currentButtonState == HIGH && lastButtonState == LOW) {
            // Only act if an alarm is currently active and not already silenced.
            if (buzzeron == 1 && !buzzerSilenced) {
                buzzerSilenced = true; // Silence the alarm for this event.
                Serial.println("[BuzzerTask] Mute button pressed. Buzzer silenced.");
            }
        }
        lastButtonState = currentButtonState;

        // --- Part 2: Control the physical buzzer ---
        // The buzzer should sound ONLY if an alarm is active AND it has not been silenced.
        if (buzzeron == 1 && !buzzerSilenced) {
            digitalWrite(BUZZER, HIGH);
        } else {
            digitalWrite(BUZZER, LOW); // Turn buzzer off in all other cases.
        }

        // Wait for a short period before the next check.
        vTaskDelay(xFrequency);
    }
}
