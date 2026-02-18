//STON-PROBE r58
// =============================================================================
//
//   ███████╗████████╗ ██████╗ ███╗   ██╗      ██████╗ ██████╗  ██████╗ ██████╗ ███████╗
//   ██╔════╝╚══██╔══╝ ╚═════╝ ████╗  ██║      ██╔══██╗██╔══██╗██╔═══██╗██╔══██╗██╔════╝
//   ███████╗   ██║    ██████╗ ██╔██╗ ██║█████╗██████╔╝██████╔╝██║   ██║██████╔╝█████╗  
//   ╚════██║   ██║   ██╔═══██║██║╚██╗██║╚════╝██╔═══╝ ██╔══██╗██║   ██║██╔══██╗██╔══╝  
//   ███████║   ██║   ╚██████╔╝██║ ╚████║      ██║     ██║  ██║╚██████╔╝██████╔╝███████╗
//   ╚══════╝   ╚═╝    ╚═════╝ ╚═╝  ╚═══╝      ╚═╝     ╚═╝  ╚═╝ ╚═════╝ ╚═════╝ ╚══════╝
//
//   Force-Sensing Endstop for 3D Printers
//   Hardware: QT Py SAMD21 + NAU7802 Load Cell ADC
//   
//   Repository: https://github.com/STON-PRINTERS
//   License: GPL-3.0
//
// =============================================================================
//
//   QUICK START
//   -----------
//   1. Flash this firmware to QT Py SAMD21
//   2. Connect load cell to NAU7802 (E+, E-, A+, A-)
//   3. Wire ENDSTOP_PIN (A6) to your printer's endstop input
//   4. Wire TARE_PIN (A7) to a button or printer GPIO for zeroing
//   5. Power on - Bright Green > White > Dim Green = Ready
//
//   For STON-WOLF E3EZ board:
//   - A6 (QTPy) → PA6 (E3EZ endstop input)
//   - A7 (QTPy) → PA7 (E3EZ tare signal)
//
// =============================================================================
//
//   FILTER MODES (response time with filtering)
//   -------------------------------------------
//   LOW    = 25ms  (Yellow)
//   MEDIUM = 37ms  (White) ← Default
//   HIGH   = 75ms  (Magenta)
//
//   LED STATUS
//   ----------
//   Bright Red=startup, Dim Green=ready, Blue=triggered, 
//   White=taring, Yellow=Weight Overload, Magenta=SET_PROBE is active (double tare pulses)
//   Red fast strobe=healing (50ms), 
//   Red solid=fault (retries every 5s)
//
//
// =============================================================================
//
//   SERIAL COMMANDS (115200 baud)
//   -----------------------------
//   tare        - Zero sensor (keeps current mode)
//   stream      - Toggle live data ON/OFF
//   debug       - Toggle text format
//   status      - Show state, mode, thresholds
//   pos <val>   - Set + threshold
//   neg <val>   - Set - threshold
//   median <v>  - Set median size (1-9, odd)
//   savgol <v>  - Set savgol window (0=off, 3/5/7/9)
//   save        - Save all settings to flash
//   reset       - Reboot
//   help        - Show commands
//
// =============================================================================

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_SleepyDog.h>  // Hardware watchdog
#include <SparkFun_Qwiic_Scale_NAU7802_Arduino_Library.h>
#include <Wire.h>
#include <FlashStorage.h>

// =============================================================================
// USER CONFIGURATION
// =============================================================================

// Pin assignments (QT Py SAMD21)
#define ENDSTOP_PIN      A6      // Output to printer endstop input
#define TARE_PIN         A7      // Input for tare button/signal
#define NEOPIXEL_PIN     11      // Onboard NeoPixel

// Trigger thresholds (raw ADC counts)
#define DEFAULT_POS_THRESHOLD   30000   // Compression trigger
#define DEFAULT_NEG_THRESHOLD   15000   // Tension trigger

// Overload thresholds (raw ADC counts)
#define OVERLOAD_THRESHOLD_POS  400000  // Compression overload
#define OVERLOAD_THRESHOLD_NEG  50000   // Tension overload

// Hysteresis
#define HYSTERESIS_PERCENT      10      // Release at 90% of trigger

// =============================================================================
// TWO-PULSE CONFIGURATION (r54) - Easy to adjust!
// =============================================================================
// Single pulse < TARE_ONLY_MAX = just tare
// Pulse 1 >= TARE_ONLY_MAX = settings mode, wait for pulse 2

// Pulse timing
#define TARE_ONLY_MAX_MS        120     // < 120ms = just tare
#define FILTER_PULSE_MIN_MS     120     // Pulse 1 min for settings mode
#define FILTER_PULSE_MAX_MS     200     // Pulse 1 max
#define THRESH_PULSE_MIN_MS     100     // Pulse 2 min
#define THRESH_PULSE_MAX_MS     400     // Pulse 2 max
#define PULSE_GAP_TIMEOUT_MS    700     // Max wait for pulse 2 after pulse 1
#define PULSE_GAP_MIN_MS        50      // Min gap between pulses

// Threshold multiplier range
#define THRESH_MULT_MIN         0.75f   // At THRESH_PULSE_MIN_MS
#define THRESH_MULT_MAX         2.0f    // At THRESH_PULSE_MAX_MS
#define THRESH_MULT_DEFAULT     1.0f    // Center/default

// Filter levels (based on pulse 1 duration)
// 120-139ms = M3/S0, 140-159ms = M3/S3, 160-179ms = M5/S5
// 180-199ms = M7/S7, 200+ms = M9/S9

// Tare sampling
#define SAMPLES_TO_AVERAGE      5       // Samples for tare averaging
#define HOLDOFF_CYCLES          5       // Ignore readings after tare

// Timing
#define STARTUP_DELAY_MS        2000    // Warmup time
#define DEBOUNCE_US             20000   // Tare button debounce (20ms)
#define OVERLOAD_FLASH_MS       500    // Overload LED flash interval (slow 1s on/off)
#define HEALING_FLASH_MS        50      // Healing LED flash interval (fast strobe)
#define SENSOR_TIMEOUT_MS       500     // Fault if no valid reading
#define MODE_FLASH_MS           200     // Mode confirmation flash duration
#define IDLE_CHECK_MS           600000  // Health check after 10 min idle
#define HEALING_RETRY_MS        500     // Delay between healing attempts

// Reliability
#define MAX_CAL_RETRIES         3       // AFE calibration retry attempts
#define READING_MIN             -8388608L
#define READING_MAX             8388607L
#define READING_MARGIN          1000
#define MAX_INVALID_BEFORE_RESET 3      // I2C reset after N consecutive bad reads
#define NAU7802_I2C_ADDR        0x2A    // NAU7802 I2C address

// Stuck value detection (R21)
#define MAX_IDENTICAL_READINGS  10      // 10 identical = stuck (~125ms @ 80 SPS)
#define GAP_DETECTION_MS        2000    // Force recalibration if reading gap exceeds this
#define HEALING_SPREAD_MAX      50000   // Max spread in readings to consider stable
#define HEALING_SAMPLE_DELAY_MS 15      // Delay between healing verification samples

// Serial
#define SERIAL_BAUD_RATE        115200
#define SERIAL_OUTPUT_INTERVAL  100

// =============================================================================
// LED COLORS
// =============================================================================
#define COLOR_OFF                0, 0, 0
#define COLOR_STARTUP            100, 0, 0     // Bright red (startup/init)
#define COLOR_READY              0, 40, 0      // Dim green (standby)
#define COLOR_FAULT              100, 0, 0     // Red solid (unrecoverable)
#define COLOR_OVERLOAD           100, 80, 0     // Orange (slow flash 1s)
#define COLOR_HEALING            60, 0, 0     // Red (fast flash 50ms)
#define COLOR_TARE               100, 100, 100 // White (taring)
#define COLOR_LISTENING          100, 0, 100   // Purple (waiting for pulse 2)
#define COLOR_WEIGHT_TRIGGER     0, 0, 120     // Blue (triggered)



// =============================================================================
// SAVITZKY-GOLAY COEFFICIENTS
// =============================================================================
const int8_t savgolCoeff3[3] = {1, 1, 1};
const uint8_t savgolNorm3 = 3;

const int8_t savgolCoeff5[5] = {-3, 12, 17, 12, -3};
const uint8_t savgolNorm5 = 35;

const int8_t savgolCoeff7[7] = {-2, 3, 6, 7, 6, 3, -2};
const uint8_t savgolNorm7 = 21;

const int8_t savgolCoeff9[9] = {-21, 14, 39, 54, 59, 54, 39, 14, -21};
const uint8_t savgolNorm9 = 231;

// =============================================================================
// INTERNAL
// =============================================================================
// FILTER DEFAULTS
uint8_t medianSize = 3;          // default median window
uint8_t savgolWindow = 3;        // default Savitzky-Golay window
float thresholdMultiplier = 1.0f; // default threshold multiplier


typedef struct {
  long positiveThreshold;
  long negativeThreshold;
  long tareOffset;
  uint8_t savedMedianSize;
  uint8_t savedSavgolWindow;
  bool initialized;
} Settings;

FlashStorage(settingsStorage, Settings);

NAU7802 nau;
Adafruit_NeoPixel pixel(1, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// Thresholds
long positiveThreshold = DEFAULT_POS_THRESHOLD;
long negativeThreshold = DEFAULT_NEG_THRESHOLD;
long tareOffset = 0;

// Hysteresis release points
long positiveRelease;
long negativeRelease;


// Median filter state (max size 9)
#define MAX_MEDIAN_SIZE 9
long medianBuffer[MAX_MEDIAN_SIZE];
uint8_t medianIndex = 0;
bool medianFilled = false;

// Savitzky-Golay buffer (max size 9)
#define MAX_SAVGOL_WINDOW 9
long savgolBuffer[MAX_SAVGOL_WINDOW];
uint8_t savgolIndex = 0;
bool savgolFilled = false;

// State
bool sensorFault = false;
bool sensorOverload = false;
bool sensorHealing = false;  //  healing mode
unsigned long lastValidReading = 0;
unsigned long lastTareTime = 0;
uint8_t consecutiveInvalidReadings = 0;
uint8_t holdoffCounter = 0;

// Watchdog recovery (r54)
bool watchdogReset = false;  // True if we just recovered from WDT reset
int watchdogTimeout = 0;     // Current WDT timeout in ms

// Stuck value detection (R21)
long lastRawReading = 0;
long lastAdjusted = 0;  // For status display
uint8_t identicalReadingCount = 0;

// Trigger state
enum TriggerState { TRIGGER_NONE, TRIGGER_WEIGHT, TRIGGER_OVERLOAD, TRIGGER_FAULT };
TriggerState currentTrigger = TRIGGER_NONE;
TriggerState lastTrigger = TRIGGER_NONE;
bool weightTriggered = false;

// LED flashing
unsigned long lastFlash = 0;
bool flashLedState = false;

// Two-pulse system (r54)
volatile bool pulse1Complete = false;
volatile bool pulse2Complete = false;
volatile unsigned long pulse1Duration = 0;
volatile unsigned long pulse2Duration = 0;
volatile unsigned long pulse1EndTime = 0;
bool waitingForPulse2 = false;

// Tare timing (legacy, still used for ISR)
volatile bool tarePending = false;
volatile unsigned long tareStartTime = 0;
volatile unsigned long tareEndTime = 0;
unsigned long lastInterruptTime = 0;

// Debug
bool streamingEnabled = false;
bool debugModeEnabled = false;
unsigned long lastSerialOutput = 0;

// Non-blocking serial console
char serialBuffer[64];
uint8_t serialIndex = 0;

// =============================================================================
// FUNCTION DECLARATIONS
// =============================================================================
bool initSensor();
void loadSettings();
void saveSettings();
void updateHysteresis();
bool performTare();
bool calibrateSensor();
bool isValidReading(long reading);
bool checkSensorConnected();
void resetI2C();
void setLED(uint8_t r, uint8_t g, uint8_t b);
void tareISR();
void tareReleaseISR();
void checkSerialConsole();
void processCommand(const char* cmd);
void enterFaultState();
void updateOverloadLed();
void updateHealingLed();
bool checkReadingsChanging();
long medianFilter(long newVal);
void resetMedianFilter();
long savgolFilter(long newVal);
void resetSavgolFilter();
void applyFilterFromPulse(unsigned long pulseMs);
void applyThresholdFromPulse(unsigned long pulseMs);

// =============================================================================
// SETUP
// =============================================================================
void setup() {
  // FIRST: Set up safe state before anything else
  pinMode(ENDSTOP_PIN, OUTPUT);
  digitalWrite(ENDSTOP_PIN, LOW);  // Safe state
  
  pixel.begin();
  setLED(COLOR_STARTUP);  // Bright red = starting up

  Serial.begin(SERIAL_BAUD_RATE);
  delay(100);  // Let serial settle
  
  Serial.println();
  Serial.println(F("=== STON-PROBE r58 ==="));
  
  // Check if this is a watchdog reset
  // On SAMD21, we can check the reset cause register
  uint8_t resetCause = PM->RCAUSE.reg;
  if (resetCause & PM_RCAUSE_WDT) {
    watchdogReset = true;
    Serial.println(F("*** WATCHDOG RESET ***"));
    Serial.println(F("I2C hang detected, recovered"));
  }
  
  // Enable watchdog with 2 second timeout
  // This protects against I2C hangs during init
  watchdogTimeout = Watchdog.enable(2000);
  Serial.print(F("Watchdog: ")); Serial.print(watchdogTimeout); Serial.println(F("ms"));
  
  // Tare pin with interrupts
  pinMode(TARE_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TARE_PIN), tareISR, FALLING);

  loadSettings();
  updateHysteresis();
  resetMedianFilter();
  resetSavgolFilter();
  
  Watchdog.reset();  // Pet the dog
  
  if (!initSensor()) {
    Serial.println(F("ERROR: Sensor init failed"));
    enterFaultState();
    return;
  }
  
  Watchdog.reset();  // Pet the dog
  
  Serial.println(F("Warming up..."));
  // Break up the delay so we can pet the watchdog
  for (int i = 0; i < 20; i++) {
    delay(100);
    Watchdog.reset();
  }
  
  if (!performTare()) {
    Serial.println(F("ERROR: Initial tare failed"));
    enterFaultState();
    return;
  }
  
  sensorFault = false;
  sensorOverload = false;
  sensorHealing = false;
  digitalWrite(ENDSTOP_PIN, HIGH);
  setLED(COLOR_READY);
  lastValidReading = millis();
  lastTareTime = millis();
  
  Watchdog.reset();
  
  Serial.println(F("Ready!"));
  Serial.println(F("'help' for commands"));
  Serial.println();
}

// =============================================================================
// MAIN LOOP
// =============================================================================
void loop() {
  // Pet the watchdog at start of every loop
  // If we hang in I2C, watchdog will reset us
  Watchdog.reset();
  
  checkSerialConsole();

  // Fault state - solid red, don't try I2C, wait for manual intervention
  if (sensorFault) {
    setLED(COLOR_FAULT);
    digitalWrite(ENDSTOP_PIN, LOW);
    // Just sit here safely - user can power cycle
    return;
  }

  // =========================================================================
  // HEALING MODE - try to recover from stuck values (like zero bug)
  // If amp is unplugged, I2C will hang and watchdog will reset us - that's OK
  // =========================================================================
  if (sensorHealing) {
    Watchdog.reset();
    updateHealingLed();
    digitalWrite(ENDSTOP_PIN, LOW);  // Safe state
    
    // Try recovery every 2 seconds
    static unsigned long lastHealAttempt = 0;
    static uint8_t healAttempts = 0;
    
    if (millis() - lastHealAttempt > 2000) {
      lastHealAttempt = millis();
      healAttempts++;
      
      Serial.print(F("Heal attempt ")); Serial.println(healAttempts);
      
      // Reset I2C bus (fixes stuck bus)
      Watchdog.reset();
      resetI2C();
      Watchdog.reset();
      
      // Try to reinit and tare
      if (initSensor()) {
        Watchdog.reset();
        delay(100);
        if (performTare()) {
          // Check we're getting real data now
          Watchdog.reset();
          unsigned long timeout = millis();
          while (!nau.available()) {
            Watchdog.reset();
            if (millis() - timeout > 200) break;
          }
          if (nau.available()) {
            long reading = nau.getReading();
            if (reading != 0 && isValidReading(reading)) {
              // SUCCESS - back to normal
              sensorHealing = false;
              healAttempts = 0;
              identicalReadingCount = 0;
              lastRawReading = 0;
              lastValidReading = millis();
              lastTareTime = millis();
              digitalWrite(ENDSTOP_PIN, HIGH);
              setLED(COLOR_READY);
              Serial.println(F("HEALED!"));
              return;
            }
          }
        }
      }
      Serial.println(F("  ...failed"));
      
      // After 5 failed attempts, just stay red (probably unplugged)
      if (healAttempts >= 5) {
        Serial.println(F("Giving up - power cycle to recover"));
        healAttempts = 5;  // Stop counting
      }
    }
    
    // Tare button also triggers immediate attempt
    if (tarePending) {
      tarePending = false;
      pulse1Complete = false;
      pulse2Complete = false;
      lastHealAttempt = 0;  // Force immediate retry
    }
    
    return;
  }

  // =========================================================================
  // WAITING FOR PULSE 2 (r54)
  // =========================================================================
  if (waitingForPulse2) {
    Watchdog.reset();
    
    // Check if pulse 2 arrived
    if (pulse2Complete) {
      waitingForPulse2 = false;
      
      // Apply filter settings from pulse 1
      applyFilterFromPulse(pulse1Duration);
      
      // Apply threshold from pulse 2
      applyThresholdFromPulse(pulse2Duration);
      
      Serial.print(F("Settings: P1=")); Serial.print(pulse1Duration);
      Serial.print(F("ms P2=")); Serial.print(pulse2Duration);
      Serial.print(F("ms Mult=")); Serial.println(thresholdMultiplier);
      
      // Now tare
      setLED(COLOR_TARE);
      Watchdog.reset();
      if (performTare()) {
        sensorFault = false;
        sensorOverload = false;
        sensorHealing = false;
        lastValidReading = millis();
        lastTareTime = millis();
        identicalReadingCount = 0;
        lastRawReading = 0;
        setLED(COLOR_READY);
        Serial.println(F("Tare OK"));
      } else {
        Serial.println(F("Tare FAILED"));
        setLED(COLOR_READY);
      }
      
      // Reset pulse state
      pulse1Complete = false;
      pulse2Complete = false;
      tarePending = false;
      return;
    }
    
    // Timeout waiting for pulse 2 - just do tare
    if (millis() - pulse1EndTime > PULSE_GAP_TIMEOUT_MS) {
      waitingForPulse2 = false;
      Serial.println(F("No pulse 2 - tare only"));
      
      setLED(COLOR_TARE);
      Watchdog.reset();
      if (performTare()) {
        sensorFault = false;
        sensorOverload = false;
        sensorHealing = false;
        lastValidReading = millis();
        lastTareTime = millis();
        identicalReadingCount = 0;
        lastRawReading = 0;
        setLED(COLOR_READY);
        Serial.println(F("Tare OK"));
      } else {
        Serial.println(F("Tare FAILED"));
        setLED(COLOR_READY);
      }
      
      pulse1Complete = false;
      pulse2Complete = false;
      tarePending = false;
      return;
    }
    
    return;  // Keep waiting
  }

  // =========================================================================
  // PULSE PROCESSING (r54)
  // =========================================================================
  if (tarePending || pulse1Complete) {
    tarePending = false;
    
    if (pulse1Complete && !pulse2Complete) {
      // Got pulse 1, check what to do
      
      if (pulse1Duration < TARE_ONLY_MAX_MS) {
        // Short pulse = just tare
        Serial.print(F("Quick tare (")); Serial.print(pulse1Duration); Serial.println(F("ms)"));
        
        setLED(COLOR_TARE);
        Watchdog.reset();
        if (performTare()) {
          sensorFault = false;
          sensorOverload = false;
          sensorHealing = false;
          lastValidReading = millis();
          lastTareTime = millis();
          identicalReadingCount = 0;
          lastRawReading = 0;
          setLED(COLOR_READY);
          Serial.println(F("Tare OK"));
        } else {
          Serial.println(F("Tare FAILED"));
          setLED(COLOR_READY);
        }
        
        pulse1Complete = false;
        pulse2Complete = false;
        
      } else {
        // Long pulse = settings mode, wait for pulse 2
        Serial.print(F("Pulse 1: ")); Serial.print(pulse1Duration); Serial.println(F("ms - waiting for P2"));
        setLED(COLOR_LISTENING);
        waitingForPulse2 = true;
        // pulse1EndTime already set by ISR
      }
      
      return;
    }
  }

  // Read sensor - THIS IS WHERE HANG CAN OCCUR
  // Watchdog will catch us if we hang here
  if (!nau.available()) return;
  
  long rawReading = nau.getReading();
  lastValidReading = millis();  // Got a reading!
  
  // =========================================================================
  // ZERO VALUE BUG DETECTION - ADC sometimes sends zeros
  // =========================================================================
  static uint8_t zeroCount = 0;
  if (rawReading == 0) {
    zeroCount++;
    if (zeroCount >= 3) {  // 3 zeros in a row = ADC bug
      Serial.println(F("ZERO BUG - healing"));
      sensorHealing = true;
      setLED(COLOR_HEALING);
      digitalWrite(ENDSTOP_PIN, LOW);
      zeroCount = 0;
      return;
    }
  } else {
    zeroCount = 0;
  }
  
  // =========================================================================
  // STUCK VALUE DETECTION
  // =========================================================================
  if (rawReading == lastRawReading) {
    identicalReadingCount++;
    if (identicalReadingCount >= MAX_IDENTICAL_READINGS) {
      Serial.println(F("STUCK VALUE - healing"));
      sensorHealing = true;
      setLED(COLOR_HEALING);
      digitalWrite(ENDSTOP_PIN, LOW);
      return;
    }
  } else {
    identicalReadingCount = 0;
  }
  lastRawReading = rawReading;
  
  // =========================================================================
  // VALIDITY CHECK
  // =========================================================================
  if (!isValidReading(rawReading)) {
    consecutiveInvalidReadings++;
    if (consecutiveInvalidReadings >= MAX_INVALID_BEFORE_RESET) {
      Serial.println(F("INVALID READS - healing"));
      sensorHealing = true;
      setLED(COLOR_HEALING);
      digitalWrite(ENDSTOP_PIN, LOW);
      return;
    }
    return;
  }
  consecutiveInvalidReadings = 0;

  // =========================================================================
  // FILTER CHAIN
  // =========================================================================
  long filtered = rawReading;
  
  if (medianSize > 0) {
    filtered = medianFilter(filtered);
  }
  
  if (savgolWindow > 0) {
    filtered = savgolFilter(filtered);
  }
  
  long adjusted = filtered - tareOffset;
  lastAdjusted = adjusted;  // Store for status command

  // =========================================================================
  // OVERLOAD CHECK
  // =========================================================================
  bool wasOverload = sensorOverload;
  sensorOverload = (adjusted >= OVERLOAD_THRESHOLD_POS || adjusted <= -OVERLOAD_THRESHOLD_NEG);
  
  if (sensorOverload) {
    currentTrigger = TRIGGER_OVERLOAD;
    digitalWrite(ENDSTOP_PIN, LOW);  // Safety FIRST
    
    if (!wasOverload && streamingEnabled) {
      Serial.print(F("OVERLOAD:")); Serial.println(adjusted);
    }
    
    updateOverloadLed();
    
  } else if (wasOverload) {
    setLED(COLOR_READY);
    lastTrigger = TRIGGER_NONE;
    if (streamingEnabled) {
      Serial.println(F("OVL_CLR"));
    }
  }

  // Holdoff after tare
  if (holdoffCounter > 0) {
    holdoffCounter--;
  } else if (!sensorOverload) {
    // =========================================================================
    // WEIGHT THRESHOLD (with multiplier from r54)
    // =========================================================================
    long effectivePos = (long)(positiveThreshold * thresholdMultiplier);
    long effectiveNeg = (long)(negativeThreshold * thresholdMultiplier);
    long effectivePosRelease = (long)(positiveRelease * thresholdMultiplier);
    long effectiveNegRelease = (long)(negativeRelease * thresholdMultiplier);
    
    bool overThreshold = (adjusted >= effectivePos || adjusted <= -effectiveNeg);
    bool underRelease = (adjusted < effectivePosRelease && adjusted > -effectiveNegRelease);
    
    if (!weightTriggered) {
      if (overThreshold) {
        weightTriggered = true;
      }
    } else {
      if (underRelease) {
        weightTriggered = false;
      }
    }

    TriggerState newTrigger = weightTriggered ? TRIGGER_WEIGHT : TRIGGER_NONE;

    // CRITICAL: Set endstop pin IMMEDIATELY - before anything else
    digitalWrite(ENDSTOP_PIN, (newTrigger != TRIGGER_NONE) ? LOW : HIGH);

    if (newTrigger != currentTrigger) {
      currentTrigger = newTrigger;
      
      // LED update (~30µs)
      if (currentTrigger == TRIGGER_WEIGHT) {
        setLED(COLOR_WEIGHT_TRIGGER);
      } else {
        setLED(COLOR_READY);
      }
      
      // Serial ONLY when streaming enabled - zero cost in production
      if (streamingEnabled) {
        if (currentTrigger == TRIGGER_WEIGHT) {
          Serial.print(F("TRIG:")); Serial.println(adjusted);
        } else {
          Serial.println(F("REL"));
        }
      }
      
      lastTrigger = currentTrigger;
    }
  }

  // =========================================================================
  // STREAMING OUTPUT
  // =========================================================================
  if (streamingEnabled && millis() - lastSerialOutput >= SERIAL_OUTPUT_INTERVAL) {
    lastSerialOutput = millis();
    
    // Calculate effective thresholds (with multiplier applied)
    long effectivePos = (long)(positiveThreshold * thresholdMultiplier);
    long effectiveNeg = (long)(negativeThreshold * thresholdMultiplier);
    
    if (debugModeEnabled) {
      // Human-readable text format
      Serial.print(F("Raw:")); Serial.print(rawReading);
      Serial.print(F(" Filt:")); Serial.print(filtered);
      Serial.print(F(" Adj:")); Serial.print(adjusted);
      Serial.print(F(" Mult:")); Serial.print(thresholdMultiplier, 2);
      Serial.print(F(" EffPos:")); Serial.print(effectivePos);
      Serial.print(F(" EffNeg:")); Serial.print(effectiveNeg);
      Serial.print(F(" Ident:")); Serial.print(identicalReadingCount);
      Serial.print(F(" Trig:"));
      switch (currentTrigger) {
        case TRIGGER_WEIGHT:   Serial.println(F("WEIGHT")); break;
        case TRIGGER_OVERLOAD: Serial.println(F("OVERLOAD")); break;
        default:               Serial.println(F("none")); break;
      }
    } else {
      // Arduino Serial Plotter format (comma-separated)
      // Shows: signal, effective trigger thresholds, and trigger state
      Serial.print(F("Adjusted:"));
      Serial.print(adjusted);
      Serial.print(F(",EffThreshPos:"));
      Serial.print(effectivePos);
      Serial.print(F(",EffThreshNeg:"));
      Serial.print(-effectiveNeg);
      Serial.print(F(",Trigger:"));
      Serial.println((currentTrigger != TRIGGER_NONE) ? effectivePos : 0);
    }
  }
}  // end loop()

// =============================================================================
// HEALING FUNCTIONS
// =============================================================================
bool checkReadingsChanging() {
  // Take a few readings and check they're not identical AND stable
  Watchdog.reset();
  long readings[5];
  
  for (int i = 0; i < 5; i++) {
    unsigned long timeout = millis();
    while (!nau.available()) {
      if (millis() - timeout > 100) return false;  // Timeout
    }
    readings[i] = nau.getReading();
    delay(HEALING_SAMPLE_DELAY_MS);  // ~80 SPS
  }
  
  // Check if at least one reading is different (not stuck)
  bool changing = false;
  for (int i = 1; i < 5; i++) {
    if (readings[i] != readings[0]) {
      changing = true;
      break;
    }
  }
  
  if (!changing) {
    Serial.println(F("  Readings still stuck"));
    return false;
  }
  
  // Check readings are stable (not wildly jumping after reconnect)
  long minVal = readings[0];
  long maxVal = readings[0];
  for (int i = 1; i < 5; i++) {
    if (readings[i] < minVal) minVal = readings[i];
    if (readings[i] > maxVal) maxVal = readings[i];
  }
  long spread = maxVal - minVal;
  
  if (spread > HEALING_SPREAD_MAX) {
    Serial.print(F("  Readings unstable, spread: ")); Serial.println(spread);
    return false;
  }
  
  Serial.println(F("  Readings OK"));
  return true;
}

void updateHealingLed() {
  if (millis() - lastFlash >= HEALING_FLASH_MS) {
    lastFlash = millis();
    flashLedState = !flashLedState;
    if (flashLedState) {
      setLED(COLOR_HEALING);
    } else {
      setLED(COLOR_OFF);
    }
  }
}


// =============================================================================
// TWO-PULSE FUNCTIONS (r54)
// =============================================================================
void applyFilterFromPulse(unsigned long pulseMs) {
  // Map pulse duration to filter settings
  // 120-139ms = M3/S0
  // 140-159ms = M3/S3
  // 160-179ms = M5/S5
  // 180-199ms = M7/S7
  // 200+ms  = M9/S9 (up to 210ms safe)
  
  if (pulseMs < 140) {
    medianSize = 3; savgolWindow = 0;
  } else if (pulseMs < 160) {
    medianSize = 3; savgolWindow = 3;
  } else if (pulseMs < 180) {
    medianSize = 5; savgolWindow = 5;
  } else if (pulseMs < 200) {
    medianSize = 7; savgolWindow = 7;
  } else {  // 200ms+
    medianSize = 9; savgolWindow = 9;
  }
  
  // Clamp to valid sizes
  if (medianSize > MAX_MEDIAN_SIZE) medianSize = MAX_MEDIAN_SIZE;
  if (savgolWindow > MAX_SAVGOL_WINDOW) savgolWindow = MAX_SAVGOL_WINDOW;
  
  resetMedianFilter();
  resetSavgolFilter();
  
  Serial.print(F("Filter: M")); Serial.print(medianSize);
  Serial.print(F("/S")); Serial.println(savgolWindow);
}

void applyThresholdFromPulse(unsigned long pulseMs) {
  // Map pulse duration to threshold multiplier
  // 100ms = 0.75x, 250ms = 1.0x, 400ms = 2.0x (linear)
  
  // Clamp to range
  if (pulseMs < THRESH_PULSE_MIN_MS) pulseMs = THRESH_PULSE_MIN_MS;
  if (pulseMs > THRESH_PULSE_MAX_MS) pulseMs = THRESH_PULSE_MAX_MS;
  
  // Linear interpolation
  float range = THRESH_PULSE_MAX_MS - THRESH_PULSE_MIN_MS;  // 300ms
  float position = (float)(pulseMs - THRESH_PULSE_MIN_MS) / range;  // 0.0 to 1.0
  thresholdMultiplier = THRESH_MULT_MIN + position * (THRESH_MULT_MAX - THRESH_MULT_MIN);
  
  Serial.print(F("Threshold mult: ")); Serial.println(thresholdMultiplier);
}

void flashModeConfirmation() {
  delay(MODE_FLASH_MS);
}

// =============================================================================
// MEDIAN FILTER
// =============================================================================
long medianFilter(long newVal) {
  medianBuffer[medianIndex] = newVal;
  medianIndex++;
  if (medianIndex >= medianSize) {
    medianIndex = 0;
    medianFilled = true;
  }
  
  if (!medianFilled) {
    return newVal;
  }
  
  long sorted[MAX_MEDIAN_SIZE];
  for (uint8_t i = 0; i < medianSize; i++) {
    sorted[i] = medianBuffer[i];
  }
  
  for (uint8_t i = 0; i < medianSize - 1; i++) {
    for (uint8_t j = 0; j < medianSize - 1 - i; j++) {
      if (sorted[j] > sorted[j + 1]) {
        long t = sorted[j];
        sorted[j] = sorted[j + 1];
        sorted[j + 1] = t;
      }
    }
  }
  
  return sorted[medianSize / 2];
}

void resetMedianFilter() {
  medianIndex = 0;
  medianFilled = false;
  for (uint8_t i = 0; i < MAX_MEDIAN_SIZE; i++) {
    medianBuffer[i] = 0;
  }
}

// =============================================================================
// SAVITZKY-GOLAY FILTER
// =============================================================================
long savgolFilter(long newVal) {
  if (savgolWindow == 0) {
    return newVal;
  }
  
  savgolBuffer[savgolIndex] = newVal;
  savgolIndex++;
  if (savgolIndex >= savgolWindow) {
    savgolIndex = 0;
    savgolFilled = true;
  }
  
  if (!savgolFilled) {
    return newVal;
  }
  
  int64_t sum = 0;
  const int8_t* coeffs;
  uint8_t norm;
  
if (savgolWindow == 9) {
  coeffs = savgolCoeff9;
  norm = savgolNorm9;
} else if (savgolWindow == 7) {
  coeffs = savgolCoeff7;
  norm = savgolNorm7;
} else if (savgolWindow == 5) {
  coeffs = savgolCoeff5;
  norm = savgolNorm5;
} else {
  coeffs = savgolCoeff3;
  norm = savgolNorm3;
}
  
  for (uint8_t i = 0; i < savgolWindow; i++) {
    uint8_t bufIdx = (savgolIndex + i) % savgolWindow;
    sum += (int64_t)savgolBuffer[bufIdx] * coeffs[i];
  }
  
  return (long)(sum / norm);
}

void resetSavgolFilter() {
  savgolIndex = 0;
  savgolFilled = false;
  for (uint8_t i = 0; i < MAX_SAVGOL_WINDOW; i++) {
    savgolBuffer[i] = 0;
  }
}

// =============================================================================
// SENSOR FUNCTIONS
// =============================================================================
bool initSensor() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.setTimeout(100);  // 100ms I2C timeout - prevents hang if amp disconnected

  if (!nau.begin(Wire)) {
    delay(100);
    resetI2C();
    if (!nau.begin(Wire)) return false;
  }

  nau.setLDO(NAU7802_LDO_3V0);
  nau.setGain(NAU7802_GAIN_128);
  nau.setSampleRate(NAU7802_SPS_80);

  uint8_t adc = nau.getRegister(NAU7802_ADC);
  adc |= 0x30;
  nau.setRegister(NAU7802_ADC, adc);

  nau.setBit(NAU7802_PGA_PWR_PGA_CAP_EN, NAU7802_PGA_PWR);
  nau.clearBit(NAU7802_PGA_LDOMODE, NAU7802_PGA);

  return true;
}

bool calibrateSensor() {
  for (int attempt = 0; attempt < MAX_CAL_RETRIES; attempt++) {
    if (nau.calibrateAFE()) {
      delay(50);
      return true;
    }
    Serial.print(F("Cal attempt ")); Serial.print(attempt + 1); 
    Serial.println(F(" failed"));
    delay(100);
    resetI2C();
  }
  return false;
}

bool performTare() {
  Serial.println(F("Taring..."));
  
  if (!calibrateSensor()) {
    return false;
  }
  
  resetMedianFilter();
  resetSavgolFilter();
  
  long sum = 0;
  int validSamples = 0;
  
  for (int i = 0; i < SAMPLES_TO_AVERAGE; i++) {
    unsigned long timeout = millis();
    while (!nau.available()) {
      if (millis() - timeout > 100) break;
      delay(1);
    }
    long reading = nau.getReading();
    if (isValidReading(reading)) {
      sum += reading;
      validSamples++;
    }
    delay(10);
  }
  
  if (validSamples < SAMPLES_TO_AVERAGE / 2) {
    Serial.println(F("Tare failed: too few valid samples"));
    return false;
  }
  
  tareOffset = sum / validSamples;
  holdoffCounter = HOLDOFF_CYCLES;
  weightTriggered = false;
  consecutiveInvalidReadings = 0;
  identicalReadingCount = 0;
  lastRawReading = 0;
  lastValidReading = millis();
  
  Serial.print(F("Tare offset: ")); Serial.println(tareOffset);
  
  return true;
}

void updateHysteresis() {
  positiveRelease = positiveThreshold - (positiveThreshold * HYSTERESIS_PERCENT / 100);
  negativeRelease = negativeThreshold - (negativeThreshold * HYSTERESIS_PERCENT / 100);
}

bool isValidReading(long reading) {
  if (reading <= READING_MIN + READING_MARGIN) return false;
  if (reading >= READING_MAX - READING_MARGIN) return false;
  return true;
}

bool checkSensorConnected() {
  // Quick I2C ping - ~100µs
  Wire.beginTransmission(NAU7802_I2C_ADDR);
  return (Wire.endTransmission() == 0);
}

void resetI2C() {
  Wire.end();
  delay(10);
  
  pinMode(SCL, OUTPUT);
  for (int i = 0; i < 10; i++) {
    digitalWrite(SCL, HIGH); delayMicroseconds(5);
    digitalWrite(SCL, LOW);  delayMicroseconds(5);
  }
  
  Wire.begin();
  Wire.setClock(400000);
  Wire.setTimeout(50);  // Restore timeout after reset
}

void enterFaultState() {
  sensorFault = true;
  currentTrigger = TRIGGER_FAULT;
  digitalWrite(ENDSTOP_PIN, LOW);  // Safe
  setLED(COLOR_FAULT);  // Solid red
  Serial.println(F("FAULT: Endstop LOW for safety"));
}

void updateOverloadLed() {
  if (millis() - lastFlash >= OVERLOAD_FLASH_MS) {
    lastFlash = millis();
    flashLedState = !flashLedState;
    if (flashLedState) {
      setLED(COLOR_OVERLOAD);
    } else {
      setLED(COLOR_OFF);
    }
  }
}

void loadSettings() {
  Settings settings = settingsStorage.read();
  if (settings.initialized) {
    positiveThreshold = settings.positiveThreshold;
    negativeThreshold = settings.negativeThreshold;
    tareOffset = settings.tareOffset;
    if (settings.savedMedianSize >= 1 && settings.savedMedianSize <= MAX_MEDIAN_SIZE) {
      medianSize = settings.savedMedianSize;
    }
    if (settings.savedSavgolWindow <= MAX_SAVGOL_WINDOW) {
      savgolWindow = settings.savedSavgolWindow;
    }
    Serial.println(F("Settings loaded"));
  } else {
    Serial.println(F("Using defaults"));
  }
}

void saveSettings() {
  Settings settings = {
    positiveThreshold,
    negativeThreshold,
    tareOffset,
    medianSize,
    savgolWindow,
    true
  };
  settingsStorage.write(settings);
}

void setLED(uint8_t r, uint8_t g, uint8_t b) {
  pixel.setPixelColor(0, pixel.Color(r, g, b));
  pixel.show();
}

// =============================================================================
// PULSE INTERRUPTS (r54 - two-pulse system)
// =============================================================================
void tareISR() {
  unsigned long t = micros();
  if (t - lastInterruptTime > DEBOUNCE_US) {
    tareStartTime = millis();
    attachInterrupt(digitalPinToInterrupt(TARE_PIN), tareReleaseISR, RISING);
  }
  lastInterruptTime = t;
}

void tareReleaseISR() {
  unsigned long now = millis();
  unsigned long duration = now - tareStartTime;
  
  if (!pulse1Complete) {
    // This is pulse 1
    pulse1Duration = duration;
    pulse1EndTime = now;
    pulse1Complete = true;
  } else if (!pulse2Complete) {
    // This is pulse 2
    pulse2Duration = duration;
    pulse2Complete = true;
  }
  // Ignore additional pulses
  
  tarePending = true;  // Signal main loop to process
  attachInterrupt(digitalPinToInterrupt(TARE_PIN), tareISR, FALLING);
}

// =============================================================================
// SERIAL CONSOLE
// =============================================================================
void checkSerialConsole() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialIndex > 0) {
        serialBuffer[serialIndex] = '\0';
        processCommand(serialBuffer);
        serialIndex = 0;
      }
    } else if (serialIndex < sizeof(serialBuffer) - 1) {
      serialBuffer[serialIndex++] = c;
    }
  }
}

void processCommand(const char* cmd) {
  char buffer[64];
  strncpy(buffer, cmd, sizeof(buffer) - 1);
  buffer[sizeof(buffer) - 1] = '\0';
  
  char* trimmed = buffer;
  while (*trimmed == ' ') trimmed++;
  char* end = trimmed + strlen(trimmed) - 1;
  while (end > trimmed && *end == ' ') *end-- = '\0';
  
  if (strlen(trimmed) == 0) return;
  
  char* space = strchr(trimmed, ' ');
  char* command = trimmed;
  long value = 0;
  
  if (space) {
    *space = '\0';
    value = atol(space + 1);
  }
  
  for (char* p = command; *p; p++) {
    if (*p >= 'A' && *p <= 'Z') *p += 32;
  }
  
  if (strcmp(command, "tare") == 0) {
    if (performTare()) {
      sensorFault = false;
      sensorOverload = false;
      sensorHealing = false;
      lastTareTime = millis();
      setLED(COLOR_READY);
      digitalWrite(ENDSTOP_PIN, HIGH);
      Serial.println(F("OK"));
    } else {
      Serial.println(F("FAILED"));
      lastValidReading = millis();
    }
  }
  else if (strcmp(command, "stream") == 0) {
    streamingEnabled = !streamingEnabled;
    Serial.print(F("Stream: ")); Serial.println(streamingEnabled ? F("ON") : F("OFF"));
  }
  else if (strcmp(command, "debug") == 0) {
    debugModeEnabled = !debugModeEnabled;
    Serial.print(F("Debug: ")); Serial.println(debugModeEnabled ? F("ON") : F("OFF"));
  }
  else if (strcmp(command, "save") == 0) {
    saveSettings();
    Serial.println(F("Saved"));
  }
  else if (strcmp(command, "pos") == 0) {
    if (space && value > 0 && value < OVERLOAD_THRESHOLD_POS) {
      positiveThreshold = value;
      updateHysteresis();
    }
    Serial.print(F("pos=")); Serial.println(positiveThreshold);
  }
  else if (strcmp(command, "neg") == 0) {
    if (space && value > 0 && value < OVERLOAD_THRESHOLD_NEG) {
      negativeThreshold = value;
      updateHysteresis();
    }
    Serial.print(F("neg=")); Serial.println(negativeThreshold);
  }
  else if (strcmp(command, "median") == 0) {
    if (space && value >= 1 && value <= MAX_MEDIAN_SIZE) {
      if (value % 2 == 0) value++;
      if (value > MAX_MEDIAN_SIZE) value = MAX_MEDIAN_SIZE;
      medianSize = (uint8_t)value;
      resetMedianFilter();
      Serial.print(F("Median: ")); Serial.println(medianSize);
    } else if (space) {
      Serial.print(F("Range 1-")); Serial.println(MAX_MEDIAN_SIZE);
    } else {
      Serial.print(F("median=")); Serial.println(medianSize);
    }
  }
  else if (strcmp(command, "savgol") == 0) {
    if (space && value >= 0 && value <= MAX_SAVGOL_WINDOW) {
      if (value > 0 && value % 2 == 0) value++;
      if (value > MAX_SAVGOL_WINDOW) value = MAX_SAVGOL_WINDOW;
      savgolWindow = (uint8_t)value;
      resetSavgolFilter();
      Serial.print(F("Savgol: ")); Serial.println(savgolWindow);
    } else if (space) {
      Serial.print(F("Range 0-")); Serial.println(MAX_SAVGOL_WINDOW);
    } else {
      Serial.print(F("savgol=")); Serial.println(savgolWindow);
    }
  }
  else if (strcmp(command, "status") == 0) {
    long effectivePos = (long)(positiveThreshold * thresholdMultiplier);
    long effectiveNeg = (long)(negativeThreshold * thresholdMultiplier);
    
    Serial.println();
    Serial.println(F("=== STON-PROBE r58 ==="));
    Serial.print(F("State: "));
    if (sensorFault) Serial.println(F("FAULT"));
    else if (sensorHealing) Serial.println(F("HEALING"));
    else if (sensorOverload) Serial.println(F("OVERLOAD"));
    else Serial.println(F("OK"));
    
    Serial.print(F("Endstop: ")); Serial.println(digitalRead(ENDSTOP_PIN) ? F("Ready") : F("TRIGGERED"));
    
    Serial.print(F(" Med(")); Serial.print(medianSize);
    Serial.print(F(") Sav(")); Serial.print(savgolWindow);
    Serial.println(F(")"));
    
    int delaySamples = 0;
    if (medianSize > 0) delaySamples += (medianSize - 1) / 2;
    if (savgolWindow > 0) delaySamples += (savgolWindow - 1) / 2;
    Serial.print(F("Delay: ~")); Serial.print(delaySamples * 12.5 + 12.5, 1); Serial.println(F("ms"));
    
    Serial.print(F("Tare: ")); Serial.println(tareOffset);
    Serial.print(F("Base: pos=")); Serial.print(positiveThreshold);
    Serial.print(F(" neg=")); Serial.println(negativeThreshold);
    Serial.print(F("Mult: ")); Serial.println(thresholdMultiplier, 2);
    Serial.print(F("Effective: pos=")); Serial.print(effectivePos);
    Serial.print(F(" neg=")); Serial.println(effectiveNeg);
    Serial.print(F("Load: ")); Serial.println(lastAdjusted);
    Serial.print(F("Identical count: ")); Serial.println(identicalReadingCount);
    Serial.println();
  }
  else if (strcmp(command, "reset") == 0) {
    Serial.println(F("Resetting..."));
    Serial.flush();
    delay(100);
    NVIC_SystemReset();
  }
  else if (strcmp(command, "help") == 0) {
    Serial.println();
    Serial.println(F("=== STON-PROBE r58 ==="));
    Serial.println(F("tare      Zero sensor"));
    Serial.println(F("stream    Toggle live data"));
    Serial.println(F("debug     Toggle text format"));
    Serial.println(F("status    Show state"));
    Serial.println(F("pos <v>   Set + threshold"));
    Serial.println(F("neg <v>   Set - threshold"));
    Serial.println(F("median <v> Median size (1-9, odd)"));
    Serial.println(F("savgol <v> Savgol window (0=off, 3/5/7/9)"));
    Serial.println(F("save      Save all to flash"));
    Serial.println(F("reset     Reboot"));
    Serial.println();
    long effectivePos = (long)(positiveThreshold * thresholdMultiplier);
    long effectiveNeg = (long)(negativeThreshold * thresholdMultiplier);
    Serial.print(F("Base: pos=")); Serial.print(positiveThreshold);
    Serial.print(F(" neg=")); Serial.println(negativeThreshold);
    Serial.print(F("Mult: ")); Serial.print(thresholdMultiplier, 2);
    Serial.print(F(" -> Eff: pos=")); Serial.print(effectivePos);
    Serial.print(F(" neg=")); Serial.println(effectiveNeg);
  }
  else {
    Serial.print(F("? ")); Serial.println(command);
  }
}
