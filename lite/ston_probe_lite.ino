// STON-PROBE LITE
// QT Py SAMD21 + NAU7802

#include <Wire.h>
#include <SparkFun_Qwiic_Scale_NAU7802_Arduino_Library.h>
#include <Adafruit_NeoPixel.h>

// =============================================================================
// CUSTOMER TUNING - Adjust these values to match your setup
// =============================================================================

// THRESHOLDS (raw ADC counts)
// Lower = more sensitive, Higher = less sensitive
// Start with defaults, run a print, adjust if false triggers or missed touches
#define THRESH_POS   30000   // Compression (nozzle pushing down)
#define THRESH_NEG   15000   // Tension (nozzle pulling up)

// FILTERS (samples)
// Higher = smoother but slower response
// 3 = fast (~25ms delay), 5 = medium (~40ms), 7 = slow (~55ms)
#define MEDIAN_SIZE  3       // Noise rejection (1, 3, 5, 7, or 9 - must be odd)
#define SAVGOL_SIZE  3       // Smoothing (1, 3, 5, 7, or 9 - must be odd)

// STUCK DETECTION
// If sensor returns identical value this many times, reset
#define STUCK_MAX    10      // 10 readings @ 80Hz = ~125ms

// =============================================================================
// END OF CUSTOMER TUNING - Don't change below unless you know what you're doing
// =============================================================================

#define ENDSTOP_PIN  A6
#define TARE_PIN     A7

NAU7802 nau;
Adafruit_NeoPixel led(1, PIN_NEOPIXEL, NEO_GRB);

long offset = 0, lastRaw = 0;
long med[9], sav[9];
uint8_t mi = 0, si = 0, stuckCnt = 0, zeroCnt = 0;
bool mFill = false, sFill = false, trig = false;

long median(long arr[], uint8_t n) {
  long tmp[9];
  for (uint8_t i = 0; i < n; i++) tmp[i] = arr[i];
  for (uint8_t i = 0; i < n - 1; i++)
    for (uint8_t j = i + 1; j < n; j++)
      if (tmp[i] > tmp[j]) { long t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t; }
  return tmp[n / 2];
}

long average(long arr[], uint8_t n) {
  long sum = 0;
  for (uint8_t i = 0; i < n; i++) sum += arr[i];
  return sum / n;
}

void tare() {
  led.setPixelColor(0, 0xFFFFFF); led.show();
  nau.calibrateAFE();
  delay(50);
  long sum = 0;
  for (int i = 0; i < 5; i++) { while (!nau.available()); sum += nau.getReading(); }
  offset = sum / 5;
  mi = si = stuckCnt = zeroCnt = 0;
  lastRaw = 0; mFill = sFill = false;
  led.setPixelColor(0, 0x002800); led.show();
}

void setup() {
  pinMode(ENDSTOP_PIN, OUTPUT);
  digitalWrite(ENDSTOP_PIN, LOW);
  pinMode(TARE_PIN, INPUT_PULLUP);
  led.begin(); led.setBrightness(30);
  led.setPixelColor(0, 0x640000); led.show();
  Wire.begin();
  while (!nau.begin()) delay(100);
  nau.setGain(NAU7802_GAIN_128);
  nau.setSampleRate(NAU7802_SPS_80);
  delay(2000);
  tare();
  digitalWrite(ENDSTOP_PIN, HIGH);
}

void loop() {
  if (digitalRead(TARE_PIN) == LOW) { tare(); digitalWrite(ENDSTOP_PIN, HIGH); trig = false; while (!digitalRead(TARE_PIN)); }
  if (!nau.available()) return;

  long raw = nau.getReading();

  // Stuck detection
  if (raw == lastRaw) { if (++stuckCnt >= STUCK_MAX) NVIC_SystemReset(); }
  else { stuckCnt = 0; lastRaw = raw; }

  // Zero bug detection
  if (raw == 0) { if (++zeroCnt >= 3) NVIC_SystemReset(); }
  else zeroCnt = 0;

  // Median filter
  med[mi] = raw; mi = (mi + 1) % MEDIAN_SIZE;
  if (mi == 0) mFill = true;
  long m = mFill ? median(med, MEDIAN_SIZE) : raw;

  // Savgol filter (simplified to average)
  sav[si] = m; si = (si + 1) % SAVGOL_SIZE;
  if (si == 0) sFill = true;
  long v = sFill ? average(sav, SAVGOL_SIZE) : m;

  long val = v - offset;

  // Trigger with 10% hysteresis
  if (!trig && (val > THRESH_POS || val < -THRESH_NEG)) trig = true;
  if (trig && val < THRESH_POS * 0.9 && val > -THRESH_NEG * 0.9) trig = false;

  digitalWrite(ENDSTOP_PIN, trig ? LOW : HIGH);
  led.setPixelColor(0, trig ? 0x0000FF : 0x002800); led.show();
}
