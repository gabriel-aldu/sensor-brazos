// URM37 V4.0 ultrasonic sensor (DFRobot SEN0001) - PWM trigger mode
// Connection:
//   Vcc (Arduino)   -> Pin 1 VCC (URM V4.0)
//   GND (Arduino)   -> Pin 2 GND (URM V4.0)
//   Pin 3 (Arduino) -> Pin 4 ECHO (URM V4.0)
//   Pin 5 (Arduino) -> Pin 6 COMP/TRIG (URM V4.0)
// Output: one filtered distance per line in cm, or -1.0 when there are no valid
// readings. Set PRINT_DEBUG to 1 to also print the raw reading.
//
// Processing chain, once per reading:
//   raw reading -> range gate -> median of the last 3 valid readings
// The median is the only spike rejection. A missed echo repeats the last median
// for up to HOLD_MS. Speed is left to the PC that reads this output.
#include <Arduino.h>

#ifndef URM37_DIAG

#define PRINT_DEBUG 0

const int URECHO = 3;  // PWM output 0-25000us, every 50us represents 1cm
const int URTRIG = 5;  // PWM trigger pin

// ---- Range gate ----
// Readings outside [MIN, MAX] are not the cube. Set MAX just short of whatever
// is behind the cube (far edge of the belt, opposite rail, wall).
const float MIN_DISTANCE_CM = 5.0;
const float MAX_DISTANCE_CM = 100.0;
// Optional: what the sensor reads with no cube (belt rail / wall). Readings
// within BACKGROUND_BAND_CM of it are treated as background. 0 disables.
const float BACKGROUND_CM = 0.0;
const float BACKGROUND_BAND_CM = 3.0;

// ---- Timing ----
// pulseIn timeout. The URM37 takes tens of ms after the trigger before the echo
// pulse even starts (~13 Hz measured with the original code), so this must cover
// that delay plus the pulse (up to 25000 us). A short timeout (e.g. 10 ms) makes
// every reading time out and the output is always -1.
const unsigned long PULSE_TIMEOUT_US = 30000;
// Minimum time between triggers. The sensor's own response time is the real limit,
// so this only matters if you want to slow things down.
const unsigned long READ_PERIOD_MS = 0;

// Hold the last median this long without a valid reading, then report -1.
const unsigned long HOLD_MS = 150;

// ------------------------------------------------------------------

float readDistanceCm()
{
  digitalWrite(URTRIG, LOW);   // a low pulse on COMP/TRIG triggers a reading
  delayMicroseconds(50);       // UNO R4 toggles too fast without this
  digitalWrite(URTRIG, HIGH);

  unsigned long lowLevelTime = pulseIn(URECHO, LOW, PULSE_TIMEOUT_US);
  if (lowLevelTime == 0)  // timeout: no echo
  {
    return -1.0;
  }
  float d = lowLevelTime / 50.0;  // every 50us low level stands for 1cm
  if (d < MIN_DISTANCE_CM || d > MAX_DISTANCE_CM)
  {
    return -1.0;
  }
  if (BACKGROUND_CM > 0 && fabs(d - BACKGROUND_CM) < BACKGROUND_BAND_CM)
  {
    return -1.0;
  }
  return d;
}

// Median of the last 3 valid readings (fewer right after start).
float medBuf[3];
uint8_t medCount = 0, medIdx = 0;

float median3(float x)
{
  medBuf[medIdx] = x;
  medIdx = (medIdx + 1) % 3;
  if (medCount < 3) medCount++;
  if (medCount == 1) return medBuf[0];
  if (medCount == 2) return (medBuf[0] + medBuf[1]) / 2.0;
  float a = medBuf[0], b = medBuf[1], c = medBuf[2];
  return max(min(a, b), min(max(a, b), c));
}

float lastMedian = -1.0;
unsigned long lastValidMs = 0;

// Returns the distance to output, or -1.0 if there are no recent valid readings.
float processReading(float raw, unsigned long nowMs)
{
  if (raw > 0)
  {
    lastMedian = median3(raw);
    lastValidMs = nowMs;
  }
  else if (lastMedian > 0 && nowMs - lastValidMs > HOLD_MS)
  {
    lastMedian = -1.0;  // lost the cube: start the median from scratch
    medCount = 0;
    medIdx = 0;
  }
  return lastMedian;
}

void setup()
{
  Serial.begin(115200);
  pinMode(URTRIG, OUTPUT);
  digitalWrite(URTRIG, HIGH);
  pinMode(URECHO, INPUT);
  delay(500);
}

unsigned long lastReadMs = 0;

void loop()
{
  unsigned long nowMs = millis();
  if (nowMs - lastReadMs < READ_PERIOD_MS)
  {
    return;
  }
  lastReadMs = nowMs;

  float raw = readDistanceCm();
  float out = processReading(raw, millis());

#if PRINT_DEBUG
  Serial.print(raw, 1);  Serial.print('\t');
  Serial.println(out, 1);
#else
  Serial.println(out, 1);
#endif
}

#endif
