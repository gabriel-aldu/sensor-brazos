#include "Adafruit_VL53L0X.h"

Adafruit_VL53L0X lox = Adafruit_VL53L0X();

// ---- Timing ----
const unsigned long SAMPLE_INTERVAL_MS = 100;   // how often to read the sensor
const unsigned long PRINT_INTERVAL_MS  = 1000;  // how often to print
unsigned long lastSampleMs = 0;
unsigned long lastPrintMs  = 0;

// ---- Median filter (window 3) ----
const uint8_t MEDIAN_WINDOW = 3;
uint16_t medianBuf[MEDIAN_WINDOW];
uint8_t medianIdx = 0;
uint8_t medianCount = 0;

uint16_t medianFilter(uint16_t x) {
  medianBuf[medianIdx] = x;
  medianIdx = (medianIdx + 1) % MEDIAN_WINDOW;
  if (medianCount < MEDIAN_WINDOW) medianCount++;

  // Copy and sort the valid samples (insertion sort, tiny window)
  uint16_t s[MEDIAN_WINDOW];
  for (uint8_t i = 0; i < medianCount; i++) {
    uint16_t v = medianBuf[i];
    int8_t j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  return s[medianCount / 2];
}

// ---- Moving average filter (window 5) ----
const uint8_t MA_WINDOW = 5;
uint16_t maBuf[MA_WINDOW];
uint8_t maIdx = 0;
uint8_t maCount = 0;
uint32_t maSum = 0;

float movingAverage(uint16_t x) {
  if (maCount == MA_WINDOW) {
    maSum -= maBuf[maIdx];   // drop oldest sample
  } else {
    maCount++;
  }
  maBuf[maIdx] = x;
  maSum += x;
  maIdx = (maIdx + 1) % MA_WINDOW;
  return (float)maSum / maCount;
}

// ---- Latest values ----
uint16_t rawMm = 0;
uint16_t medianMm = 0;
float filteredMm = 0;
bool inRange = false;
bool haveData = false;

void setup() {
  Serial.begin(115200);

  // wait until serial port opens for native USB devices
  while (! Serial) {
    delay(1);
  }

  Serial.println("Adafruit VL53L0X test");
  if (!lox.begin()) {
    Serial.println(F("Failed to boot VL53L0X"));
    while(1);
  }
  Serial.println(F("VL53L0X ranging: median(3) -> moving average(5)\n"));
}

void loop() {
  unsigned long now = millis();

  // Sample the sensor and update filters
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;

    VL53L0X_RangingMeasurementData_t measure;
    lox.rangingTest(&measure, false); // pass in 'true' to get debug data printout!

    inRange = (measure.RangeStatus != 4);  // phase failures have incorrect data
    if (inRange) {
      rawMm = measure.RangeMilliMeter;
      medianMm = medianFilter(rawMm);
      filteredMm = movingAverage(medianMm);
      haveData = true;
    }
  }

  // Print once per second
  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;

    if (!inRange) {
      Serial.println("out of range");
    } else if (haveData) {
      Serial.print("Raw (mm): ");      Serial.print(rawMm);
      Serial.print("\tMedian (mm): "); Serial.print(medianMm);
      Serial.print("\tFiltered (mm): "); Serial.println(filteredMm, 1);
    }
  }
}
