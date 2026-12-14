#include <Wire.h>
#include <Adafruit_MLX90640.h>

Adafruit_MLX90640 mlx;

const int THERMAL_WIDTH  = 32;
const int THERMAL_HEIGHT = 24;
const int THERMAL_PIXELS = THERMAL_WIDTH * THERMAL_HEIGHT;

const int THERMAL_WARMUP_FRAMES = 2;  // Discard initial frames after startup

float thermalFrame[THERMAL_PIXELS];    // current frame (overwritten with diff during processing)
float thermalBg[THERMAL_PIXELS];       // calibrated empty-tray spatial background
float thermalScratch[THERMAL_PIXELS];  // scratch buffer for frame median offset
uint8_t thermalMask[THERMAL_PIXELS];   // 0=bg, 1=unvisited hot, 2=visited
int16_t thermalQueue[THERMAL_PIXELS];  // iterative BFS queue for connected-component blob sizing

const float THERMAL_DELTA               = 2.0f;    // °C above compensated bg for blob pixels
const float THERMAL_PEAK_DELTA          = 2.5f;    // minimum peak °C inside blob to trigger
const int   THERMAL_MIN_PIXELS          = 50;      // minimum contiguous blob pixels
const int   THERMAL_MAX_PIXELS          = 200;     // maximum contiguous blob pixels
const int   THERMAL_ON_FRAMES           = 3;       // consecutive frames in blob range to trigger
const int   THERMAL_OFF_FRAMES          = 6;       // consecutive frames similar to bg (or oversized) to clear
const float THERMAL_ALPHA               = 0.02f;   // slow spatial bg adaptation when idle
const unsigned long THERMAL_COOLDOWN_MS = 3000;    // bench test cooldown (raise to 30000+ outdoors)
const unsigned long THERMAL_STUCK_MS    = 120000;  // re-evaluate if present continuously this long
const unsigned long THERMAL_MAX_VISITS  = 65535UL; // maximum number before uint16_t overflow

bool thermalCameraReady = false;
bool thermalBgValid = false;
bool thermalPresent = false;
bool thermalRearmRequired = false;
int thermalOnRun = 0;
int thermalOffRun = 0;
int thermalOversizedRun = 0;

unsigned long thermalVisits = 0;
unsigned long thermalLastLeave = 0;
unsigned long thermalPresentSince = 0;
bool thermalEverLeft = false;

bool thermalReadFrame() {
  return mlx.getFrame(thermalFrame) == 0;
}

float thermalMedian(float *arr, int n) {
  int left = 0;
  int right = n - 1;
  int target = n / 2;

  while (left < right) {
    float pivot = arr[(left + right) / 2];
    int i = left;
    int j = right;
    while (i <= j) {
      while (arr[i] < pivot) i++;
      while (arr[j] > pivot) j--;
      if (i <= j) {
        float tmp = arr[i];
        arr[i] = arr[j];
        arr[j] = tmp;
        i++;
        j--;
      }
    }
    if (j < target) left = i;
    if (i > target) right = j;
  }
  return arr[target];
}

void thermalCameraCalibrate() {
  if (!thermalCameraReady) {
    return;
  }

  Serial.println("Learning the empty tray - keep it clear...");
  for (int i = 0; i < THERMAL_PIXELS; i++) {
    thermalBg[i] = 0.0f;
  }

  int good = 0;
  int attempts = 0;
  while (good < 10 && attempts < 40) {
    attempts++;
    if (!thermalReadFrame()) {
      delay(20);
      continue;
    }
    good++;
    if (good <= 2) {
      continue;  // discard first 2 frames
    }
    for (int i = 0; i < THERMAL_PIXELS; i++) {
      thermalBg[i] += thermalFrame[i] / 8.0f;
    }
  }

  if (good >= 10) {
    thermalBgValid = true;
    Serial.println("Ready.");
  } else {
    thermalBgValid = false;
    Serial.println("Calibration timed out; falling back to frame-local baseline.");
  }
}

void thermalOnDetectionTrigger() {
  Serial.println(">>> WARM OBJECT DETECTED");
}

bool thermalCameraIsBirdPresent() {
  return thermalPresent;
}

unsigned long thermalCameraGetVisits() {
  return thermalVisits;
}

void thermalCameraSetup() {
  Wire.begin();
  Wire.setClock(400000);

  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    Serial.println("MLX90640 initialization failed at 400 kHz; retrying at 100 kHz...");
    Wire.setClock(100000);
    if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
      Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
      uint8_t i2cError = Wire.endTransmission();
      Serial.print("MLX90640 initialization failed at 100 kHz; I2C address 0x33: ");
      if (i2cError == 0) {
        Serial.println("ACK (device responds). Sensor initialization or EEPROM communication failed.");
      } else {
        Serial.print("no ACK (Wire error ");
        Serial.print((int)i2cError);
        Serial.println("). Check SDA/SCL, sensor power, and GND.");
      }
      thermalCameraReady = false;
      return;
    }
    Serial.println("MLX90640 initialized at 100 kHz.");
  }

  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_2_HZ);
  thermalCameraReady = true;

  // Discard initial warm-up frames
  int discarded = 0;
  int attempts = 0;
  while (discarded < THERMAL_WARMUP_FRAMES && attempts < 20) {
    attempts++;
    if (thermalReadFrame()) {
      discarded++;
    } else {
      delay(20);
    }
  }

  thermalCameraCalibrate();
}

bool thermalCameraLoop() {
  static unsigned long lastReadErrorMs = 0;
  if (!thermalCameraReady) {
    if (millis() - lastReadErrorMs >= 2000) {
      Serial.println("Thermal camera is not initialized");
      lastReadErrorMs = millis();
    } 
    return false;
  }
  if (!thermalReadFrame()) {
    if (millis() - lastReadErrorMs >= 2000) {
      Serial.println("MLX90640 frame read failed");
      lastReadErrorMs = millis();
    }
    return false;
  }

  int validCount = 0;
  for (int i = 0; i < THERMAL_PIXELS; i++) {
    float t = thermalFrame[i];
    if (isnan(t)) {
      thermalFrame[i] = NAN;
      continue;
    }
    float d = thermalBgValid ? (t - thermalBg[i]) : t;
    thermalFrame[i] = d;
    thermalScratch[validCount++] = d;
  }
  if (validCount == 0) {
    return false;
  }

  // Subtract the frame's median offset to cancel ambient heating/cooling drift
  float ambientOffset = thermalMedian(thermalScratch, validCount);

  for (int i = 0; i < THERMAL_PIXELS; i++) {
    float d = thermalFrame[i];
    if (!isnan(d) && (d - ambientOffset) > THERMAL_DELTA) {
      thermalMask[i] = 1;
    } else {
      thermalMask[i] = 0;
    }
  }

  // Find the largest 4-connected warm blob
  int largestBlob = 0;
  float largestBlobPeak = 0.0f;
  for (int i = 0; i < THERMAL_PIXELS; i++) {
    if (thermalMask[i] != 1) {
      continue;
    }

    int head = 0;
    int tail = 0;
    thermalMask[i] = 2;
    thermalQueue[tail++] = i;
    float blobPeak = 0.0f;

    while (head < tail) {
      int idx = thermalQueue[head++];
      float delta = thermalFrame[idx] - ambientOffset;
      if (delta > blobPeak) {
        blobPeak = delta;
      }

      int r = idx / THERMAL_WIDTH;
      int c = idx % THERMAL_WIDTH;
      if (r > 0 && thermalMask[idx - THERMAL_WIDTH] == 1) {
        thermalMask[idx - THERMAL_WIDTH] = 2;
        thermalQueue[tail++] = idx - THERMAL_WIDTH;
      }
      if (r + 1 < THERMAL_HEIGHT && thermalMask[idx + THERMAL_WIDTH] == 1) {
        thermalMask[idx + THERMAL_WIDTH] = 2;
        thermalQueue[tail++] = idx + THERMAL_WIDTH;
      }
      if (c > 0 && thermalMask[idx - 1] == 1) {
        thermalMask[idx - 1] = 2;
        thermalQueue[tail++] = idx - 1;
      }
      if (c + 1 < THERMAL_WIDTH && thermalMask[idx + 1] == 1) {
        thermalMask[idx + 1] = 2;
        thermalQueue[tail++] = idx + 1;
      }
    }

    if (tail > largestBlob) {
      largestBlob = tail;
      largestBlobPeak = blobPeak;
    }
  }

  bool inBlobRange = (largestBlob >= THERMAL_MIN_PIXELS &&
                      largestBlob <= THERMAL_MAX_PIXELS &&
                      largestBlobPeak >= THERMAL_PEAK_DELTA);
  bool similarToBg = (largestBlob < THERMAL_MIN_PIXELS);
  bool oversized   = (largestBlob > THERMAL_MAX_PIXELS);

  if (thermalBgValid && !thermalPresent && similarToBg) {
    for (int i = 0; i < THERMAL_PIXELS; i++) {
      float d = thermalFrame[i];
      if (!isnan(d) && thermalMask[i] == 0) {
        thermalBg[i] += THERMAL_ALPHA * (d - ambientOffset);
      }
    }
  }

  thermalOnRun        = inBlobRange ? thermalOnRun + 1 : 0;
  thermalOffRun       = similarToBg ? thermalOffRun + 1 : 0;
  thermalOversizedRun = oversized   ? thermalOversizedRun + 1 : 0;

  bool newVisitTriggered = false;
  if (!thermalPresent && !thermalRearmRequired && thermalOnRun >= THERMAL_ON_FRAMES) {
    thermalPresent = true;
    thermalPresentSince = millis();
    if (!thermalEverLeft || (millis() - thermalLastLeave > THERMAL_COOLDOWN_MS)) {
      if (thermalVisits < THERMAL_MAX_VISITS) {
        thermalVisits++;
      }
      thermalOnDetectionTrigger();
      newVisitTriggered = true;
    }
  }

  if (thermalOffRun >= THERMAL_OFF_FRAMES) {
    if (thermalPresent || thermalRearmRequired) {
      thermalPresent = false;
      thermalEverLeft = true;
      thermalLastLeave = millis();
    }
    thermalRearmRequired = false;
  }

  if (thermalOversizedRun >= THERMAL_OFF_FRAMES) {
    thermalPresent = false;
    thermalRearmRequired = true;
    thermalOnRun = 0;
  }

  if (thermalPresent && (millis() - thermalPresentSince > THERMAL_STUCK_MS)) {
    thermalPresent = false;
    thermalRearmRequired = true;
    thermalOnRun = 0;
    thermalOffRun = 0;
  }

  Serial.print("blob=");
  Serial.print(largestBlob);
  Serial.print(" px, peak delta=");
  Serial.print(largestBlobPeak, 1);
  Serial.print(" C, in range=");
  Serial.print(inBlobRange ? "yes" : "no");
  Serial.print(", bird=");
  Serial.print(thermalPresent ? "YES" : "no");
  Serial.print(", visits=");
  Serial.println(thermalVisits);

  return newVisitTriggered;
}