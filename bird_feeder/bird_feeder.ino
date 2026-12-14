const unsigned long LORAWAN_INTERVAL_MS = 30UL * 60UL * 1000UL;  // 30 minutes
const unsigned long SERVO_ACTIVATION_COOLDOWN_MS = 30000UL;

// LoRaWAN functions (lorawan.ino)
void lorawanSetup();
bool lorawanIsConnected();
bool lorawanSend(const byte *payload, size_t length);

// Servo functions (servo.ino)
void servoSetup();
void servoMoveSmoothToUs(int targetUs);
void servoMoveSmoothToAngle(int angle);
void servoDispenseFood();

// Thermal camera functions (thermal_camera.ino)
void thermalCameraSetup();
bool thermalCameraLoop();
void thermalCameraCalibrate();
bool thermalCameraIsBirdPresent();
unsigned long thermalCameraGetVisits();

// Ultrasound sensor functions (ultrasound_sensor.ino)
void ultrasoundSetup();
int ultrasoundReadFeedLevelPercent();

unsigned long lastLorawanMs = 0;
unsigned long lastServoActivationMs = 0;
bool servoHasActivated = false;

void handleLorawanSchedule() {
  while (millis() - lastLorawanMs >= LORAWAN_INTERVAL_MS) {
    lastLorawanMs += LORAWAN_INTERVAL_MS;
  }

  Serial.println("Reading sensors and sending LoRaWAN packet");
  int feedLevelPercent = ultrasoundReadFeedLevelPercent();
  uint8_t feedLevelPayload = 0;
  if (feedLevelPercent >= 0) {
    feedLevelPayload = (uint8_t)feedLevelPercent;
    Serial.print("Feed level sent: ");
    Serial.print(feedLevelPayload);
    Serial.println("%");
  } else {
    Serial.println("Feed level unavailable; sending 0%");
  }

  uint16_t visits = (uint16_t)thermalCameraGetVisits();

  // Decoder format: visits = (b[0] << 8) | b[1], feed_level_percent = b[2].
  byte payload[3];
  payload[0] = highByte(visits);
  payload[1] = lowByte(visits);
  payload[2] = feedLevelPayload;

  lorawanSend(payload, sizeof(payload));
}



void setup() {
  Serial.begin(115200);
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 3000)) {
    ;  // Wait briefly for USB Serial on MKR WAN 1310
  }

  Serial.println("Bird feeder starting");
  lorawanSetup();
  servoSetup();
  thermalCameraSetup();
  ultrasoundSetup();

  lastLorawanMs = millis();
  Serial.println("Sending initial LoRaWAN packet after initialization");
  handleLorawanSchedule();
  lastLorawanMs = millis();
}

void loop() {
  if (thermalCameraLoop()) {
    unsigned long now = millis();
    if (!servoHasActivated || now - lastServoActivationMs >= SERVO_ACTIVATION_COOLDOWN_MS) {
      servoDispenseFood();
      lastServoActivationMs = millis();
      servoHasActivated = true;
    } else {
      Serial.println("Servo activation skipped: cooldown active");
    }
  }

  if (millis() - lastLorawanMs >= LORAWAN_INTERVAL_MS) {
    handleLorawanSchedule();
  }
}