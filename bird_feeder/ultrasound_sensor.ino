/*  
 *  Based on:
 *  https://howtomechatronics.com/tutorials/arduino/ultrasonic-sensor-hc-sr04/ 
 *  
 */

const int ULTRASOUND_TRIG_PIN = 4;
const int ULTRASOUND_ECHO_PIN = 5;

const float FEEDER_FULL_DISTANCE_MM = 55.0f;
const float FEEDER_CAPACITY_MM = 60.0f;
const float FEEDER_EMPTY_DISTANCE_MM =
    FEEDER_FULL_DISTANCE_MM + FEEDER_CAPACITY_MM;

void ultrasoundSetup() {
  pinMode(ULTRASOUND_TRIG_PIN, OUTPUT);
  digitalWrite(ULTRASOUND_TRIG_PIN, LOW);
  pinMode(ULTRASOUND_ECHO_PIN, INPUT);
}

unsigned long ultrasoundReadDurationUs() {
  digitalWrite(ULTRASOUND_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASOUND_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASOUND_TRIG_PIN, LOW);
  return pulseIn(ULTRASOUND_ECHO_PIN, HIGH, 30000);
}

float ultrasoundReadDistanceCm() {
  unsigned long duration = ultrasoundReadDurationUs();
  if (duration == 0) {
    Serial.println("Ultrasound: timeout");
    return -1.0f;
  }

  float distance = 34400.0f * duration / 2000000.0f;
  Serial.print("Ultrasound: ");
  Serial.print(duration);
  Serial.print(" us   ");
  Serial.print(distance);
  Serial.println(" cm");
  return distance;
}

int ultrasoundReadFeedLevelPercent() {
  float distanceCm = ultrasoundReadDistanceCm();
  if (distanceCm <= 0.0f) {
    return -1;
  }

  float distanceMm = distanceCm * 10.0f;
  float feedDepthMm = FEEDER_EMPTY_DISTANCE_MM - distanceMm;
  if (feedDepthMm < 0.0f) {
    feedDepthMm = 0.0f;
  } else if (feedDepthMm > FEEDER_CAPACITY_MM) {
    feedDepthMm = FEEDER_CAPACITY_MM;
  }

  return (int)(feedDepthMm * 100.0f / FEEDER_CAPACITY_MM + 0.5f);
}