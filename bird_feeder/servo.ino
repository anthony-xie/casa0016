#include <Servo.h>

const int SERVO_PIN = 3;  // SM-S2309S signal pin (3.3V logic)

// Adjust if your servo's true mechanical pulse span differs from 544-2400 us
const int SERVO_MIN_US = 544;
const int SERVO_MAX_US = 2400;

const int SERVO_STEP_DELAY_MS = 20;    // Pause between small steps for smooth motion
const int SERVO_CLOSED_ANGLE  = 90;    // Resting/closed flap angle
const int SERVO_OPEN_ANGLE    = 45;    // Opens 45 degrees from closed (90 -> 45 deg)
const unsigned long SERVO_DISPENSE_MS = 500;  // Hold open for 0.5 seconds

Servo flapServo;

int servoCurrentUs = 1472;

int servoAngleToUs(int angle) {
  angle = constrain(angle, 0, 180);
  return map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
}

void servoMoveSmoothToUs(int targetUs) {
  targetUs = constrain(targetUs, SERVO_MIN_US, SERVO_MAX_US);
  int step = (targetUs >= servoCurrentUs) ? 10 : -10;

  while (servoCurrentUs != targetUs) {
    if (abs(targetUs - servoCurrentUs) < 10) {
      servoCurrentUs = targetUs;
    } else {
      servoCurrentUs += step;
    }
    flapServo.writeMicroseconds(servoCurrentUs);
    delay(SERVO_STEP_DELAY_MS);
  }
}

void servoMoveSmoothToAngle(int angle) {
  servoMoveSmoothToUs(servoAngleToUs(angle));
}

void servoDispenseFood() {
  Serial.println("Servo: Opening 45 degrees for 0.5 seconds to dispense food");
  servoMoveSmoothToAngle(SERVO_OPEN_ANGLE);
  delay(SERVO_DISPENSE_MS);
  servoMoveSmoothToAngle(SERVO_CLOSED_ANGLE);
}

void servoSetup() {
  servoCurrentUs = servoAngleToUs(SERVO_CLOSED_ANGLE);
  flapServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  flapServo.writeMicroseconds(servoCurrentUs);
}