#include <ESP32Servo.h>

const int PAN_PIN  = 13;   // GPIO13
const int TILT_PIN = 12;   // GPIO12
const int JOY_X    = 34;   // GPIO34 (ADC1_CH6)
const int JOY_Y    = 35;   // GPIO35 (ADC1_CH7)
const int JOY_SW   = 14;   // GPIO14 (optional: press to re-centre)

Servo panServo;
Servo tiltServo;

float panAngle  = 90;
float tiltAngle = 90;

const int   DEADZONE   = 300;    // ignore small movement around centre (0-4095 for 12-bit ADC)
const float MAX_STEP   = 2.0;    // max degrees per loop at full deflection
const int   PAN_MIN    = 0,  PAN_MAX  = 180;
const int   TILT_MIN   = 30, TILT_MAX = 150;  // limit to avoid hitting the frame
const bool  INVERT_PAN  = false;
const bool  INVERT_TILT = false;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Pan/Tilt ESP32 starting...");

  pinMode(JOY_SW, INPUT_PULLUP);

  panServo.setPeriodHertz(50);      // standard servo frequency
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 1000, 2000);    // min/max pulse width in microseconds
  tiltServo.attach(TILT_PIN, 1000, 2000);

  panServo.write(panAngle);
  tiltServo.write(tiltAngle);

  Serial.println("Servos initialized");
}

float axisToStep(int raw, bool invert) {
  int v = raw - 2048;                   // centre at 0 (4095/2 = 2047.5)
  if (abs(v) < DEADZONE) return 0;      // inside deadzone
  v = (v > 0) ? v - DEADZONE : v + DEADZONE;
  float step = (v / (float)(2048 - DEADZONE)) * MAX_STEP;
  return invert ? -step : step;
}

void loop() {
  int rawX = analogRead(JOY_X);
  int rawY = analogRead(JOY_Y);

  panAngle  += axisToStep(rawX, INVERT_PAN);
  tiltAngle += axisToStep(rawY, INVERT_TILT);

  panAngle  = constrain(panAngle,  PAN_MIN,  PAN_MAX);
  tiltAngle = constrain(tiltAngle, TILT_MIN, TILT_MAX);

  if (digitalRead(JOY_SW) == LOW) {     // button re-centres
    panAngle = 90;
    tiltAngle = 90;
  }

  panServo.write((int)panAngle);
  tiltServo.write((int)tiltAngle);

  delay(20);                            // ~50 updates per second
}
