/*
  Turret bench-test / calibration sketch
  -------------------------------------
  Open Serial Monitor at 9600 baud, line ending "Newline", then type:

    p95    move PAN slowly to 95 deg
    t100   move TILT slowly to 100 deg
    d      detach both servos (they go limp - use if something binds)
    a      re-attach both servos at their last angle
    f      print the flame sensor reading for 3 s
    u      print 5 ultrasonic distance readings
    r      relay ON for 2 s, then OFF (do this with pump batteries REMOVED first)
    ?      show current angles

  Servos move 1 degree every 30 ms, and angles are always kept within 0-180.
  Move in small steps (2-5 deg) when you get near an end, and stop at the
  first sign of grinding, buzzing, straining or anything touching.

  Pins match FireTurret.ino.
*/

#include <Servo.h>

const int FLAME_PIN = 2;
const int RED_LED   = 3;
const int GREEN_LED = 4;
const int TILT_PIN  = 5;
const int PAN_PIN   = 6;
const int RELAY_PIN = 7;
const int TRIG_PIN  = 9;
const int ECHO_PIN  = 10;

const int RELAY_ON  = HIGH;
const int RELAY_OFF = LOW;
const int STEP_DELAY = 30;

Servo panServo;
Servo tiltServo;
int panAngle  = 90;
int tiltAngle = 90;

void moveSlow(Servo &s, int &current, int target) {
  target = constrain(target, 0, 180);
  int step = (target > current) ? 1 : -1;
  while (current != target) {
    current += step;
    s.write(current);
    delay(STEP_DELAY);
  }
  s.write(current);
}

void attachBoth() {
  panServo.write(panAngle);       // set position before attach to avoid a jump
  tiltServo.write(tiltAngle);
  panServo.attach(PAN_PIN);
  delay(300);
  tiltServo.attach(TILT_PIN);
}

void showAngles() {
  Serial.print(F("PAN = "));
  Serial.print(panAngle);
  Serial.print(F("   TILT = "));
  Serial.println(tiltAngle);
}

float getDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) return -1;
  return duration * 0.0343 / 2.0;
}

void setup() {
  Serial.begin(9600);
  pinMode(FLAME_PIN, INPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);

  Serial.println(F("=== BOOT: calibration ==="));
  attachBoth();
  showAngles();
  Serial.println(F("Commands: p<angle> t<angle> d a f u r ?"));
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();

  switch (c) {
    case 'p': case 'P': {
      int a = Serial.parseInt();
      moveSlow(panServo, panAngle, a);
      showAngles();
      break;
    }
    case 't': case 'T': {
      int a = Serial.parseInt();
      moveSlow(tiltServo, tiltAngle, a);
      showAngles();
      break;
    }
    case 'd':
      panServo.detach();
      tiltServo.detach();
      Serial.println(F("Servos detached (limp)"));
      break;
    case 'a':
      attachBoth();
      Serial.println(F("Servos attached"));
      showAngles();
      break;
    case 'f': {
      unsigned long start = millis();
      while (millis() - start < 3000) {
        Serial.print(F("Flame pin D2 = "));
        Serial.println(digitalRead(FLAME_PIN));
        delay(200);
      }
      break;
    }
    case 'u':
      for (int i = 0; i < 5; i++) {
        float d = getDistanceCm();
        Serial.print(F("Distance: "));
        if (d < 0) Serial.println(F("no echo"));
        else { Serial.print(d, 1); Serial.println(F(" cm")); }
        delay(100);
      }
      break;
    case 'r':
      Serial.println(F("Relay ON (2 s)"));
      digitalWrite(GREEN_LED, HIGH);
      digitalWrite(RELAY_PIN, RELAY_ON);
      delay(2000);
      digitalWrite(RELAY_PIN, RELAY_OFF);
      digitalWrite(GREEN_LED, LOW);
      Serial.println(F("Relay OFF"));
      break;
    case '?':
      showAngles();
      break;
    default:
      break;                       // ignore newlines and stray characters
  }
}
