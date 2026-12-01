/*
  Fire turret: scan -> detect -> tilt up -> aim nozzle -> spray with sweep -> recheck

  Behaviour summary
  -----------------
  1. Pan servo scans gently back and forth between PAN_MIN and PAN_MAX.
  2. When the flame sensor confirms a flame, the pan stops and pauses.
     (Optional, on by default) it keeps creeping in the same direction until
     the flame drops out, and treats the middle of that zone as the flame
     direction. Without this, the "detected" angle is just the edge of the
     sensor's wide viewing cone, and it differs depending on scan direction.
  3. Tilt servo moves the nozzle up by TILT_UP_AMOUNT degrees (slowly).
  4. Pan servo turns by the nozzle correction, because the nozzle sits about
     7 cm to the LEFT of the flame sensor.
       - By default the correction is FIXED (FIXED_CORRECTION_DEG).
       - If USE_ULTRASONIC_AIM is true and the HC-SR04 gives a believable
         reading, the correction is atan(7 cm / distance) instead.
         NOTE: the HC-SR04 measures the nearest SOLID object in its beam
         (candle holder, can, wall...). It cannot see the flame itself.
  5. Relay turns the pump on for SPRAY_TIME while pan sweeps +/- SPRAY_SWEEP_DEGREES.
  6. Pump off, tilt back to rest, pan back to the flame direction, recheck.
     Repeats up to MAX_SPRAY_ATTEMPTS times, then resumes scanning.

  Every pan/tilt target passes through constrain() against the safe limits
  below. If a target gets clipped, the Serial Monitor prints a WARNING, so a
  "missing" movement is never silent.

  Pins (unchanged): flame D2, red LED D3, green LED D4, tilt D5, pan D6,
  relay D7, TRIG D9, ECHO D10.

  Run src/ServoCalibration first to find your own safe angles.
*/

#include <Servo.h>
#include <math.h>

// ---------- PIN CONNECTIONS (unchanged) ----------
const int FLAME_PIN = 2;
const int RED_LED   = 3;
const int GREEN_LED = 4;
const int TILT_PIN  = 5;
const int PAN_PIN   = 6;
const int RELAY_PIN = 7;
const int TRIG_PIN  = 9;
const int ECHO_PIN  = 10;

// ---------- FLAME SENSOR / RELAY (unchanged) ----------
const int FLAME_ACTIVE = HIGH;   // your testing: no flame reads 0, flame reads 1
const int RELAY_ON  = HIGH;
const int RELAY_OFF = LOW;

// ---------- PAN (servo angles, must be 0-180) ----------
const int PAN_MIN   = 60;        // safe limits you found (grinding beyond these)
const int PAN_MAX   = 120;
const int PAN_START = 90;
const int PAN_STEP  = 2;         // degrees per scan step
const int SCAN_STEP_DELAY = 35;  // ms per degree while scanning
const int AIM_STEP_DELAY  = 30;  // ms per degree while aiming (gentle)

// ---------- TILT (servo angles, must be 0-180) ----------
// Find these with the calibration sketch. Placeholders until then.
const int TILT_MIN  = 60;        // lowest angle that does not bind/grind
const int TILT_MAX  = 120;       // highest angle that does not bind/grind
const int TILT_REST = 90;        // level nozzle
const int TILT_UP_AMOUNT    = 25;  // how far to tilt up (big enough to notice)
const int TILT_UP_DIRECTION = 1;   // +1 if a bigger angle tilts UP, -1 if it tilts DOWN
const int TILT_STEP_DELAY   = 20;  // ms per degree

// ---------- NOZZLE AIMING ----------
// NOZZLE_DIRECTION: +1 if INCREASING the pan angle swings the turret so the
// nozzle moves toward where the sensor is pointing (i.e. turret turns RIGHT,
// viewed from behind, since the nozzle is on the LEFT). Otherwise -1.
const int   NOZZLE_DIRECTION     = 1;
const int   FIXED_CORRECTION_DEG = 20;   // used unless ultrasonic aiming is on & valid
const bool  USE_ULTRASONIC_AIM   = false;
const float NOZZLE_OFFSET_CM     = 7.0;
const float US_MIN_VALID_CM      = 5.0;  // ignore readings outside this window
const float US_MAX_VALID_CM      = 80.0;
const int   MIN_CORRECTION_DEG   = 5;
const int   MAX_CORRECTION_DEG   = 35;

const bool  CENTER_ON_FLAME      = true;
const int   SPRAY_SWEEP_DEGREES  = 8;

// ---------- TIMING ----------
const unsigned long PAUSE_ON_DETECT = 600;
const unsigned long SETTLE_TIME     = 500;
const unsigned long SPRAY_TIME      = 3000;
const unsigned long RECHECK_TIME    = 1000;
const int MAX_SPRAY_ATTEMPTS        = 3;

Servo panServo;
Servo tiltServo;

int currentPan  = PAN_START;
int currentTilt = TILT_REST;
int scanDir     = 1;             // +1 or -1

// ---------- HELPERS ----------

// Move one degree at a time. Clamps to [lo, hi] and warns if clamping changed the target.
int moveServoSmoothly(Servo &servo, int &current, int target, int lo, int hi,
                      int stepDelayMs, const __FlashStringHelper *name, bool warn) {
  int safeTarget = constrain(target, lo, hi);
  if (warn && safeTarget != target) {
    Serial.print(F("WARNING: "));
    Serial.print(name);
    Serial.print(F(" target "));
    Serial.print(target);
    Serial.print(F(" is outside "));
    Serial.print(lo);
    Serial.print(F("-"));
    Serial.print(hi);
    Serial.print(F(", clipped to "));
    Serial.println(safeTarget);
  }
  int step = (safeTarget > current) ? 1 : -1;
  while (current != safeTarget) {
    current += step;
    servo.write(current);
    delay(stepDelayMs);
  }
  servo.write(current);
  return safeTarget;
}

int movePan(int target, int stepDelayMs, bool warn) {
  return moveServoSmoothly(panServo, currentPan, target, PAN_MIN, PAN_MAX,
                           stepDelayMs, F("PAN"), warn);
}

int moveTilt(int target) {
  return moveServoSmoothly(tiltServo, currentTilt, target, TILT_MIN, TILT_MAX,
                           TILT_STEP_DELAY, F("TILT"), true);
}

bool flameDetected() {
  return digitalRead(FLAME_PIN) == FLAME_ACTIVE;
}

bool confirmedFlame() {
  int detections = 0;
  for (int i = 0; i < 5; i++) {
    if (flameDetected()) detections++;
    delay(25);
  }
  return detections >= 4;
}

bool quickFlame() {              // 2 of 3, used while finding the flame edges
  int detections = 0;
  for (int i = 0; i < 3; i++) {
    if (flameDetected()) detections++;
    delay(15);
  }
  return detections >= 2;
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

void setLeds(bool red, bool green) {
  digitalWrite(RED_LED, red ? HIGH : LOW);
  digitalWrite(GREEN_LED, green ? HIGH : LOW);
}

// Keep creeping in the scan direction until the flame drops out, return the middle.
int findFlameCenter() {
  int firstEdge = currentPan;
  int lastSeen  = currentPan;
  int misses    = 0;

  while (misses < 2) {
    int next = currentPan + scanDir * PAN_STEP;
    if (next < PAN_MIN || next > PAN_MAX) {
      Serial.println(F("Note: flame zone reaches the pan limit; real centre may be beyond it"));
      break;
    }
    movePan(next, SCAN_STEP_DELAY, true);
    if (quickFlame()) {
      lastSeen = currentPan;
      misses = 0;
    } else {
      misses++;
    }
  }

  int center = (firstEdge + lastSeen) / 2;
  Serial.print(F("Flame zone "));
  Serial.print(firstEdge);
  Serial.print(F(" to "));
  Serial.print(lastSeen);
  Serial.print(F(" deg -> centre "));
  Serial.println(center);

  movePan(center, AIM_STEP_DELAY, true);
  return center;
}

// Returns the correction in degrees and prints where it came from.
int nozzleCorrection(float distanceCm) {
  Serial.print(F("Ultrasonic: "));
  if (distanceCm < 0) Serial.print(F("no echo"));
  else { Serial.print(distanceCm, 1); Serial.print(F(" cm")); }

  bool valid = distanceCm >= US_MIN_VALID_CM && distanceCm <= US_MAX_VALID_CM;

  if (valid) {
    int suggested = (int)round(atan(NOZZLE_OFFSET_CM / distanceCm) * 180.0 / PI);
    suggested = constrain(suggested, MIN_CORRECTION_DEG, MAX_CORRECTION_DEG);
    Serial.print(F(" (geometry suggests "));
    Serial.print(suggested);
    Serial.print(F(" deg)"));
    if (USE_ULTRASONIC_AIM) {
      Serial.println(F(" -> USING ultrasonic correction"));
      return suggested;
    }
  }

  Serial.print(F(" -> using FIXED correction "));
  Serial.print(FIXED_CORRECTION_DEG);
  Serial.println(F(" deg"));
  return FIXED_CORRECTION_DEG;
}

void sprayCycle(int aimAngle) {
  Serial.println(F("SPRAYING (relay ON)"));
  setLeds(false, true);
  digitalWrite(RELAY_PIN, RELAY_ON);

  unsigned long sprayStart = millis();
  while (millis() - sprayStart < SPRAY_TIME) {
    movePan(aimAngle - SPRAY_SWEEP_DEGREES, AIM_STEP_DELAY, false);
    movePan(aimAngle + SPRAY_SWEEP_DEGREES, AIM_STEP_DELAY, false);
  }

  digitalWrite(RELAY_PIN, RELAY_OFF);
  Serial.println(F("Pump OFF (relay OFF)"));
  movePan(aimAngle, AIM_STEP_DELAY, false);
  setLeds(true, false);
}

void handleFire() {
  Serial.println();
  Serial.print(F("FLAME DETECTED at pan "));
  Serial.println(currentPan);
  setLeds(true, false);
  delay(PAUSE_ON_DETECT);                         // step 2: stop and pause

  int sensorAngle = CENTER_ON_FLAME ? findFlameCenter() : currentPan;

  for (int attempt = 1; attempt <= MAX_SPRAY_ATTEMPTS; attempt++) {
    Serial.print(F("--- Attempt "));
    Serial.println(attempt);

    // Read distance while the sensors face the flame, before anything moves.
    float distanceCm = getDistanceCm();

    // Step 3: tilt up
    int tiltTarget = TILT_REST + TILT_UP_DIRECTION * TILT_UP_AMOUNT;
    int tiltActual = moveTilt(tiltTarget);
    Serial.print(F("Tilt: "));
    Serial.print(TILT_REST);
    Serial.print(F(" -> "));
    Serial.println(tiltActual);
    delay(SETTLE_TIME);

    // Step 4: second pan movement for the nozzle offset
    int correction = nozzleCorrection(distanceCm);
    int aimTarget  = sensorAngle + NOZZLE_DIRECTION * correction;
    int aimActual  = movePan(aimTarget, AIM_STEP_DELAY, true);
    Serial.print(F("Pan: sensor "));
    Serial.print(sensorAngle);
    Serial.print(F(" + "));
    Serial.print(NOZZLE_DIRECTION * correction);
    Serial.print(F(" = wanted "));
    Serial.print(aimTarget);
    Serial.print(F(", actually moved to "));
    Serial.print(aimActual);
    Serial.print(F(" (moved "));
    Serial.print(abs(aimActual - sensorAngle));
    Serial.println(F(" deg)"));
    delay(SETTLE_TIME);

    // Step 5: spray with sweep
    sprayCycle(aimActual);

    // Step 6: back to rest pose and recheck from the sensor's angle
    moveTilt(TILT_REST);
    movePan(sensorAngle, AIM_STEP_DELAY, true);
    delay(RECHECK_TIME);

    if (!confirmedFlame()) {
      Serial.println(F("Flame gone - resuming scan"));
      return;
    }
    Serial.println(F("Flame still there"));
  }

  Serial.println(F("Max attempts reached - resuming scan"));
}

// Refuse to move anything if a constant is outside the servo range or inconsistent.
bool configOk() {
  bool ok = true;
  const int vals[] = { PAN_MIN, PAN_MAX, PAN_START, TILT_MIN, TILT_MAX, TILT_REST };
  for (unsigned i = 0; i < sizeof(vals) / sizeof(vals[0]); i++) {
    if (vals[i] < 0 || vals[i] > 180) {
      Serial.print(F("CONFIG ERROR: angle "));
      Serial.print(vals[i]);
      Serial.println(F(" is outside 0-180. Servo.write() would silently clip it to 0 or 180."));
      ok = false;
    }
  }
  if (PAN_MIN >= PAN_MAX || TILT_MIN >= TILT_MAX) {
    Serial.println(F("CONFIG ERROR: a MIN limit is not below its MAX limit"));
    ok = false;
  }
  if (PAN_START < PAN_MIN || PAN_START > PAN_MAX || TILT_REST < TILT_MIN || TILT_REST > TILT_MAX) {
    Serial.println(F("CONFIG ERROR: PAN_START / TILT_REST must be inside their limits"));
    ok = false;
  }
  int tiltTarget = TILT_REST + TILT_UP_DIRECTION * TILT_UP_AMOUNT;
  if (tiltTarget < TILT_MIN || tiltTarget > TILT_MAX) {
    Serial.print(F("WARNING: tilt-up target "));
    Serial.print(tiltTarget);
    Serial.println(F(" is outside TILT_MIN/TILT_MAX and will be clipped"));
  }
  return ok;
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
  setLeds(true, false);

  // If this banner shows up again mid-run, the Arduino RESET (usually a
  // power dip from the servos).
  Serial.println(F("=== BOOT: fire turret ==="));

  if (!configOk()) {
    Serial.println(F("Servos NOT attached. Fix the constants and re-upload."));
    while (true) {                               // blink red, do nothing else
      digitalWrite(RED_LED, !digitalRead(RED_LED));
      delay(200);
    }
  }

  // Write the start angle BEFORE attach so the servo does not first jump to
  // the library default. (It will still move from wherever it is physically,
  // so centre the turret by hand before powering on.)
  panServo.write(PAN_START);
  tiltServo.write(TILT_REST);
  panServo.attach(PAN_PIN);
  delay(500);
  tiltServo.attach(TILT_PIN);
  delay(500);

  Serial.println(F("Ready: scanning"));
}

void loop() {
  int next = currentPan + scanDir * PAN_STEP;
  if (next > PAN_MAX || next < PAN_MIN) {
    scanDir = -scanDir;
    next = currentPan + scanDir * PAN_STEP;
    Serial.println(scanDir > 0 ? F("Scanning ->") : F("Scanning <-"));
  }
  movePan(next, SCAN_STEP_DELAY, true);

  if (confirmedFlame()) {
    handleFire();
    digitalWrite(RELAY_PIN, RELAY_OFF);          // belt and braces
    setLeds(true, false);
  }
}
