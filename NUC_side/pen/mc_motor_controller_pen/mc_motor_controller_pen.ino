// mc_motor_controller_pen.ino  -- 2026-12-08, uploaded to the robot Arduino (owner). PEN_DOWN 7 deg, PEN_UP 30 deg measured. Base: mc_motor_controller.ino (NUC ~/tbh_mc/firmware).
// Change against the base: pen servo on D6. Motor code (allocate, manual mode, kill, L,R parsing) is unchanged.
//
// Serial line from the NUC (arduino_bridge):  "L,R\n"   (old bridge)  or  "L,R,P\n"  (new bridge, P = 0 up / 1 down)
//   - L and R are parsed exactly as before (first comma, toInt stops at the second comma).
//   - The old firmware also accepts "L,R,P" (toInt("1388,1") = 1388), so bridge and firmware can be updated separately.
// Pen safety: pen UP at power-on, when CH6 kill is active, in MANUAL mode, when a line has no P field,
//             and when no line arrived for PEN_TIMEOUT_MS (Simulink stopped / bridge dead / USB lost).
#include <Servo.h>

// --- Pin definitions ---
const int PIN_STEER    = 2;   // CH1: steering (left/right)
const int PIN_THROTTLE = 3;   // CH3: throttle (forward/reverse)
const int PIN_MODE     = 4;   // CH5: manual/auto mode switch
const int PIN_KILL     = 5;   // CH6: kill switch (emergency stop)
const int PIN_PEN      = 6;   // [pen] pen lift servo signal (servo powered from its own 5-6 V supply, common GND)
const int PIN_MOTOR_L  = 9;
const int PIN_MOTOR_R  = 10;

Servo motorL;
Servo motorR;
Servo penServo;               // [pen]

// --- General constants ---
const int PWM_NEUTRAL = 1500;
const int DEADBAND    = 40;   // RC stick deadband around neutral [us]

// --- [pen] constants: angles MEASURED on the mount with pen_servo_calib.ino (D6) ---
// Owner test 2026-12-07 (stand-alone sketch, write(90)): the pen ends DOWN at 90 deg.
// PEN_UP_DEG: direction and value unknown -> measure, enter it, then set PEN_ANGLES_MEASURED to 1.
#ifndef PEN_ANGLES_MEASURED
#define PEN_ANGLES_MEASURED 1
#endif
#if !PEN_ANGLES_MEASURED
#error "Measure PEN_UP_DEG / PEN_DOWN_DEG with pen_servo_calib.ino, enter them below, then set PEN_ANGLES_MEASURED to 1"
#endif
const int PEN_DOWN_DEG        = 7;    // MEASURED
const int PEN_UP_DEG          = 30;    //  MEASURED
const unsigned long PEN_TIMEOUT_MS = 500;  // no serial line for this long -> pen up
int penDeg = PEN_UP_DEG;
unsigned long lastLineMs = 0;

// --- [v2] Allocation constants: keep identical to Simulink calc_pwm_v2 ---
const float ALLOC_P       = 400.0;  // amplitude around neutral -> 1100 ~ 1900
const float ALLOC_DB      = 47.0;   // per-track deadband compensation [count] = Simulink db_throttle
const float ALLOC_EPS     = 20.0;   // width of the compensation sign-switch ramp [count] (fixed, same as Simulink)
const float ALLOC_TURNCAP = 1.0;    // max share of amplitude given to turning (0~1) = Simulink turn_cap
const float THROTTLE_SIGN = 1.0;    // = Simulink throttle_sign
const float STEER_SIGN    = 1.0;    // = Simulink steer_sign
// RC stick direction only (not in Simulink): -1 -> stick right = clockwise turn (same feel as the old manual mode)
const float STICK_STEER_DIR = -1.0;

// [v2] Same computation as calc_pwm_v2, line by line. V, W in -0.5 ~ 0.5
void allocate(float V, float W, int &leftPwm, int &rightPwm) {
  float db = constrain(ALLOC_DB, 0.0, 200.0);
  float Pe = ALLOC_P - db;                    // amplitude left after reserving room for compensation

  // 1. Normalize to [-1, 1] and convert to counts
  float v = constrain(V / 0.5, -1.0, 1.0);
  float w = constrain(W / 0.5, -1.0, 1.0);
  float T = THROTTLE_SIGN * v * Pe;
  float S = STEER_SIGN    * w * Pe;

  // 2. Turn priority: steering takes its share first, throttle gets what is left
  S = constrain(S, -ALLOC_TURNCAP * Pe, ALLOC_TURNCAP * Pe);
  float Tlim = Pe - fabs(S);
  T = constrain(T, -Tlim, Tlim);

  // 3. Skid-steer mixing (W > 0 -> right track faster -> CCW turn)
  float L = T - S;
  float R = T + S;

  // 4. Per-track deadband compensation with a linear ramp (continuous through zero)
  L += db * constrain(L / ALLOC_EPS, -1.0, 1.0);
  R += db * constrain(R / ALLOC_EPS, -1.0, 1.0);

  // 5. Invert the right motor (mounted mirrored) and limit the output
  leftPwm  = constrain((int)(PWM_NEUTRAL + L), 1100, 1900);
  rightPwm = constrain((int)(PWM_NEUTRAL - R), 1100, 1900);
}

// [pen] write only on change (no jitter from repeated writes)
void setPen(int deg) {
  if (deg != penDeg) {
    penDeg = deg;
    penServo.write(penDeg);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_STEER, INPUT);
  pinMode(PIN_THROTTLE, INPUT);
  pinMode(PIN_MODE, INPUT);
  pinMode(PIN_KILL, INPUT);
  motorL.attach(PIN_MOTOR_L, 1000, 2000);
  motorR.attach(PIN_MOTOR_R, 1000, 2000);
  stopMotors();                               // arm the ESCs at neutral
  penServo.write(PEN_UP_DEG);                 // [pen] set before attach -> first pulse is already "up"
  penServo.attach(PIN_PEN);
}

void loop() {
  // [pen] watchdog: no serial line recently -> pen up (all modes)
  if (millis() - lastLineMs > PEN_TIMEOUT_MS) setPen(PEN_UP_DEG);

  // 1. Kill switch check (highest priority)
  int killPwm = pulseIn(PIN_KILL, HIGH, 30000);
  // Stop when the switch is fully down (< 1400) or the RC signal is lost (0)
  if (killPwm < 1400 || killPwm == 0) {
    stopMotors();
    setPen(PEN_UP_DEG);                       // [pen]
    return;                                   // skip everything below
  }

  // 2. Mode check
  int modePwm = pulseIn(PIN_MODE, HIGH, 30000);

  // [Manual mode] switch up (> 1500)
  if (modePwm > 1500) {
    setPen(PEN_UP_DEG);                       // [pen] no drawing under RC
    int steer_in    = pulseIn(PIN_STEER, HIGH, 30000);
    int throttle_in = pulseIn(PIN_THROTTLE, HIGH, 30000);

    // Compute only when both channels were read
    if (steer_in > 0 && throttle_in > 0) {
      // Stick deadband: treat values near neutral as neutral
      int steer    = steer_in;
      int throttle = throttle_in;
      if (abs(steer_in - PWM_NEUTRAL) < DEADBAND)    steer = PWM_NEUTRAL;
      if (abs(throttle_in - PWM_NEUTRAL) < DEADBAND) throttle = PWM_NEUTRAL;

      // [v2] Stick -> V, W (-0.5 ~ 0.5), same units as the PID outputs
      float V = constrain((throttle - PWM_NEUTRAL) / 1000.0, -0.5, 0.5);
      float W = constrain(STICK_STEER_DIR * (steer - PWM_NEUTRAL) / 1000.0, -0.5, 0.5);

      int left, right;
      allocate(V, W, left, right);
      motorL.writeMicroseconds(left);
      motorR.writeMicroseconds(right);
    }
  }
  // [Auto mode] switch down (<= 1500): PWM comes from Simulink via NUC
  else {
    if (Serial.available() > 0) {
      String input = Serial.readStringUntil('\n');            // e.g. "1612,1388" or "1612,1388,1"
      int commaIndex = input.indexOf(',');
      if (commaIndex > 0) {
        int pcL = input.substring(0, commaIndex).toInt();     // left PWM
        int pcR = input.substring(commaIndex + 1).toInt();    // right PWM (already inverted in Simulink); stops at 2nd comma
        motorL.writeMicroseconds(constrain(pcL, 1000, 2000));
        motorR.writeMicroseconds(constrain(pcR, 1000, 2000));
        // [pen] optional 3rd field: exactly "0" or "1"; anything else -> up
        int comma2 = input.indexOf(',', commaIndex + 1);
        String p = (comma2 > 0) ? input.substring(comma2 + 1) : String("");
        p.trim();
        setPen(p == "1" ? PEN_DOWN_DEG : PEN_UP_DEG);
        lastLineMs = millis();
      }
    }
  }
}

void stopMotors() {
  motorL.writeMicroseconds(PWM_NEUTRAL);
  motorR.writeMicroseconds(PWM_NEUTRAL);
}
