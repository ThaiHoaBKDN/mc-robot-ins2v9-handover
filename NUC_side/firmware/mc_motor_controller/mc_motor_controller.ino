#include <Servo.h>

// --- Pin definitions ---
const int PIN_STEER    = 2;   // CH1: steering (left/right)
const int PIN_THROTTLE = 3;   // CH3: throttle (forward/reverse)
const int PIN_MODE     = 4;   // CH5: manual/auto mode switch
const int PIN_KILL     = 5;   // CH6: kill switch (emergency stop)
const int PIN_MOTOR_L  = 9;
const int PIN_MOTOR_R  = 10;

Servo motorL;
Servo motorR;

// --- General constants ---
const int PWM_NEUTRAL = 1500;
const int DEADBAND    = 40;   // RC stick deadband around neutral [us]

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

void setup() {
  Serial.begin(115200);
  pinMode(PIN_STEER, INPUT);
  pinMode(PIN_THROTTLE, INPUT);
  pinMode(PIN_MODE, INPUT);
  pinMode(PIN_KILL, INPUT);
  motorL.attach(PIN_MOTOR_L, 1000, 2000);
  motorR.attach(PIN_MOTOR_R, 1000, 2000);
  stopMotors();                               // arm the ESCs at neutral
}

void loop() {
  // 1. Kill switch check (highest priority)
  int killPwm = pulseIn(PIN_KILL, HIGH, 30000);
  // Stop when the switch is fully down (< 1400) or the RC signal is lost (0)
  if (killPwm < 1400 || killPwm == 0) {
    stopMotors();
    return;                                   // skip everything below
  }

  // 2. Mode check
  int modePwm = pulseIn(PIN_MODE, HIGH, 30000);

  // [Manual mode] switch up (> 1500)
  if (modePwm > 1500) {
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
  // [Auto mode] switch down (<= 1500): unchanged, PWM comes from Simulink via NUC
  else {
    if (Serial.available() > 0) {
      String input = Serial.readStringUntil('\n');            // e.g. "1612,1388"
      int commaIndex = input.indexOf(',');
      if (commaIndex > 0) {
        int pcL = input.substring(0, commaIndex).toInt();     // left PWM
        int pcR = input.substring(commaIndex + 1).toInt();    // right PWM (already inverted in Simulink)
        motorL.writeMicroseconds(constrain(pcL, 1000, 2000));
        motorR.writeMicroseconds(constrain(pcR, 1000, 2000));
      }
    }
  }
}

void stopMotors() {
  motorL.writeMicroseconds(PWM_NEUTRAL);
  motorR.writeMicroseconds(PWM_NEUTRAL);
}
