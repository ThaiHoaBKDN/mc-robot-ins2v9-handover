// pen_servo_calib.ino -- DRAFT 2026-12-07. Find PEN_UP_DEG / PEN_DOWN_DEG for mc_motor_controller_pen.ino.
// Servo signal on D6 (same pin as the robot firmware). Servo powered from its own 5-6 V supply, common GND.
// Use a separate Arduino, or the robot Mega with the ESCs unpowered (this sketch does not drive D9/D10).
//
// Serial Monitor, 115200 baud, line ending "Newline":
//   <number> + Enter   move to that angle (0..180), e.g. 85
//   + / -              step +2 / -2 deg
//   ? or empty         print the current angle
// Start: 90 deg (= pen DOWN in the owner test). Move away from 90 in SMALL steps to find which direction lifts.
// Write down: DOWN = angle where the pen just touches with light pressure; UP = angle with a few mm clearance.
#include <Servo.h>

const int PIN_PEN = 6;
const int START_DEG = 90;
const int STEP_DEG = 2;
Servo pen;
int deg = START_DEG;

void moveTo(int d) {
  deg = constrain(d, 0, 180);
  pen.write(deg);
  Serial.print(F("angle = "));
  Serial.println(deg);
}

void setup() {
  Serial.begin(115200);
  pen.write(START_DEG);        // set before attach -> first pulse is START_DEG
  pen.attach(PIN_PEN);
  Serial.println(F("pen_servo_calib on D6. Type an angle (0..180), + or -, then Enter."));
  moveTo(START_DEG);
}

void loop() {
  if (Serial.available() > 0) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s == "+")      moveTo(deg + STEP_DEG);
    else if (s == "-") moveTo(deg - STEP_DEG);
    else if (s.length() == 0 || s == "?") moveTo(deg);
    else               moveTo(s.toInt());
  }
}
