// EGR 2800 Group 8 - easy calibration, 1 degree at a time (keyboard only)
// Serial Monitor: 115200 baud, line ending "Newline".
//   +  then Enter  -> move 1 degree up      (+++ = 3 degrees)
//   -  then Enter  -> move 1 degree down    (--- = 3 degrees)
//   s  then Enter  -> save this angle
// Each joint asks for: one end, other end, home. Then it goes to the next joint:
// gripper, wrist, elbow, shoulder, base. At the end it prints the limits.
#include <Servo.h>

const uint8_t PIN[5]  = {10, 9, 6, 5, 3};
const char*   NAME[5] = {"GRIPPER", "WRIST", "ELBOW", "SHOULDER", "BASE"};
const char*   ASK[3]  = {"Step to ONE END with + / -, then type s",
                         "Step to the OTHER END with + / -, then type s",
                         "Step to HOME (safe resting pose), then type s"};
const int START  = 90;         // every servo starts here
const int MARGIN = 5;          // safe limit = 5 deg inside each end

Servo sv[5];
int ang = START, joint = 0, step = 0;
int val[5][3];                  // endA, endB, home

void show() { Serial.print(NAME[joint]); Serial.print(" = "); Serial.println(ang); }

void startJoint() {
  ang = START;
  sv[joint].write(ang);         // set the angle first, then turn the signal on
  sv[joint].attach(PIN[joint]);
  Serial.println();
  Serial.print("=== "); Serial.print(NAME[joint]); Serial.println(" ===");
  show();
  Serial.println(ASK[0]);
}

void printResults() {
  int mn[5], mx[5];
  Serial.println("\n===== RESULTS (send this to Claude) =====");
  Serial.println("joint     endA  endB  safeMin  safeMax  home");
  for (int j = 0; j < 5; j++) {
    mn[j] = min(val[j][0], val[j][1]) + MARGIN;
    mx[j] = max(val[j][0], val[j][1]) - MARGIN;
    Serial.print(NAME[j]); for (int k = strlen(NAME[j]); k < 10; k++) Serial.print(' ');
    Serial.print(val[j][0]); Serial.print("    "); Serial.print(val[j][1]); Serial.print("    ");
    Serial.print(mn[j]); Serial.print("       "); Serial.print(mx[j]); Serial.print("       "); Serial.println(val[j][2]);
  }
  Serial.println("\n// order: gripper, wrist, elbow, shoulder, base");
  Serial.print("const int MIN_ANG[5]  = {"); for (int j = 0; j < 5; j++) { Serial.print(mn[j]);     Serial.print(j < 4 ? ", " : "};\n"); }
  Serial.print("const int MAX_ANG[5]  = {"); for (int j = 0; j < 5; j++) { Serial.print(mx[j]);     Serial.print(j < 4 ? ", " : "};\n"); }
  Serial.print("const int HOME_ANG[5] = {"); for (int j = 0; j < 5; j++) { Serial.print(val[j][2]); Serial.print(j < 4 ? ", " : "};\n"); }
}

void setup() {
  Serial.begin(115200);
  Serial.println("Easy calibration: + / - moves 1 degree, s saves.");
  startJoint();
}

void loop() {
  if (joint >= 5 || !Serial.available()) return;
  String c = Serial.readStringUntil('\n'); c.trim();
  if (c.length() == 0) return;

  if (c == "s") {
    val[joint][step] = ang;
    Serial.print(">> saved "); Serial.println(ang);
    step++;
    if (step < 3) Serial.println(ASK[step]);
    else { step = 0; joint++; if (joint < 5) startJoint(); else printResults(); }
    return;
  }
  bool moved = false;
  for (unsigned int i = 0; i < c.length(); i++) {
    if (c[i] == '+' && ang < 180) { ang++; sv[joint].write(ang); moved = true; delay(40); }
    if (c[i] == '-' && ang > 0)   { ang--; sv[joint].write(ang); moved = true; delay(40); }
  }
  if (moved) show(); else Serial.println("Type + or - to move 1 degree, s to save");
}
