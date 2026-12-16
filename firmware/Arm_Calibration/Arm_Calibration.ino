// EGR 2800 Group 8 - robotic arm joint calibration
// Jog one joint at a time from the Serial Monitor (115200 baud, "Newline"),
// mark where it hits something, and print safe limits for the coding team.
#include <Servo.h>

// ---- change these pins if your wiring is different ----
const uint8_t PIN[5]  = {3, 5, 6, 9, 10};
const char    KEY[5]  = {'b', 's', 'e', 'w', 'g'};
const char*   NAME[5] = {"base", "shoulder", "elbow", "wrist", "gripper"};
const int MARGIN  = 5;   // degrees kept away from each hard stop
const int RAMP_MS = 20;  // ms per degree when moving with 't'

Servo sv[5];
int  ang[5]   = {90, 90, 90, 90, 90};
bool on[5]    = {false, false, false, false, false};
int  stopA[5] = {-1, -1, -1, -1, -1};   // first hard stop found
int  stopB[5] = {-1, -1, -1, -1, -1};   // second hard stop found
int  homeA[5] = {-1, -1, -1, -1, -1};
int  sel = -1;

void show(int j) {
  Serial.print(NAME[j]); Serial.print(" = "); Serial.print(ang[j]);
  Serial.print(" deg ("); Serial.print(sv[j].readMicroseconds()); Serial.println(" us)");
}

void step(int j, int d) {
  if (!on[j]) { Serial.println("attach first: a <deg>"); return; }
  ang[j] = constrain(ang[j] + d, 0, 180);
  sv[j].write(ang[j]);
  show(j);
}

void moveTo(int j, int target) {
  if (!on[j]) { Serial.println("attach first: a <deg>"); return; }
  target = constrain(target, 0, 180);
  while (ang[j] != target) {
    ang[j] += (target > ang[j]) ? 1 : -1;
    sv[j].write(ang[j]);
    delay(RAMP_MS);
  }
  show(j);
}

void printArray(const char* label, int v[5]) {
  Serial.print("const int "); Serial.print(label); Serial.print("[5] = {");
  for (int j = 0; j < 5; j++) { Serial.print(v[j]); if (j < 4) Serial.print(", "); }
  Serial.println("};   // base, shoulder, elbow, wrist, gripper");
}

void report() {
  int mn[5], mx[5];
  Serial.println();
  Serial.println("joint     pin  stopA  stopB  safeMin safeMax home");
  for (int j = 0; j < 5; j++) {
    mn[j] = mx[j] = -1;
    if (stopA[j] >= 0 && stopB[j] >= 0) {
      mn[j] = min(stopA[j], stopB[j]) + MARGIN;
      mx[j] = max(stopA[j], stopB[j]) - MARGIN;
    }
    Serial.print(NAME[j]); for (int k = strlen(NAME[j]); k < 10; k++) Serial.print(' ');
    Serial.print(PIN[j]);   Serial.print("    ");
    Serial.print(stopA[j]); Serial.print("     ");
    Serial.print(stopB[j]); Serial.print("     ");
    Serial.print(mn[j]);    Serial.print("      ");
    Serial.print(mx[j]);    Serial.print("     ");
    Serial.println(homeA[j]);
  }
  Serial.println();
  printArray("MIN_ANG", mn);
  printArray("MAX_ANG", mx);
  printArray("HOME_ANG", homeA);
  Serial.println("(-1 = not measured yet)");
}

void help() {
  Serial.println(F("\n--- Arm calibration ---"));
  Serial.println(F("b s e w g   select base / shoulder / elbow / wrist / gripper"));
  Serial.println(F("a 90        attach selected joint at 90 deg (hold the joint near that pose first)"));
  Serial.println(F("+  -        move 1 deg      ++  --   move 5 deg"));
  Serial.println(F("t 120       ramp slowly to 120 deg"));
  Serial.println(F("1  2        mark this angle as hard stop A / hard stop B"));
  Serial.println(F("o           mark this angle as home"));
  Serial.println(F("x / X       go limp: this joint / all joints"));
  Serial.println(F("p           print the limits table and code arrays"));
  Serial.println(F("?           this help\n"));
}

void setup() {
  Serial.begin(115200);
  help();
}

void loop() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n');
  c.trim();
  if (c.length() == 0) return;

  for (int j = 0; j < 5; j++)
    if (c.length() == 1 && c[0] == KEY[j]) {
      sel = j; Serial.print("selected "); Serial.println(NAME[j]);
      if (on[j]) show(j);
      return;
    }
  if (c == "?") { help(); return; }
  if (c == "p") { report(); return; }
  if (c == "X") { for (int j = 0; j < 5; j++) { sv[j].detach(); on[j] = false; } Serial.println("all joints limp"); return; }
  if (sel < 0) { Serial.println("select a joint first: b s e w g"); return; }

  if (c[0] == 'a') {
    ang[sel] = constrain(c.substring(1).toInt(), 0, 180);
    sv[sel].write(ang[sel]);          // set the angle before attaching so it does not jump to 90
    sv[sel].attach(PIN[sel]);
    on[sel] = true;
    show(sel);
  }
  else if (c == "++") step(sel, 5);
  else if (c == "--") step(sel, -5);
  else if (c == "+")  step(sel, 1);
  else if (c == "-")  step(sel, -1);
  else if (c[0] == 't') moveTo(sel, c.substring(1).toInt());
  else if (c == "1") { stopA[sel] = ang[sel]; Serial.print("stop A = "); Serial.println(ang[sel]); }
  else if (c == "2") { stopB[sel] = ang[sel]; Serial.print("stop B = "); Serial.println(ang[sel]); }
  else if (c == "o") { homeA[sel] = ang[sel]; Serial.print("home = "); Serial.println(ang[sel]); }
  else if (c == "x") { sv[sel].detach(); on[sel] = false; Serial.print(NAME[sel]); Serial.println(" limp"); }
  else Serial.println("unknown command, type ? for help");
}
