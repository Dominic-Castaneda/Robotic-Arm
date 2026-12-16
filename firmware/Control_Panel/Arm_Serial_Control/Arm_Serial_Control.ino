// EGR 2800 Group 8 - robotic arm: full station sketch for the 3D control panel (Arm_Control_Panel.html)
// Runs the arm from the panel (USB) AND from the two joysticks, reads the 3 IR pockets and lights their LEDs.
//
// WIRING (same as the final proposal)
//   Servos : D10 gripper, D9 wrist, D6 elbow, D5 shoulder, D3 base   (6 V bench supply, GND shared with Arduino)
//   Joy 1  : VRx A0 -> base, VRy A1 -> shoulder, SW D2 -> home (also "start")
//   Joy 2  : VRx A2 -> wrist, VRy A3 -> elbow,   SW D4 -> gripper open/close
//   IR     : receivers D7, D8, D12 (pockets 1-3), emitters on 5 V
//   LEDs   : A4, A5, D11 -> 220 ohm -> LED -> GND (pockets 1-3), on while a cube blocks that beam
//
// START-UP: keep the pockets EMPTY and both sticks centred (the sketch learns both at power-up).
//   Servos stay limp until the first command. Standalone (no laptop): press joystick 1's button to home the
//   arm, then drive with the sticks. A stick does nothing to a limp joint.
//
// SERIAL 115200, one command per line:
//   M j a        move joint j (0-4) to angle a, clamped to its limits (ramps at 60 deg/s)
//   H            home      S  stop (hold here)      L  limp (detach all)
//   J 0|1        joystick control off / on
//   B            re-learn the IR "beam clear" levels (pockets must be empty)
//   T            LED test: all three LEDs on for 1 s
//   C            print the calibration
//   K j min max  set joint j limits          N a0 a1 a2 a3 a4   set the home pose
//   G open close set gripper open / closed angles
//   V bits       joystick direction flips: 1 base, 2 shoulder, 4 wrist, 8 elbow
//   W            save calibration to EEPROM (survives power off)      R  factory defaults (not saved until W)
// REPLIES
//   P a0 a1 a2 a3 a4           joint angles (-1 = limp), after each command and every 100 ms while moving
//   Q i1 i2 i3 x1 y1 x2 y2 s1 s2 jen axok    inputs every 100 ms: IR blocked (1/0), stick raw 0-1023,
//                              buttons pressed (1/0), joystick control on (1/0), sticks usable (bits 1,2,4,8)
//   C min x5 max x5 home x5 gopen gclose flips       calibration
//   I ...  info        E ...  error
// Joint order everywhere: 0 GRIPPER, 1 WRIST, 2 ELBOW, 3 SHOULDER, 4 BASE

#include <Servo.h>
#include <EEPROM.h>

const byte N = 5;
const byte GR = 0, WR = 1, EL = 2, SH = 3, BA = 4;
const byte PIN[N] = {10, 9, 6, 5, 3};

// factory calibration (measured Dec 6) - the panel can change these and save them with W
const byte DEF_MIN[N]  = {20, 5, 5, 20, 5};      // gripper min 20 (extra rubber layer on the pads, Dec 8)
const byte DEF_MAX[N]  = {90, 110, 175, 170, 175};
const byte DEF_HOME[N] = {90, 5, 113, 67, 142};
const byte DEF_GOPEN = 90, DEF_GCLOSE = 20;
const byte DEF_FLIPS = 1 | 4 | 8;   // reversed: base (joystick 1 left/right), wrist + elbow (joystick 2), set Dec 8

byte minA[N], maxA[N], homeA[N], gOpen, gClose, flips;

// inputs
const byte IR_PIN[3]  = {7, 8, 12};
const byte LED_PIN[3] = {A4, A5, 11};
const byte AX_PIN[4]   = {A0, A1, A2, A3};
const byte AX_JOINT[4] = {BA, SH, WR, EL};
const byte SW_PIN[2]  = {2, 4};

const float SPEED = 60.0;           // deg/s, ramps and full-stick speed
const unsigned long TICK = 20;      // ms
const unsigned long REPORT = 100;   // ms
const int DEADBAND = 70, FULL = 430;

Servo servo[N];
float pos[N];
int target[N];
bool attached[N] = {false, false, false, false, false};

byte irClear[3];
bool irBlocked[3];
byte irCount[3];
int axCenter[4];
byte axOk = 0;
int axRaw[4];
bool jsOn = true;
bool swDown[2] = {false, false}, swRaw[2] = {false, false};
unsigned long swChange[2] = {0, 0};
bool gripClosed = false;
unsigned long ledTestUntil = 0;
bool stickMoving = false, warnedLimp = false;
bool driven[N] = {false, false, false, false, false};   // joint moved by a stick this tick

char buf[48];
byte len = 0;
unsigned long lastTick = 0, lastReport = 0, lastQ = 0;

// ---------------------------------------------------------------- calibration storage
const byte MAGIC = 0xA9;   // changed Dec 8: ignores any calibration saved before, starts from factory values
void defaults() {
  for (byte j = 0; j < N; j++) { minA[j] = DEF_MIN[j]; maxA[j] = DEF_MAX[j]; homeA[j] = DEF_HOME[j]; }
  gOpen = DEF_GOPEN; gClose = DEF_GCLOSE; flips = DEF_FLIPS;
}
void loadCal() {
  if (EEPROM.read(0) != MAGIC) { defaults(); return; }
  for (byte j = 0; j < N; j++) { minA[j] = EEPROM.read(1 + j); maxA[j] = EEPROM.read(6 + j); homeA[j] = EEPROM.read(11 + j); }
  gOpen = EEPROM.read(16); gClose = EEPROM.read(17); flips = EEPROM.read(18);
  for (byte j = 0; j < N; j++) if (minA[j] >= maxA[j] || maxA[j] > 180) { defaults(); return; }   // garbage -> defaults
}
void saveCal() {
  EEPROM.update(0, MAGIC);
  for (byte j = 0; j < N; j++) { EEPROM.update(1 + j, minA[j]); EEPROM.update(6 + j, maxA[j]); EEPROM.update(11 + j, homeA[j]); }
  EEPROM.update(16, gOpen); EEPROM.update(17, gClose); EEPROM.update(18, flips);
}
void printCal() {
  Serial.print('C');
  for (byte j = 0; j < N; j++) { Serial.print(' '); Serial.print(minA[j]); }
  for (byte j = 0; j < N; j++) { Serial.print(' '); Serial.print(maxA[j]); }
  for (byte j = 0; j < N; j++) { Serial.print(' '); Serial.print(homeA[j]); }
  Serial.print(' '); Serial.print(gOpen); Serial.print(' '); Serial.print(gClose);
  Serial.print(' '); Serial.println(flips);
}

// ---------------------------------------------------------------- motion
int clampAngle(byte j, int a) {
  if (a < minA[j]) return minA[j];
  if (a > maxA[j]) return maxA[j];
  return a;
}
void moveJoint(byte j, int a) {
  a = clampAngle(j, a);
  target[j] = a;
  if (!attached[j]) {           // first command: write before attach so it goes straight there
    pos[j] = a;
    servo[j].write(a);
    servo[j].attach(PIN[j]);
    attached[j] = true;
  }
}
void goHome() { for (byte j = 0; j < N; j++) moveJoint(j, homeA[j]); gripClosed = (homeA[GR] == gClose); warnedLimp = false; }
bool moving() {
  for (byte j = 0; j < N; j++) if (attached[j] && (int)round(pos[j]) != target[j]) return true;
  return false;
}
void report() {
  Serial.print('P');
  for (byte j = 0; j < N; j++) { Serial.print(' '); Serial.print(attached[j] ? (int)round(pos[j]) : -1); }
  Serial.println();
}
void stopAll() {
  for (byte j = 0; j < N; j++) if (attached[j]) target[j] = (int)round(pos[j]);
  Serial.println(F("I stopped"));
}
void limpAll() {
  for (byte j = 0; j < N; j++) { if (attached[j]) servo[j].detach(); attached[j] = false; }
  Serial.println(F("I limp"));
}

// ---------------------------------------------------------------- inputs
void learnIR() {
  for (byte k = 0; k < 3; k++) {
    int highs = 0;
    for (byte i = 0; i < 40; i++) { if (digitalRead(IR_PIN[k]) == HIGH) highs++; delay(2); }
    irClear[k] = highs > 20 ? HIGH : LOW;
    irBlocked[k] = false; irCount[k] = 0;
    if (highs > 4 && highs < 36) { Serial.print(F("I IR pocket ")); Serial.print(k + 1); Serial.println(F(" flickers with no cube - check alignment / wiring")); }
  }
  Serial.println(F("I IR learned (pockets assumed empty)"));
}
void learnSticks() {
  axOk = 0;
  for (byte a = 0; a < 4; a++) {
    long s = 0;
    for (byte i = 0; i < 16; i++) { s += analogRead(AX_PIN[a]); delay(1); }
    axCenter[a] = s / 16;
    if (axCenter[a] > 350 && axCenter[a] < 670) axOk |= (1 << a);
    else { Serial.print(F("I stick axis A")); Serial.print(a); Serial.println(F(" not centred at start-up - ignored (check wiring)")); }
  }
}
void readIR() {                    // a beam must read "blocked" for 5 ticks (100 ms) to count, same to clear
  for (byte k = 0; k < 3; k++) {
    bool b = digitalRead(IR_PIN[k]) != irClear[k];
    if (b != irBlocked[k]) { if (++irCount[k] >= 5) { irBlocked[k] = b; irCount[k] = 0; } }
    else irCount[k] = 0;
    bool on = irBlocked[k] || (millis() < ledTestUntil);
    digitalWrite(LED_PIN[k], on ? HIGH : LOW);
  }
}
void readButtons() {
  for (byte b = 0; b < 2; b++) {
    bool r = digitalRead(SW_PIN[b]) == LOW;
    if (r != swRaw[b]) { swRaw[b] = r; swChange[b] = millis(); }
    if (r != swDown[b] && millis() - swChange[b] > 30) {
      swDown[b] = r;
      if (r && jsOn) {                               // pressed
        if (b == 0) { goHome(); Serial.println(F("I home (button)")); }
        else {
          gripClosed = !gripClosed;
          moveJoint(GR, gripClosed ? gClose : gOpen);
          Serial.println(gripClosed ? F("I gripper close (button)") : F("I gripper open (button)"));
        }
        report();
      }
    }
  }
}
void sticks(float dt) {
  stickMoving = false;
  for (byte j = 0; j < N; j++) driven[j] = false;
  for (byte a = 0; a < 4; a++) {
    axRaw[a] = analogRead(AX_PIN[a]);
    if (!jsOn || !(axOk & (1 << a))) continue;
    int d = axRaw[a] - axCenter[a];
    int m = abs(d);
    if (m < DEADBAND) continue;
    byte j = AX_JOINT[a];
    if (!attached[j]) {
      if (!warnedLimp) { Serial.println(F("I press joystick 1 button (home) first - sticks only move powered joints")); warnedLimp = true; }
      continue;
    }
    float f = (float)(m - DEADBAND) / (FULL - DEADBAND); if (f > 1) f = 1;
    float v = SPEED * f * dt * (d > 0 ? 1 : -1) * ((flips & (1 << a)) ? -1 : 1);
    float p = pos[j] + v;
    if (p < minA[j]) p = minA[j];
    if (p > maxA[j]) p = maxA[j];
    pos[j] = p; target[j] = (int)round(p);
    driven[j] = true; stickMoving = true;
  }
}
void reportInputs() {
  Serial.print('Q');
  for (byte k = 0; k < 3; k++) { Serial.print(' '); Serial.print(irBlocked[k] ? 1 : 0); }
  for (byte a = 0; a < 4; a++) { Serial.print(' '); Serial.print(axRaw[a]); }
  for (byte b = 0; b < 2; b++) { Serial.print(' '); Serial.print(swDown[b] ? 1 : 0); }
  Serial.print(' '); Serial.print(jsOn ? 1 : 0);
  Serial.print(' '); Serial.println(axOk);
}

// ---------------------------------------------------------------- commands
bool nums(char *p, long *out, byte n) {      // read exactly n integers
  for (byte i = 0; i < n; i++) {
    char *q;
    out[i] = strtol(p, &q, 10);
    if (q == p) return false;
    p = q;
  }
  while (*p == ' ') p++;
  return *p == '\0';
}
void bad() { Serial.println(F("E bad command")); }

void handle(char *s) {
  while (*s == ' ') s++;
  char c = toupper(*s);
  char *p = s + 1;
  long v[5];
  switch (c) {
    case 'M':
      if (!nums(p, v, 2) || v[0] < 0 || v[0] >= N) { bad(); return; }
      moveJoint((byte)v[0], (int)v[1]);
      if (v[0] == GR) gripClosed = abs((int)v[1] - gClose) < abs((int)v[1] - gOpen);
      break;
    case 'H': if (!nums(p, v, 0)) { bad(); return; } goHome(); Serial.println(F("I home")); break;
    case 'S': if (!nums(p, v, 0)) { bad(); return; } stopAll(); break;
    case 'L': if (!nums(p, v, 0)) { bad(); return; } limpAll(); break;
    case 'J':
      if (!nums(p, v, 1)) { bad(); return; }
      jsOn = v[0] != 0;
      Serial.println(jsOn ? F("I joysticks on") : F("I joysticks off"));
      break;
    case 'B': if (!nums(p, v, 0)) { bad(); return; } learnIR(); break;
    case 'T': if (!nums(p, v, 0)) { bad(); return; } ledTestUntil = millis() + 1000; Serial.println(F("I LED test")); break;
    case 'C': if (!nums(p, v, 0)) { bad(); return; } printCal(); return;
    case 'K':
      if (!nums(p, v, 3) || v[0] < 0 || v[0] >= N || v[1] < 0 || v[2] > 180 || v[1] >= v[2]) { Serial.println(F("E limits must be 0 <= min < max <= 180")); return; }
      minA[v[0]] = v[1]; maxA[v[0]] = v[2];
      homeA[v[0]] = clampAngle(v[0], homeA[v[0]]);
      if (attached[v[0]]) target[v[0]] = clampAngle(v[0], target[v[0]]);
      printCal();
      break;
    case 'N':
      if (!nums(p, v, 5)) { bad(); return; }
      for (byte j = 0; j < N; j++) homeA[j] = clampAngle(j, v[j]);
      printCal();
      break;
    case 'G':
      if (!nums(p, v, 2) || v[0] < 0 || v[0] > 180 || v[1] < 0 || v[1] > 180 || v[0] == v[1]) { bad(); return; }
      gOpen = v[0]; gClose = v[1];
      printCal();
      break;
    case 'V':
      if (!nums(p, v, 1) || v[0] < 0 || v[0] > 15) { bad(); return; }
      flips = v[0];
      printCal();
      break;
    case 'W': if (!nums(p, v, 0)) { bad(); return; } saveCal(); Serial.println(F("I calibration saved")); printCal(); break;
    case 'R': if (!nums(p, v, 0)) { bad(); return; } defaults(); Serial.println(F("I factory defaults (send W to keep)")); printCal(); break;
    default: bad(); return;
  }
  report();
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { buf[len] = '\0'; if (len > 0) handle(buf); len = 0; }
    else if (len < sizeof(buf) - 1) buf[len++] = c;
    else { len = 0; bad(); }
  }
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  for (byte k = 0; k < 3; k++) { pinMode(IR_PIN[k], INPUT_PULLUP); pinMode(LED_PIN[k], OUTPUT); digitalWrite(LED_PIN[k], LOW); }
  for (byte b = 0; b < 2; b++) pinMode(SW_PIN[b], INPUT_PULLUP);
  loadCal();
  for (byte j = 0; j < N; j++) { pos[j] = homeA[j]; target[j] = homeA[j]; }
  delay(300);
  learnIR();
  learnSticks();
  Serial.println(F("I ready - servos limp until the first command (or press joystick 1 button)"));
  printCal();
  report();
}

void loop() {
  readSerial();
  unsigned long now = millis();
  if (now - lastTick >= TICK) {
    float dt = (now - lastTick) / 1000.0;
    if (dt > 0.1) dt = 0.1;
    lastTick = now;
    readIR();
    readButtons();
    sticks(dt);
    float step = SPEED * TICK / 1000.0;
    for (byte j = 0; j < N; j++) {
      if (!attached[j]) continue;
      if (driven[j]) { servo[j].write((int)round(pos[j])); continue; }   // stick sets pos directly (fractional)
      float d = target[j] - pos[j];
      if (d > step) pos[j] += step;
      else if (d < -step) pos[j] -= step;
      else pos[j] = target[j];
      servo[j].write((int)round(pos[j]));
    }
  }
  static bool wasMoving = false;
  bool m = moving() || stickMoving;
  if ((m && now - lastReport >= REPORT) || (wasMoving && !m)) { lastReport = now; report(); }
  wasMoving = m;
  if (now - lastQ >= REPORT) { lastQ = now; reportInputs(); }
}
