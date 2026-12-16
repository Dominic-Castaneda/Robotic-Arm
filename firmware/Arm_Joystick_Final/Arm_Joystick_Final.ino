// =====================================================================================
//  EGR 2800 Group 8 - Robotic Arm (final demo code, joystick control only)
//  Oakland University, Fall 2026
//
//  What it does
//    - Two joysticks drive the five servos (base, shoulder, elbow, wrist, gripper).
//    - Joystick 1 button = go to the home pose.  Joystick 2 button = open / close the gripper.
//    - Three IR break-beam sensors watch the drop-off pockets. When a cube blocks a beam,
//      that pocket's LED turns on.
//
//  Wiring
//    Servos (6 V bench supply, supply GND tied to Arduino GND):
//      D3 base (MG996R)   D5 shoulder (MG996R)   D6 elbow (MG90S)   D9 wrist (MG90S)   D10 gripper (SG90)
//    Joystick 1:  VRx A0 -> base      VRy A1 -> shoulder   SW D2 -> home
//    Joystick 2:  VRx A2 -> wrist     VRy A3 -> elbow      SW D4 -> gripper open/close
//    IR receivers (signal): D7, D8, D12 (pockets 1-3), emitters and receivers on Arduino 5 V
//    Pocket LEDs:  A4, A5, D11 -> 220 ohm -> LED -> GND
//
//  Power-up
//    Keep both sticks centred and the pockets empty for the first second
//    (the Arduino learns the "centred" and "empty" readings). The arm then moves to home.
// =====================================================================================

#include <Servo.h>

// ---------------- joints ----------------
const byte NUM_JOINTS = 5;
enum { GRIPPER, WRIST, ELBOW, SHOULDER, BASE };

const byte SERVO_PIN[NUM_JOINTS] = {10,  9,   6,   5,   3};
const int  MIN_ANGLE[NUM_JOINTS] = {20,  5,   5,   20,  5};    // measured limits - never go past these
const int  MAX_ANGLE[NUM_JOINTS] = {90,  110, 175, 170, 175};
const int  HOME_ANGLE[NUM_JOINTS]= {90,  5,   113, 67,  142};

const int GRIPPER_OPEN   = 90;
const int GRIPPER_CLOSED = 20;     // pads just touching the cube + a few degrees of squeeze

// ---------------- joysticks ----------------
const byte STICK_PIN[4]   = {A0,   A1,       A2,    A3};
const byte STICK_JOINT[4] = {BASE, SHOULDER, WRIST, ELBOW};
const bool STICK_FLIP[4]  = {true, false,    true,  true};   // reverse direction so each joint moves the intuitive way
const byte HOME_BUTTON = 2;
const byte GRIP_BUTTON = 4;

const int   DEADBAND  = 70;        // ignore small stick movement around centre (out of 0-1023)
const int   FULL_PUSH = 430;       // stick offset that gives full speed
const float MAX_SPEED = 60.0;      // degrees per second at full stick (also the homing speed)

// ---------------- pockets ----------------
const byte IR_PIN[3]  = {7, 8, 12};
const byte LED_PIN[3] = {A4, A5, 11};

// ---------------- state ----------------
Servo servo[NUM_JOINTS];
float angle[NUM_JOINTS];           // angle the servo is at now
float goal[NUM_JOINTS];            // angle it is ramping toward (home / gripper moves)
int   stickCenter[4];
int   irClearLevel[3];             // what each receiver reads with an empty pocket
byte  irCount[3];
bool  cubeInPocket[3];
bool  gripperClosed = false;
bool  lastHomeBtn = false, lastGripBtn = false;
unsigned long lastUpdate = 0;

const unsigned long STEP_MS = 20;  // update everything 50 times per second

// ------------------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(HOME_BUTTON, INPUT_PULLUP);
  pinMode(GRIP_BUTTON, INPUT_PULLUP);
  for (byte k = 0; k < 3; k++) {
    pinMode(IR_PIN[k], INPUT_PULLUP);       // receivers are open-collector: need a pull-up
    pinMode(LED_PIN[k], OUTPUT);
  }
  delay(500);

  // learn the centred stick readings
  for (byte s = 0; s < 4; s++) {
    long sum = 0;
    for (byte i = 0; i < 16; i++) sum += analogRead(STICK_PIN[s]);
    stickCenter[s] = sum / 16;
  }
  // learn the empty-pocket IR readings
  for (byte k = 0; k < 3; k++) {
    int highs = 0;
    for (byte i = 0; i < 40; i++) { if (digitalRead(IR_PIN[k]) == HIGH) highs++; delay(2); }
    irClearLevel[k] = (highs > 20) ? HIGH : LOW;
  }

  // start every servo at home (angle written before attach so it goes straight there)
  for (byte j = 0; j < NUM_JOINTS; j++) {
    angle[j] = goal[j] = HOME_ANGLE[j];
    servo[j].write(HOME_ANGLE[j]);
    servo[j].attach(SERVO_PIN[j]);
  }
  Serial.println("Arm ready");
}

// ------------------------------------------------------------------------------------
void loop() {
  if (millis() - lastUpdate < STEP_MS) return;
  lastUpdate = millis();
  float dt = STEP_MS / 1000.0;

  readButtons();
  readSticks(dt);
  rampToGoals(dt);
  updatePockets();

  for (byte j = 0; j < NUM_JOINTS; j++) servo[j].write((int)round(angle[j]));
}

// Buttons: act once per press (pressed = LOW because of the pull-up).
// Reading them only every 20 ms also filters out contact bounce.
void readButtons() {
  bool homeBtn = digitalRead(HOME_BUTTON) == LOW;
  bool gripBtn = digitalRead(GRIP_BUTTON) == LOW;

  if (homeBtn && !lastHomeBtn) {
    for (byte j = 0; j < NUM_JOINTS; j++) goal[j] = HOME_ANGLE[j];
    gripperClosed = false;
    Serial.println("Home");
  }
  if (gripBtn && !lastGripBtn) {
    gripperClosed = !gripperClosed;
    goal[GRIPPER] = gripperClosed ? GRIPPER_CLOSED : GRIPPER_OPEN;
    Serial.println(gripperClosed ? "Gripper closed" : "Gripper open");
  }
  lastHomeBtn = homeBtn;
  lastGripBtn = gripBtn;
}

// Sticks: the further you push, the faster the joint moves
void readSticks(float dt) {
  for (byte s = 0; s < 4; s++) {
    int offset = analogRead(STICK_PIN[s]) - stickCenter[s];
    if (abs(offset) < DEADBAND) continue;

    float amount = (float)(abs(offset) - DEADBAND) / (FULL_PUSH - DEADBAND);
    if (amount > 1.0) amount = 1.0;
    float direction = (offset > 0) ? 1.0 : -1.0;
    if (STICK_FLIP[s]) direction = -direction;

    byte j = STICK_JOINT[s];
    angle[j] = constrain(angle[j] + direction * amount * MAX_SPEED * dt, MIN_ANGLE[j], MAX_ANGLE[j]);
    goal[j] = angle[j];                 // the stick overrides any move in progress
  }
}

// Home and gripper moves ramp at MAX_SPEED instead of jumping
void rampToGoals(float dt) {
  float step = MAX_SPEED * dt;
  for (byte j = 0; j < NUM_JOINTS; j++) {
    goal[j] = constrain(goal[j], MIN_ANGLE[j], MAX_ANGLE[j]);
    float diff = goal[j] - angle[j];
    if (diff > step)       angle[j] += step;
    else if (diff < -step) angle[j] -= step;
    else                   angle[j] = goal[j];
  }
}

// Pockets: beam must read "blocked" for 5 updates (100 ms) in a row to count, same to clear
void updatePockets() {
  for (byte k = 0; k < 3; k++) {
    bool blocked = digitalRead(IR_PIN[k]) != irClearLevel[k];
    if (blocked != cubeInPocket[k]) {
      if (++irCount[k] >= 5) {
        cubeInPocket[k] = blocked;
        irCount[k] = 0;
        Serial.print("Pocket "); Serial.print(k + 1);
        Serial.println(blocked ? ": cube in place" : ": empty");
      }
    } else {
      irCount[k] = 0;
    }
    digitalWrite(LED_PIN[k], cubeInPocket[k] ? HIGH : LOW);
  }
}
