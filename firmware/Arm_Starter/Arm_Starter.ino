// EGR 2800 Group 8 - Robotic Arm starter
// Limits are for one joint at a time with the others straight.
// Combined poses can still hit things (like the table).
#include <Servo.h>

//              GRIPPER WRIST ELBOW SHOULDER BASE
const int PIN[5]     = {10,    9,    6,    5,     3};
const int MIN_ANG[5] = {20,    5,    5,    20,    5};
const int MAX_ANG[5] = {90,  110,  175,  170,  175};
const int HOME[5]    = {90,    5,  113,   67,   142};  // straight up, facing the shelf, gripper open

const int STEP_MS = 30;   // ms per degree (about 33 deg/s). Bigger = slower.

Servo sv[5];
int pos[5];   // current angle of each servo

// Moves one joint slowly, 1 degree at a time, inside its limits
void moveJoint(int j, int angle) {
  angle = constrain(angle, MIN_ANG[j], MAX_ANG[j]);
  while (pos[j] != angle) {
    pos[j] += (angle > pos[j]) ? 1 : -1;
    sv[j].write(pos[j]);
    delay(STEP_MS);
  }
}

// Slowly returns every joint to home
void goHome() {
  for (int j = 0; j < 5; j++) moveJoint(j, HOME[j]);
}

void setup() {
  // Turn on one servo at a time, starting at home (not 90)
  int order[5] = {3, 2, 1, 4, 0};   // shoulder, elbow, wrist, base, gripper
  for (int k = 0; k < 5; k++) {
    int j = order[k];
    pos[j] = HOME[j];
    sv[j].write(HOME[j]);   // set the angle BEFORE attach so it doesn't go to 90 first
    sv[j].attach(PIN[j]);
    delay(500);
  }
}

void loop() {
  // your code here
  // example: moveJoint(3, 100);  // shoulder to 100 deg, slowly
}