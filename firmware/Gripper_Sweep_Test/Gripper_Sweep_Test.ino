#include <Servo.h>
Servo s;
const int LO = 20, HI = 90;   // use 0 and 180 if the servo is off the arm

void setup() {
  Serial.begin(115200);
  s.attach(10);
}

void loop() {
  for (int a = LO; a <= HI; a++) { s.write(a); delay(20); }
  Serial.println("at HI"); delay(1000);
  for (int a = HI; a >= LO; a--) { s.write(a); delay(20); }
  Serial.println("at LO"); delay(1000);
}