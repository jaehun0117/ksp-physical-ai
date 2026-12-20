// Multi-servo test (Uno). Servos move ONE AT A TIME to keep the supply current low.
// Pins: servo 1 = D9, servo 2 = D3, servo 3 = D5, servo 4 = D6.
// Set NUM_ACTIVE to the number of servos actually wired. No horns attached.
// Serial monitor must be 115200 baud.
#include <Servo.h>

const int NUM_ACTIVE = 2;               // 1..4, raise as you add servos
const int PINS[4] = {9, 3, 5, 6};
const int CENTER = 90;
const int SPAN = 20;                    // +/- degrees around center
const int STEP_DELAY = 20;              // ms per degree

Servo sv[4];

void moveTo(int i, int from, int to) {
  int dir = (to > from) ? 1 : -1;
  for (int a = from; a != to; a += dir) {
    sv[i].write(a);
    delay(STEP_DELAY);
  }
  sv[i].write(to);
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NUM_ACTIVE; i++) {
    sv[i].attach(PINS[i]);
    sv[i].write(CENTER);
    delay(400);                          // stagger the start so they do not jump together
  }
  Serial.println("multi servo test: all at center");
  delay(2000);
}

void loop() {
  for (int i = 0; i < NUM_ACTIVE; i++) {
    Serial.print("servo ");
    Serial.print(i + 1);
    Serial.print(" (D");
    Serial.print(PINS[i]);
    Serial.println(")");
    moveTo(i, CENTER, CENTER - SPAN);
    delay(300);
    moveTo(i, CENTER - SPAN, CENTER + SPAN);
    delay(300);
    moveTo(i, CENTER + SPAN, CENTER);
    delay(800);
  }
}
