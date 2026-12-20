// Servo test: one MG996R on D9, no horn attached.
// Moves slowly 90 -> 70 -> 110 -> 90 degrees and repeats. Stays well inside the end stops.
// Power: servo from the 6V adapter only. Uno GND must be tied to the servo supply minus.
#include <Servo.h>

const int SERVO_PIN = 9;
const int CENTER = 90;
const int SPAN = 20;        // +/- degrees around center
const int STEP_DELAY = 20;  // ms per degree, slow on purpose

Servo s;

void moveTo(int from, int to) {
  int dir = (to > from) ? 1 : -1;
  for (int a = from; a != to; a += dir) {
    s.write(a);
    delay(STEP_DELAY);
  }
  s.write(to);
}

void setup() {
  Serial.begin(115200);
  s.attach(SERVO_PIN);
  s.write(CENTER);
  Serial.println("servo test: center");
  delay(2000);
}

void loop() {
  Serial.println("to -SPAN");
  moveTo(CENTER, CENTER - SPAN);
  delay(500);
  Serial.println("to +SPAN");
  moveTo(CENTER - SPAN, CENTER + SPAN);
  delay(500);
  Serial.println("to center");
  moveTo(CENTER + SPAN, CENTER);
  delay(1500);
}
