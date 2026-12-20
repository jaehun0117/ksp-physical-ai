// 서보 1개 + 슬라이드(가변저항) 위치 읽기 시험
// 서보 신호: D9 / 슬라이드 OUT: A0, VCC: Uno 5V, GND: Uno GND
// 시리얼 모니터 115200

#include <Servo.h>

const int SERVO_PIN = 9;
const int SLIDE_PIN = A0;
const int CENTER = 90;     // 중앙 각도
const int RANGE = 20;      // 중앙 기준 +-20도 (슬라이드 ±17.5mm 근처)
const int STEP_MS = 40;    // 1도당 대기 시간(느리게)

Servo sv;

void goTo(int target) {
  static int cur = CENTER;
  while (cur != target) {
    cur += (target > cur) ? 1 : -1;
    sv.write(cur);
    delay(STEP_MS);
  }
  delay(400);
  int adc = analogRead(SLIDE_PIN);
  Serial.print("angle=");
  Serial.print(cur - CENTER);
  Serial.print("  adc=");
  Serial.println(adc);
}

void setup() {
  Serial.begin(115200);
  sv.attach(SERVO_PIN);
  sv.write(CENTER);
  Serial.println("center, wait 3s");
  delay(3000);
}

void loop() {
  goTo(CENTER - RANGE);
  goTo(CENTER);
  goTo(CENTER + RANGE);
  goTo(CENTER);
}
