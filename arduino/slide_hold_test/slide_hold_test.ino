// 한 걸음씩 멈추는 시험: 시리얼 모니터에 Enter(전송)를 누를 때마다 다음 위치로 이동
// 멈춘 상태에서 슬라이드 캡 위치를 자로 재고, adc와 비교하세요.
// 서보 신호 D9 / 슬라이드 OUT A0 / 시리얼 115200 / 줄바꿈 설정은 상관없음

#include <Servo.h>

const int SERVO_PIN = 9;
const int SLIDE_PIN = A0;
const int CENTER = 83;      // 톱니 어긋남 보정(추정값). 필요하면 조정
const int STEP_MS = 40;

// 이동할 위치(중앙 기준 각도), 순서대로 반복
const int SEQ[] = {0, -12, 0, 12, 0};
const int N = sizeof(SEQ) / sizeof(SEQ[0]);

Servo sv;
int cur = 0;   // 현재 상대각

void moveTo(int target) {
  while (cur != target) {
    cur += (target > cur) ? 1 : -1;
    sv.write(CENTER + cur);
    delay(STEP_MS);
  }
  delay(600);
}

void setup() {
  Serial.begin(115200);
  sv.attach(SERVO_PIN);
  sv.write(CENTER);
  delay(2000);
  Serial.println("Enter 를 누를 때마다 이동합니다");
}

void loop() {
  static int i = 0;
  while (Serial.available() == 0) { }
  while (Serial.available() > 0) Serial.read();
  moveTo(SEQ[i]);
  Serial.print("step=");
  Serial.print(i);
  Serial.print("  angle=");
  Serial.print(SEQ[i]);
  Serial.print("  adc=");
  Serial.println(analogRead(SLIDE_PIN));
  i = (i + 1) % N;
}
