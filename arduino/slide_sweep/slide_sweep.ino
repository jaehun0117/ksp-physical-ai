// 전 구간 왕복 스윕: 오프셋·불감대 역산용 데이터 수집
// 서보 D9 / 슬라이드 OUT A0 / 시리얼 115200
// 출력 형식: dir us adc  (로그 전체를 복사해서 보내 주세요)

#include <Servo.h>

const int SERVO_PIN = 9;
const int SLIDE_PIN = A0;
const int US_LO = 1360;     // 슬라이드 끝(포화) 직전
const int US_HI = 1530;
const int STEP_US = 3;
const int SETTLE_MS = 120;
const int CYCLES = 2;

Servo sv;

int readAdc() {
  long s = 0;
  for (int i = 0; i < 8; i++) { s += analogRead(SLIDE_PIN); delay(2); }
  return (int)(s / 8);
}

void sweep(int from, int to, const char* tag) {
  int step = (to > from) ? STEP_US : -STEP_US;
  for (int u = from; (step > 0) ? (u <= to) : (u >= to); u += step) {
    sv.writeMicroseconds(u);
    delay(SETTLE_MS);
    Serial.print(tag); Serial.print(' ');
    Serial.print(u); Serial.print(' ');
    Serial.println(readAdc());
  }
}

void setup() {
  Serial.begin(115200);
  sv.attach(SERVO_PIN);
  sv.writeMicroseconds(US_LO);
  delay(2500);
  for (int c = 0; c < CYCLES; c++) {
    sweep(US_LO, US_HI, "UP");
    sweep(US_HI, US_LO, "DN");
  }
  sv.writeMicroseconds(1432);
  Serial.println("done");
}

void loop() {}
