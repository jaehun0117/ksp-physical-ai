// 슬라이드 값(A0)을 읽으면서 서보를 조금씩 움직여 "중앙"을 찾는 시험
// 서보 신호 D9 / 슬라이드 OUT A0, VCC 5V, GND / 시리얼 115200
//
// 순서 (3회 반복):
//  1) 아래쪽 한계로 천천히 이동 -> 위로 조금씩 올리며 adc가 TARGET에 처음 닿는 us 기록 (UP)
//  2) 위쪽 한계로 천천히 이동   -> 아래로 조금씩 내리며 adc가 TARGET에 처음 닿는 us 기록 (DOWN)
//  3) 두 값의 평균 us가 "중앙 후보". 마지막에 그 위치에 멈춰 adc를 계속 출력
//
// 안전장치: adc가 ADC_LO 미만이거나 ADC_HI 초과이면(슬라이드 끝 근처) 그 방향 이동을 멈춤

#include <Servo.h>

const int SERVO_PIN = 9;
const int SLIDE_PIN = A0;

const int TARGET = 512;         // 목표 adc (전체 이동의 한가운데라고 가정한 값)
const int ADC_LO = 60;          // 이 값보다 작아지면 아래쪽 이동 중단
const int ADC_HI = 960;         // 이 값보다 커지면 위쪽 이동 중단

const int US_START = 1400;      // 시작 위치 (Servo.write 83도 정도)
const int US_MIN = 1200;        // 허용 하한
const int US_MAX = 1600;        // 허용 상한
const int STEP_US = 3;          // 한 번에 움직이는 양 (약 0.3도)
const int SETTLE_MS = 80;       // 한 걸음 후 대기
const int ROUNDS = 3;

Servo sv;
int us = US_START;

int readAdc() {
  long s = 0;
  for (int i = 0; i < 8; i++) { s += analogRead(SLIDE_PIN); delay(2); }
  return (int)(s / 8);
}

void setUs(int v) {
  us = constrain(v, US_MIN, US_MAX);
  sv.writeMicroseconds(us);
}

// 안전 조건을 지키며 천천히 목표 us까지 이동
void slowTo(int target) {
  while (us != target) {
    int adc = readAdc();
    if (target < us && adc < ADC_LO) { Serial.println("  (하한 adc 도달, 중단)"); return; }
    if (target > us && adc > ADC_HI) { Serial.println("  (상한 adc 도달, 중단)"); return; }
    setUs(us + ((target > us) ? STEP_US : -STEP_US));
    delay(30);
  }
  delay(600);
}

// 위로 올리며 adc가 TARGET 이상이 되는 첫 us
int searchUp() {
  slowTo(US_MIN);
  while (us < US_MAX) {
    setUs(us + STEP_US);
    delay(SETTLE_MS);
    int adc = readAdc();
    Serial.print("UP   us="); Serial.print(us); Serial.print("  adc="); Serial.println(adc);
    if (adc >= TARGET) return us;
    if (adc > ADC_HI) break;
  }
  return -1;
}

// 아래로 내리며 adc가 TARGET 이하가 되는 첫 us
int searchDown() {
  slowTo(US_MAX);
  while (us > US_MIN) {
    setUs(us - STEP_US);
    delay(SETTLE_MS);
    int adc = readAdc();
    Serial.print("DOWN us="); Serial.print(us); Serial.print("  adc="); Serial.println(adc);
    if (adc <= TARGET) return us;
    if (adc < ADC_LO) break;
  }
  return -1;
}

void setup() {
  Serial.begin(115200);
  sv.attach(SERVO_PIN);
  setUs(US_START);
  delay(2500);
  Serial.println("start: center search");

  long sum = 0;
  int cnt = 0;
  for (int r = 0; r < ROUNDS; r++) {
    int a = searchUp();
    int b = searchDown();
    Serial.print("round "); Serial.print(r);
    Serial.print("  UP="); Serial.print(a);
    Serial.print("  DOWN="); Serial.println(b);
    if (a > 0 && b > 0) { sum += a + b; cnt += 2; }
  }

  if (cnt == 0) {
    Serial.println("실패: 목표에 도달하지 못함 (범위나 배선 확인)");
    return;
  }
  int mid = (int)(sum / cnt);
  Serial.print("center candidate us="); Serial.println(mid);
  slowTo(mid);
  Serial.println("hold at center candidate");
}

void loop() {
  Serial.print("hold us="); Serial.print(us);
  Serial.print("  adc="); Serial.println(readAdc());
  delay(1000);
}
