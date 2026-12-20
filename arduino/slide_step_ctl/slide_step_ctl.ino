// 센서 피드백 제어 + 계단 응답 측정
// 서보 신호 D9 / 슬라이드 OUT A0, VCC 5V, GND / 시리얼 115200 (줄바꿈 아무거나)
//
// 시리얼 명령(한 글자):
//   o      열린 루프 계단 시험 : 서보 µs를 계단으로 바꿔 지연/이동 속도 측정 (제어기 없음)
//   c      닫힌 루프 계단 시험 (FF 켬) : 목표 adc를 계단으로 바꾸고 제어기가 따라가는 응답 측정
//   d      닫힌 루프 계단 시험 (FF 끔) : 같은 시험, 제어기만으로 이동
//   t12    허용 오차(TOL)를 12카운트로 바꿈 (3~60)
//   k7     방향 전환 때 더 미는 양(KICK)을 7µs로 바꿈 (0~20)
//   h600   목표 adc 600으로 제어기를 계속 돌리며 1초마다 상태 출력 (아무 글자나 보내면 종료)
//
// 주의: 서보가 슬라이드 전 구간을 크게 움직입니다. 팔과 포크가 줄기에 제대로 끼워진 상태에서,
//       어댑터를 꽂기 전에 업로드하세요. 이상하면 어댑터부터 뽑으세요.

#include <Servo.h>

// ===== 설정: 조립이 바뀌면 다시 재서 고치세요 =====
const int   SERVO_PIN  = 9;
const int   SLIDE_PIN  = A0;
const float SLOPE      = 3.5;    // 카운트/µs  (측정값 3.5)
const int   ADC_REF    = 550;    // 이 adc 에서
const int   US_REF     = 1410;   // 서보가 이 µs 였음 (측정: UP 1415, DN 1405의 평균)
const int   US_MIN     = 1320;   // 서보 µs 안전 범위
const int   US_MAX     = 1545;
const int   ADC_LIM_LO = 150;    // 목표 adc 허용 범위 (슬라이드 끝 멈쇠 보호)
const int   ADC_LIM_HI = 880;

// ===== 제어 파라미터 =====
const float KI         = 0.5;    // 1이면 오차를 한 번에 전부 보정 (작을수록 안전)
const float MAX_STEP   = 40.0;   // 20 ms 한 번에 바꿀 수 있는 최대 µs
int         TOL        = 20;     // 목표 +-이 값(카운트) 안이면 서보를 건드리지 않음 (20 ~ 0.043). 't12' 명령으로 바꿈
const int   WAIT_CYC   = 4;      // 서보를 움직인 뒤 기다릴 제어 주기 수 (지연 때문에 과보정 방지)
const unsigned long CTRL_MS = 20;
float       KICK       = 0.0;    // 방향이 바뀔 때 유격을 한 번에 넘기려고 더 미는 양(µs). 'k7' 명령으로 바꿈 (측정 유격 약 9.5µs)
const float MIN_STEP   = 3.0;    // 오차가 TOL 밖이면 최소 이만큼(µs)은 움직임
const int   WAIT_SMALL = 1;      // 작은 보정 뒤 기다릴 주기 수
const int   FF_MIN     = 40;     // 목표가 이만큼(카운트) 이상 바뀔 때만 FF 점프

// ===== 측정 설정 =====
const int           N         = 400;    // 샘플 수
const int           PRE       = 25;     // 계단 이전 샘플 수
const unsigned long SAMPLE_US = 2000;   // 샘플 간격 2 ms (창 길이 0.8 s)
const int           SETTLE_MS = 2000;   // 계단 전 안정화 시간

Servo sv;
float usCmd = US_REF;
int   target = ADC_REF;
int   waitCnt = 0;
int   lastDir = 0;
bool  useFF = true;
uint16_t buf[N];

int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

int ffUs(int adc) { return (int)(US_REF + (adc - ADC_REF) / SLOPE + 0.5); }

void writeUs(float u) {
  if (u < US_MIN) u = US_MIN;
  if (u > US_MAX) u = US_MAX;
  usCmd = u;
  sv.writeMicroseconds((int)(u + 0.5));
}

int avgAdc4() {
  long s = 0;
  for (int i = 0; i < 4; i++) s += analogRead(SLIDE_PIN);
  return (int)(s / 4);
}

// 제어 한 번 (CTRL_MS 마다 호출). adcNow: 최근 adc 평균
void control(int adcNow) {
  if (waitCnt > 0) { waitCnt--; return; }
  int err = target - adcNow;
  if (abs(err) <= TOL) return;
  float d = KI * err / SLOPE;
  if (fabs(d) < MIN_STEP) d = (d > 0) ? MIN_STEP : -MIN_STEP;
  if (d >  MAX_STEP) d =  MAX_STEP;
  if (d < -MAX_STEP) d = -MAX_STEP;
  int dir = (d > 0) ? 1 : -1;
  if (lastDir != 0 && dir != lastDir) d += dir * KICK;   // 방향 전환: 유격을 넘기는 만큼 더 밀기
  lastDir = dir;
  writeUs(usCmd + d);
  waitCnt = (fabs(d) > 5.0) ? WAIT_CYC : WAIT_SMALL;
}

void setTarget(int t) {
  target = clampi(t, ADC_LIM_LO, ADC_LIM_HI);
}

// 목표를 바꾼다. 변화가 크면 FF로 서보를 미리 보내고 제어기를 잠시 쉰다.
void applyTarget(int t, int adcNow) {
  setTarget(t);
  if (useFF && abs(target - adcNow) >= FF_MIN) {
    float nu = ffUs(target);
    int dir = (nu > usCmd) ? 1 : -1;
    lastDir = dir;
    writeUs(nu);
    waitCnt = WAIT_CYC + 3;
  } else {
    waitCnt = 0;
  }
}

// 값 v 로 이동해서 ms 동안 유지. closed=true 면 목표 adc, false 면 서보 µs
void settleAt(bool closed, int v, unsigned long ms) {
  if (closed) {
    applyTarget(v, avgAdc4());
  } else {
    writeUs(clampi(v, US_MIN, US_MAX));
  }
  unsigned long t0 = millis(), tc = millis();
  while (millis() - t0 < ms) {
    if (closed && millis() - tc >= CTRL_MS) { tc += CTRL_MS; control(avgAdc4()); }
  }
}

void summarize(bool closed, int from, int to) {
  float b = 0, f = 0;
  for (int i = 0; i < PRE - 2; i++) b += buf[i];
  b /= (PRE - 2);
  for (int i = N - 40; i < N; i++) f += buf[i];
  f /= 40.0;
  float delta = f - b;
  float ad = fabs(delta);
  Serial.print(F("  base=")); Serial.print(b, 0);
  Serial.print(F(" final=")); Serial.print(f, 0);
  Serial.print(F(" delta=")); Serial.println(delta, 0);
  if (ad < 40) { Serial.println(F("  (계단이 작아서 지연/시간 요약 생략: 원자료로 보세요)")); }
  else {
    float sg = (delta > 0) ? 1.0 : -1.0;
    float thr0 = max(15.0, 0.05 * ad);
    int iDel = -1, i10 = -1, i90 = -1;
    for (int i = PRE; i < N; i++) {
      float p = sg * (buf[i] - b);
      if (iDel < 0 && p > thr0) iDel = i;
      if (i10 < 0 && p >= 0.1 * ad) i10 = i;
      if (i90 < 0 && p >= 0.9 * ad) i90 = i;
    }
    float over = 0;
    for (int i = PRE; i < N; i++) {
      float e = sg * (buf[i] - f);
      if (e > over) over = e;
    }
    float band = closed ? TOL : max((float)TOL, 0.05f * ad);
    int iLast = -1;
    for (int i = PRE; i < N; i++) if (fabs(buf[i] - f) > band) iLast = i;
    Serial.print(F("  delay_ms="));
    if (iDel >= 0) Serial.print((iDel - PRE) * (SAMPLE_US / 1000.0), 0); else Serial.print(F("N/A"));
    Serial.print(F("  t10_ms="));
    if (i10 >= 0) Serial.print((i10 - PRE) * (SAMPLE_US / 1000.0), 0); else Serial.print(F("N/A"));
    Serial.print(F("  t90_ms="));
    if (i90 >= 0) Serial.print((i90 - PRE) * (SAMPLE_US / 1000.0), 0); else Serial.print(F("N/A"));
    Serial.print(F("  overshoot="));
    Serial.print(over, 0);
    Serial.print(F("  settle_ms="));
    if (iLast < 0) Serial.print(0);
    else if (iLast >= N - 40) Serial.print(F("미수렴(창 끝까지 오차 밖)"));
    else Serial.print((iLast + 1 - PRE) * (SAMPLE_US / 1000.0), 0);
    Serial.println();
    if (i10 >= 0 && i90 > i10) {
      float rate = 0.8 * ad / ((i90 - i10) * (SAMPLE_US / 1e6));   // 카운트/초
      Serial.print(F("  속도(10~90%)=")); Serial.print(rate, 0);
      Serial.print(F(" 카운트/s  -> 전 구간(926카운트) 이동 약 "));
      Serial.print(926.0 / rate, 2); Serial.println(F(" s"));
    }
  }
  if (closed) {
    Serial.print(F("  목표=")); Serial.print(to);
    Serial.print(F("  최종오차(final-목표)=")); Serial.println(f - to, 0);
  }
}

// 한 번의 계단: from 에서 안정화한 뒤 to 로 계단. 원자료를 출력
void runStep(bool closed, int from, int to, int idx) {
  // 열린 루프에서는 같은 방향에서 접근해 유격 방향을 맞춘다
  if (!closed) {
    int pre = (to > from) ? from - 40 : from + 40;
    settleAt(false, pre, 1200);
  }
  settleAt(closed, from, SETTLE_MS);

  unsigned long next = micros();
  for (int i = 0; i < N; i++) {
    while ((long)(micros() - next) < 0) { }
    next += SAMPLE_US;
    if (i == PRE) {
      if (closed) { applyTarget(to, (buf[i - 1] + buf[i - 2] + buf[i - 3] + buf[i - 4]) / 4); }
      else writeUs(clampi(to, US_MIN, US_MAX));
    }
    buf[i] = analogRead(SLIDE_PIN);
    if (closed && (i % 10) == 0 && i >= 3) {
      int a = (buf[i] + buf[i - 1] + buf[i - 2] + buf[i - 3]) / 4;
      control(a);
    }
  }

  Serial.print(F("STEP ")); Serial.print(idx);
  Serial.print(closed ? F(" closed ") : F(" open "));
  Serial.print(from); Serial.print(F(" -> ")); Serial.print(to);
  Serial.print(F("  (단위: ")); Serial.print(closed ? F("목표 adc") : F("서보 us"));
  Serial.println(F(", 샘플 간격 2ms, 계단은 25번째 샘플)"));
  for (int i = 0; i < N; i += 10) {
    Serial.print(i); Serial.print(':');
    for (int j = 0; j < 10 && i + j < N; j++) { Serial.print(' '); Serial.print(buf[i + j]); }
    Serial.println();
  }
  summarize(closed, from, to);
}

void openLoopTests() {
  Serial.println(F("== 열린 루프 계단 시험 시작 =="));
  runStep(false, 1370, 1490, 1);
  runStep(false, 1490, 1370, 2);
  runStep(false, 1420, 1440, 3);
  runStep(false, 1440, 1420, 4);
  Serial.println(F("== 끝 =="));
}

void closedLoopTests(bool ff) {
  useFF = ff;
  Serial.print(F("== 닫힌 루프 계단 시험 시작 (FF "));
  Serial.print(ff ? F("켬") : F("끔"));
  Serial.println(F(") =="));
  runStep(true, 400, 750, 1);
  runStep(true, 750, 400, 2);
  runStep(true, 550, 600, 3);
  runStep(true, 600, 550, 4);
  runStep(true, 550, 570, 5);
  runStep(true, 570, 550, 6);
  Serial.println(F("== 끝 =="));
}

void holdMode(int tgt) {
  useFF = true;
  applyTarget(tgt, avgAdc4());
  Serial.print(F("hold 목표 adc=")); Serial.println(target);
  unsigned long tc = millis(), tp = millis();
  while (true) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); break; }
    if (millis() - tc >= CTRL_MS) { tc += CTRL_MS; control(avgAdc4()); }
    if (millis() - tp >= 1000) {
      tp += 1000;
      Serial.print(F("  adc=")); Serial.print(avgAdc4());
      Serial.print(F("  us=")); Serial.println((int)(usCmd + 0.5));
    }
  }
  Serial.println(F("hold 종료"));
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(200);
  sv.attach(SERVO_PIN);
  writeUs(US_REF);
  delay(2000);
  Serial.println(F("준비됨(v3 동결: KICK=0, TOL=20). o / c(FF 켬) / d(FF 끔) / h600 / t12(TOL) / k7(KICK)"));
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'o') openLoopTests();
  else if (c == 'c') closedLoopTests(true);
  else if (c == 'd') closedLoopTests(false);
  else if (c == 't') { int v = Serial.parseInt(); if (v >= 3 && v <= 60) { TOL = v; Serial.print(F("TOL=")); Serial.println(TOL); } else Serial.println(F("TOL은 3~60")); }
  else if (c == 'k') { int v = Serial.parseInt(); if (v >= 0 && v <= 20) { KICK = v; Serial.print(F("KICK=")); Serial.println(KICK, 0); } else Serial.println(F("KICK은 0~20")); }
  else if (c == 'h') { int v = Serial.parseInt(); holdMode(v > 0 ? v : ADC_REF); }
}
