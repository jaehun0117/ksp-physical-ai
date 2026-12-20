// 스로틀 링크: PC가 목표 스로틀(0~1000, 천분율)을 보내면 서보+슬라이드 되먹임으로 그 위치를 맞추고,
// 슬라이드의 실제 값(adc)을 50 Hz로 PC에 보낸다. 제어 로직은 slide_step_ctl 동결본(TOL=20, KICK=0, FF)과 같다.
//
// 배선: 서보 신호 D9 / 슬라이드 OUT A0, VCC Uno 5V, GND 공통 / 시리얼 115200
// 전원: 6V 어댑터는 서보에만. Uno의 DC 소켓, 5V, VIN에 연결하지 말 것. 어댑터는 업로드 뒤에 꽂을 것.
//
// PC -> Uno (한 줄 한 명령, 줄바꿈으로 끝):
//   T500   목표 스로틀 500 (0~1000). 명령을 받을 때마다 감시 타이머가 초기화됨
//   P      생존 신호(목표는 그대로)
//   Z      스로틀 0으로 바로 이동
//   L250   스로틀 0에 해당하는 adc (100~900). 조립이 바뀌면 다시 정할 것
//   H850   스로틀 1에 해당하는 adc (L보다 100 이상 커야 함)
//   I      설정 출력
//   O      원점 대기: 되먹임을 끄고 서보를 스로틀 0 위치(약 1324 µs)에 고정. 포크를 끼우고 빼기 좋은 상태.
//          T 또는 Z 를 받으면 되먹임이 다시 켜진다. 전원을 켜거나 시리얼을 열 때도 이 상태로 시작한다.
// Uno -> PC:
//   # ...                     설명/설정 줄
//   D <ms> <adc> <목표adc> <서보us>   20 ms마다 한 줄. adc는 슬라이드 현재 값(4회 평균)
//
// 감시: 1.5초 동안 아무 명령도 없으면 스로틀 0으로 이동하고 "# watchdog"을 한 번 출력.

#include <Servo.h>

// ===== 설정 (slide_step_ctl 과 같은 측정값) =====
const int   SERVO_PIN  = 9;
const int   SLIDE_PIN  = A0;
const float SLOPE      = 3.5;    // 카운트/µs
const int   ADC_REF    = 550;
const int   US_REF     = 1410;
const int   US_MIN     = 1320;   // 서보 µs 안전 범위
const int   US_MAX     = 1545;
const int   ADC_LIM_LO = 150;
const int   ADC_LIM_HI = 880;

// ===== 제어 파라미터 (동결본) =====
const float KI         = 0.5;
const float MAX_STEP   = 40.0;
int         TOL        = 20;
const int   WAIT_CYC   = 4;
const float KICK       = 0.0;
const float MIN_STEP   = 3.0;
const int   WAIT_SMALL = 1;
const int   FF_MIN     = 40;
const unsigned long CTRL_MS = 20;
const unsigned long WATCHDOG_MS = 1500;

// ===== 스로틀 <-> adc 대응 (기본값. 조립에 맞게 L, H 명령으로 바꿈) =====
// US_MIN~US_MAX 로 도달 가능한 adc 는 대략 235~1020 이므로, 양 끝에 여유를 두고 250~850 으로 시작한다.
int thrLoAdc = 250;   // 스로틀 0
int thrHiAdc = 850;   // 스로틀 1

Servo sv;
float usCmd = US_REF;
int   target = ADC_REF;
int   waitCnt = 0;
int   lastDir = 0;
unsigned long lastCmdMs = 0;
bool  wdFired = false;
bool  holdHome = true;   // true 면 되먹임·감시 없이 원점에 고정

char  line[16];
int   lineLen = 0;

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

void control(int adcNow) {
  if (waitCnt > 0) { waitCnt--; return; }
  int err = target - adcNow;
  if (abs(err) <= TOL) return;
  float d = KI * err / SLOPE;
  if (fabs(d) < MIN_STEP) d = (d > 0) ? MIN_STEP : -MIN_STEP;
  if (d >  MAX_STEP) d =  MAX_STEP;
  if (d < -MAX_STEP) d = -MAX_STEP;
  int dir = (d > 0) ? 1 : -1;
  if (lastDir != 0 && dir != lastDir) d += dir * KICK;
  lastDir = dir;
  writeUs(usCmd + d);
  waitCnt = (fabs(d) > 5.0) ? WAIT_CYC : WAIT_SMALL;
}

// 목표 adc 를 바꾼다. 이전 목표에서 크게(FF_MIN 이상) 바뀔 때만 FF 로 서보를 미리 보내고 제어기를 잠시 쉰다.
void applyTarget(int t) {
  t = clampi(t, ADC_LIM_LO, ADC_LIM_HI);
  bool big = abs(t - target) >= FF_MIN;
  target = t;
  if (big) {
    float nu = ffUs(target);
    lastDir = (nu > usCmd) ? 1 : -1;
    writeUs(nu);
    waitCnt = WAIT_CYC + 3;
  }
}

int thrToAdc(int permille) {
  permille = clampi(permille, 0, 1000);
  return thrLoAdc + (int)((long)(thrHiAdc - thrLoAdc) * permille / 1000);
}

// 원점 대기: 되먹임을 끄고 서보를 스로틀 0 위치에 고정한다(슬라이드를 손으로 움직여도 서보는 따라가지 않는다).
void goHome() {
  holdHome = true;
  target = thrToAdc(0);
  writeUs(ffUs(target));
  waitCnt = 0;
  lastDir = 0;
}

void printCfg() {
  Serial.print(F("# throttle_link v1 lo=")); Serial.print(thrLoAdc);
  Serial.print(F(" hi=")); Serial.print(thrHiAdc);
  Serial.print(F(" tol=")); Serial.println(TOL);
}

void handleLine() {
  line[lineLen] = 0;
  if (lineLen == 0) return;
  char c = line[0];
  long v = atol(line + 1);
  lastCmdMs = millis();
  wdFired = false;
  if (c == 'T') {
    holdHome = false;
    applyTarget(thrToAdc((int)v));
  } else if (c == 'P') {
    // 생존 신호만
  } else if (c == 'Z') {
    holdHome = false;
    applyTarget(thrToAdc(0));
  } else if (c == 'O') {
    goHome();
  } else if (c == 'L') {
    if (v >= 100 && v <= thrHiAdc - 100) { thrLoAdc = (int)v; printCfg(); } else Serial.println(F("# L 범위 오류"));
  } else if (c == 'H') {
    if (v <= 900 && v >= thrLoAdc + 100) { thrHiAdc = (int)v; printCfg(); } else Serial.println(F("# H 범위 오류"));
  } else if (c == 'I') {
    printCfg();
  } else {
    Serial.println(F("# 알 수 없는 명령"));
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      handleLine();
      lineLen = 0;
    } else if (lineLen < (int)sizeof(line) - 1) {
      line[lineLen++] = (char)ch;
    } else {
      lineLen = 0;   // 너무 긴 줄은 버림
    }
  }
}

void setup() {
  Serial.begin(115200);
  sv.attach(SERVO_PIN);
  writeUs(US_REF);
  lastCmdMs = millis();
  goHome();                   // 시작하면 스로틀 0 위치에 서보를 고정(되먹임은 T/Z 를 받아야 켜짐)
  printCfg();
}

void loop() {
  static unsigned long tc = 0;
  readSerial();
  unsigned long now = millis();
  if (now - tc >= CTRL_MS) {
    tc += CTRL_MS;
    if (now - tc > 5 * CTRL_MS) tc = now;   // 많이 밀렸으면 따라잡지 않고 다시 맞춤
    if (!holdHome && !wdFired && now - lastCmdMs > WATCHDOG_MS) {
      applyTarget(thrToAdc(0));
      wdFired = true;
      Serial.println(F("# watchdog"));
    }
    int adc = avgAdc4();
    if (!holdHome) control(adc);
    Serial.print(F("D ")); Serial.print(now);
    Serial.print(' '); Serial.print(adc);
    Serial.print(' '); Serial.print(target);
    Serial.print(' '); Serial.println((int)(usCmd + 0.5));
  }
}
