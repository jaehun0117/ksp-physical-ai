#!/usr/bin/env python3
"""스로틀 링크: 아두이노(Uno)-제어계-KSP 연결 시험.

흐름 (PC 중계 방식):
  이 스크립트가 목표 스로틀(0~1)을 정함
    -> 시리얼로 Uno에 전송 (T<천분율>)
    -> Uno가 서보로 슬라이드를 밀어 그 자리에 맞춤 (슬라이드 값 되먹임, arduino/throttle_link)
    -> Uno가 슬라이드의 실제 값(adc)을 50 Hz로 되돌려 줌
    -> 이 스크립트가 그 값을 스로틀로 환산해 kRPC로 KSP 스로틀에 넣음
  즉 KSP가 받는 스로틀은 "슬라이드가 실제로 있는 위치"이며, 서보·팔·슬라이드 유격이 모두 포함된다.

모드:
  rule  규칙 기반 시간표. 예: --sched "0:0,3:1.0,8:0.5,13:0.8,18:0.3,23:0"  (초:스로틀, 다음 항목까지 유지)
  twr   추중비(TWR) 되먹임. 목표 TWR을 --twr 로 지정. TWR = 현재 추력 / (질량 x 중력 가속도)

시험 전 준비 (발사대 위 정적 시험):
  - 로켓을 발사대에 두고, 첫 단 엔진은 사용자가 직접 켠다(스페이스). 이 스크립트는 점화하지 않는다.
  - 시험 중 키보드로 스로틀(Shift/Ctrl, Z/X)과 SAS를 건드리지 않는다. 이 스크립트가 스로틀을 계속 덮어쓴다.
  - 어댑터(6V)는 서보에만. Uno의 DC 소켓/5V/VIN에 연결 금지.
  - Ctrl+C, 오류, 시간 종료 때는 스로틀 0을 보내고 KSP 스로틀도 0으로 만든다.

실행 예:
  python scripts/throttle_link.py --port COM3 --mode rule
  python scripts/throttle_link.py --port COM3 --mode twr --twr 1.5
  python scripts/throttle_link.py --sim --mode twr --twr 1.5      # 장치 없이 논리만 시험(가짜 Uno/KSP)
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

ADC_REF, US_REF, SLOPE = 550, 1410, 3.5   # arduino/throttle_link 와 같은 측정값


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


# ---------------------------------------------------------------- Uno 쪽
class UnoLink:
    """실제 Uno. 별도 스레드가 시리얼 줄을 읽어 마지막 값을 보관한다."""

    def __init__(self, port, baud=115200):
        import serial  # pip install pyserial
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.lo, self.hi = 250, 850
        self.adc = None
        self.target_adc = None
        self.us = None
        self.t_ms = None
        self.notes = []
        self._lock = threading.Lock()
        self._run = True
        self._th = threading.Thread(target=self._reader, daemon=True)
        self._th.start()
        time.sleep(2.0)            # Uno는 시리얼을 열면 재시작한다
        self.send("I")

    def _reader(self):
        buf = b""
        while self._run:
            try:
                buf += self.ser.read(256)
            except Exception:
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                s = raw.decode("utf-8", "ignore").strip()
                if s.startswith("D "):
                    p = s.split()
                    if len(p) == 5:
                        try:
                            with self._lock:
                                self.t_ms, self.adc, self.target_adc, self.us = (int(p[1]), int(p[2]), int(p[3]), int(p[4]))
                        except ValueError:
                            pass
                elif s.startswith("#"):
                    self.notes.append(s)
                    if "lo=" in s and "hi=" in s:
                        try:
                            kv = dict(x.split("=") for x in s.split() if "=" in x)
                            with self._lock:
                                self.lo, self.hi = int(kv["lo"]), int(kv["hi"])
                        except (ValueError, KeyError):
                            pass

    def send(self, text):
        self.ser.write((text + "\n").encode())

    def set_throttle(self, thr):
        self.send("T%d" % int(round(clamp(thr, 0.0, 1.0) * 1000)))

    def read(self):
        with self._lock:
            return self.adc, self.target_adc, self.us

    def close(self):
        try:
            self.send("Z")
            time.sleep(0.2)
        finally:
            self._run = False
            self.ser.close()


# ---------------------------------------------------------------- 가짜 장치 (논리 시험용)
class FakeWorld:
    """가짜 Uno + 서보/슬라이드 + 가짜 발사대 로켓. 측정값(지연 35 ms, 전 구간 약 0.25초, 유격 10 µs)을 흉내 낸다.
    Uno 쪽 제어 로직은 arduino/throttle_link.ino 와 같은 규칙을 파이썬으로 옮긴 것이다(하드웨어 검증 아님)."""

    def __init__(self, mass=20000.0, tmax=400e3, isp=280.0, engines_on=True, seed=0):
        import random
        self.rng = random.Random(seed)
        self.t = 0.0
        # Uno
        self.lo, self.hi = 250, 850
        self.us_cmd = float(US_REF)
        self.target = ADC_REF
        self.wait = 0
        self.tol = 20
        self.last_cmd_t = 0.0
        self.last_ctrl_t = 0.0
        self.ff_applied(self.lo)
        # 서보/슬라이드
        self.hist = [(0.0, float(US_REF))]
        self.servo_us = float(US_REF)
        self.slide_us = float(US_REF)
        self.hb = 5.0                   # 유격 반폭(µs)
        self.slew = 1100.0              # µs/s (전 구간 약 0.25초)
        self.delay = 0.035
        self.adc = ADC_REF
        # 로켓
        self.mass = mass
        self.tmax = tmax
        self.isp = isp
        self.engines_on = engines_on
        self.mu = 3.5316e12
        self.r = 600000.0
        self.throttle = 0.0

    # --- Uno 제어 (스케치와 같은 규칙)
    @staticmethod
    def _ff_us(adc):
        return int(US_REF + (adc - ADC_REF) / SLOPE + 0.5)

    def write_us(self, u):
        self.us_cmd = clamp(u, 1320.0, 1545.0)

    def ff_applied(self, t):
        t = int(clamp(t, 150, 880))
        big = abs(t - self.target) >= 40
        self.target = t
        if big:
            self.write_us(self._ff_us(t))
            self.wait = 4 + 3

    def thr_to_adc(self, permille):
        permille = int(clamp(permille, 0, 1000))
        return self.lo + int((self.hi - self.lo) * permille / 1000)

    def uno_control(self):
        adc = self.adc
        if self.wait > 0:
            self.wait -= 1
            return
        err = self.target - adc
        if abs(err) <= self.tol:
            return
        d = 0.5 * err / SLOPE
        if abs(d) < 3.0:
            d = 3.0 if d > 0 else -3.0
        d = clamp(d, -40.0, 40.0)
        self.write_us(self.us_cmd + d)
        self.wait = 4 if abs(d) > 5.0 else 1

    # --- 인터페이스
    def send(self, text):
        self.last_cmd_t = self.t
        c, v = text[0], text[1:]
        if c == "T":
            self.ff_applied(self.thr_to_adc(int(v)))
        elif c == "Z":
            self.ff_applied(self.thr_to_adc(0))

    def set_throttle(self, thr):
        self.send("T%d" % int(round(clamp(thr, 0.0, 1.0) * 1000)))

    def read(self):
        return self.adc, self.target, int(self.us_cmd + 0.5)

    def step(self, dt):
        """dt 초만큼 세계를 진행(1 ms 단위)."""
        n = max(1, int(round(dt / 0.001)))
        for _ in range(n):
            self.t += 0.001
            if self.t - self.last_ctrl_t >= 0.020 - 1e-9:
                self.last_ctrl_t += 0.020
                self.uno_control()
            self.hist.append((self.t, self.us_cmd))
            while len(self.hist) > 2 and self.hist[1][0] <= self.t - self.delay:
                self.hist.pop(0)
            want = self.hist[0][1]
            dmax = self.slew * 0.001
            self.servo_us += clamp(want - self.servo_us, -dmax, dmax)
            if self.servo_us > self.slide_us + self.hb:
                self.slide_us = self.servo_us - self.hb
            elif self.servo_us < self.slide_us - self.hb:
                self.slide_us = self.servo_us + self.hb
            self.adc = int(clamp(round(ADC_REF + (self.slide_us - US_REF) * SLOPE + self.rng.uniform(-0.6, 0.6)), 0, 1023))
            thrust = self.throttle * self.tmax if self.engines_on else 0.0
            self.mass -= thrust / (self.isp * 9.80665) * 0.001

    # --- KSP 쪽 흉내
    def ksp_set_throttle(self, x):
        self.throttle = clamp(x, 0.0, 1.0)

    def ksp_state(self):
        thrust = self.throttle * self.tmax if self.engines_on else 0.0
        avail = self.tmax if self.engines_on else 0.0
        return dict(thrust=thrust, avail=avail, mass=self.mass, g=self.mu / self.r ** 2, ksp_thr=self.throttle)

    def close(self):
        self.ksp_set_throttle(0.0)


# ---------------------------------------------------------------- KSP 쪽
class KspReal:
    def __init__(self, name="throttle-link"):
        import krpc
        self.conn = krpc.connect(name=name)
        self.v = self.conn.space_center.active_vessel
        c = self.conn
        self.ctl = self.v.control
        self.s_thrust = c.add_stream(getattr, self.v, "thrust")
        self.s_avail = c.add_stream(getattr, self.v, "available_thrust")
        self.s_mass = c.add_stream(getattr, self.v, "mass")
        orb = self.v.orbit
        self.s_r = c.add_stream(getattr, orb, "radius")
        self.mu = orb.body.gravitational_parameter
        self.s_thr = c.add_stream(getattr, self.ctl, "throttle")

    def set_throttle(self, x):
        self.ctl.throttle = float(clamp(x, 0.0, 1.0))

    def state(self):
        r = self.s_r()
        return dict(thrust=self.s_thrust(), avail=self.s_avail(), mass=self.s_mass(),
                    g=self.mu / (r * r), ksp_thr=self.s_thr())

    def close(self):
        try:
            self.ctl.throttle = 0.0
        finally:
            self.conn.close()


# ---------------------------------------------------------------- 제어/스케줄
def parse_sched(text):
    pts = []
    for item in text.split(","):
        t, v = item.split(":")
        pts.append((float(t), clamp(float(v), 0.0, 1.0)))
    pts.sort()
    if not pts or pts[0][0] > 0:
        pts.insert(0, (0.0, 0.0))
    return pts


def sched_value(pts, t):
    v = pts[0][1]
    for (tt, vv) in pts:
        if t >= tt:
            v = vv
    return v


class TwrPI:
    """추중비 되먹임. 앞먹임(목표 TWR에 해당하는 스로틀) + PI. 이득은 '최대 TWR'로 나눠 로켓이 달라도 비슷하게 동작하게 했다."""

    def __init__(self, kp=0.15, ki=0.15, rate=2.0, i_lim=0.3):
        self.kp, self.ki, self.rate, self.i_lim = kp, ki, rate, i_lim
        self.i = 0.0
        self.u = 0.0

    def step(self, tgt, twr, avail, mass, g, dt):
        if avail <= 1.0 or mass <= 0 or g <= 0:
            self.i = 0.0
            self.u = 0.0
            return 0.0
        twr_max = avail / (mass * g)
        e = tgt - twr
        ff = tgt / twr_max
        p = self.kp * e / twr_max
        raw = ff + p + self.i
        if 0.0 < raw < 1.0:                      # 포화되지 않을 때만 적분
            self.i = clamp(self.i + self.ki * e / twr_max * dt, -self.i_lim, self.i_lim)
        u = clamp(ff + p + self.i, 0.0, 1.0)
        du = clamp(u - self.u, -self.rate * dt, self.rate * dt)
        self.u += du
        return self.u


def adc_to_throttle(adc, lo, hi, cut):
    """슬라이드 값 -> KSP 스로틀. 양 끝 cut 만큼은 0/1로 눌러 끝점을 확실히 한다(게임패드 데드존과 같은 발상)."""
    raw = clamp((adc - lo) / float(hi - lo), 0.0, 1.0)
    return clamp((raw - cut) / (1.0 - 2.0 * cut), 0.0, 1.0)


# ---------------------------------------------------------------- 요약
def summarize(rows, mode, sched=None):
    out = []
    if mode == "rule":
        t = [r["t"] for r in rows]
        cmd = [r["cmd"] for r in rows]
        thr = [r["slide_thr"] for r in rows]
        idx = [0] + [i for i in range(1, len(rows)) if abs(cmd[i] - cmd[i - 1]) > 1e-6 and abs(cmd[i] - cmd[i - 1]) >= 0.1]
        idx = sorted(set(idx))
        for k, i in enumerate(idx[1:], 1):
            j_end = idx[k + 1] if k + 1 < len(idx) else len(rows)
            d = cmd[i] - cmd[i - 1]
            t90 = None
            for j in range(i, j_end):
                if abs(thr[j] - cmd[i]) <= max(0.1 * abs(d), 0.03):
                    t90 = t[j] - t[i]
                    break
            tail = [thr[j] for j in range(max(i, j_end - 10), j_end)]
            fin = sum(tail) / len(tail) if tail else float("nan")
            out.append("단계 t=%.1fs 명령 %.2f->%.2f: 목표의 90%% 안에 도달 %s, 마지막 값 %.3f (오차 %+.3f)" % (
                t[i], cmd[i - 1], cmd[i], ("%.2fs" % t90) if t90 is not None else "못 들어옴", fin, fin - cmd[i]))
    else:
        rows2 = [r for r in rows if r["t"] >= 5.0 and r["twr_tgt"] > 0]
        if rows2:
            e = [r["twr"] - r["twr_tgt"] for r in rows2]
            out.append("TWR 오차(5초 이후, %d점): 평균 |e| %.3f, 최대 |e| %.3f, 평균(편향) %+.3f" % (
                len(e), sum(abs(x) for x in e) / len(e), max(abs(x) for x in e), sum(e) / len(e)))
            cm = [r["cmd"] for r in rows2]
            rev = sum(1 for i in range(2, len(cm)) if (cm[i] - cm[i - 1]) * (cm[i - 1] - cm[i - 2]) < 0 and abs(cm[i] - cm[i - 1]) > 0.004)
            out.append("스로틀 명령 방향 전환 %d회 (많으면 떨림)" % rev)
    return out


# ---------------------------------------------------------------- 메인
def main():
    ap = argparse.ArgumentParser(description="아두이노-제어계-KSP 스로틀 링크 시험")
    ap.add_argument("--port", help="Uno 시리얼 포트 (예: COM3, /dev/ttyACM0)")
    ap.add_argument("--sim", action="store_true", help="가짜 Uno/KSP로 논리만 시험 (장치 불필요)")
    ap.add_argument("--no-ksp", action="store_true", help="Uno만 시험하고 KSP에는 연결하지 않음")
    ap.add_argument("--mode", choices=["rule", "twr"], default="rule")
    ap.add_argument("--sched", default="0:0,3:1.0,8:0.5,13:0.8,18:0.3,23:0", help="rule 모드 시간표 '초:스로틀,...'")
    ap.add_argument("--twr", type=float, default=1.5, help="twr 모드 목표 추중비")
    ap.add_argument("--ramp", type=float, default=3.0, help="twr 모드에서 목표를 0에서 올리는 시간(초)")
    ap.add_argument("--dur", type=float, default=30.0, help="최대 시험 시간(초)")
    ap.add_argument("--kp", type=float, default=0.15, help="TWR 비례 이득 (가짜 시험에서 지연이 클수록 낮은 값이 안전)")
    ap.add_argument("--ki", type=float, default=0.15)
    ap.add_argument("--cut", type=float, default=0.04, help="슬라이드 양 끝 데드존 비율 (0~0.2)")
    ap.add_argument("--dt", type=float, default=0.05, help="루프 주기(초)")
    ap.add_argument("--out", help="CSV 경로 (기본: logs/throttle_<mode>_<시각>.csv)")
    ap.add_argument("--yes", action="store_true", help="시작 전 Enter 확인을 건너뜀")
    ap.add_argument("--home", action="store_true", help="서보를 원점(스로틀 0 위치)에 고정하고 종료. 포크를 끼우고 빼기 좋은 상태")
    a = ap.parse_args()

    if not a.sim and not a.port:
        ap.error("--port 가 필요합니다 (장치 없이 시험하려면 --sim)")
    a.cut = clamp(a.cut, 0.0, 0.2)

    if a.home:
        if a.sim:
            ap.error("--home 은 실제 Uno 에서만 쓸 수 있습니다")
        uno = UnoLink(a.port)
        uno.send("O")
        time.sleep(0.5)
        uno._run = False            # close() 는 Z 를 보내 되먹임을 켜므로 쓰지 않는다
        uno.ser.close()
        print("서보를 원점(스로틀 0 위치)에 고정했습니다. 이제 포크를 끼우거나 빼도 됩니다.")
        print("되먹임은 꺼져 있습니다. 시험은 평소처럼 실행하면 시작할 때 다시 켜집니다.")
        return

    if a.sim:
        world = FakeWorld()
        uno, ksp = world, world
        fake = True
    else:
        uno = UnoLink(a.port)
        ksp = None if a.no_ksp else KspReal()
        fake = False

    pts = parse_sched(a.sched)
    pi = TwrPI(a.kp, a.ki)
    rows = []
    out = a.out or os.path.join("logs", "throttle_%s_%s.csv" % (a.mode, time.strftime("%Y%m%d_%H%M%S")))
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)

    if not a.yes and not fake:
        print("== 준비 확인 ==")
        print("  모드:", a.mode, "| 최대", a.dur, "초 | 출력:", out)
        print("  엔진은 직접 켜 두세요(스페이스). 시험 중 키보드로 스로틀/SAS를 건드리지 마세요.")
        input("  준비되면 Enter (취소: Ctrl+C) ")

    clock0 = time.time()
    last_print = -1.0
    ksp_thr_cmd = 0.0
    try:
        t = 0.0
        while t < a.dur:
            if fake:
                t = world.t
            else:
                t = time.time() - clock0

            # 1) 목표 스로틀 정하기
            if ksp is not None:
                st = ksp.ksp_state() if fake else ksp.state()
            else:
                st = dict(thrust=0.0, avail=0.0, mass=1.0, g=9.81, ksp_thr=0.0)
            twr = st["thrust"] / (st["mass"] * st["g"]) if st["mass"] > 0 else 0.0
            if a.mode == "rule":
                cmd = sched_value(pts, t)
                twr_tgt = 0.0
                if t > pts[-1][0] + 1.0:
                    break
            else:
                twr_tgt = a.twr * clamp(t / a.ramp, 0.0, 1.0) if a.ramp > 0 else a.twr
                cmd = pi.step(twr_tgt, twr, st["avail"], st["mass"], st["g"], a.dt)

            # 2) Uno 로 보내고, 슬라이드가 실제로 있는 값을 읽어 KSP 에 넣기
            uno.set_throttle(cmd)
            adc, tgt_adc, us = uno.read()
            lo, hi = (uno.lo, uno.hi)
            if adc is None:
                slide_thr = 0.0
            else:
                slide_thr = adc_to_throttle(adc, lo, hi, a.cut)
            if ksp is not None:
                if fake:
                    ksp.ksp_set_throttle(slide_thr)
                else:
                    ksp.set_throttle(slide_thr)
            ksp_thr_cmd = slide_thr

            rows.append(dict(t=round(t, 3), mode=a.mode, cmd=round(cmd, 4), adc=adc, uno_target_adc=tgt_adc, servo_us=us,
                             slide_thr=round(slide_thr, 4), ksp_thr=round(st["ksp_thr"], 4), thrust=round(st["thrust"], 1),
                             avail=round(st["avail"], 1), mass=round(st["mass"], 2), g=round(st["g"], 4),
                             twr=round(twr, 4), twr_tgt=round(twr_tgt, 4)))
            if t - last_print >= 1.0:
                last_print = t
                print("t=%5.1fs 명령 %.2f 슬라이드 %.2f (adc %s) KSP스로틀 %.2f TWR %.2f%s" % (
                    t, cmd, slide_thr, adc, st["ksp_thr"], twr, (" 목표 %.2f" % twr_tgt) if a.mode == "twr" else ""))
                if a.mode == "twr" and st["avail"] <= 1.0 and not fake:
                    print("  주의: 가용 추력이 0입니다. 엔진을 켰는지 확인하세요(스페이스).")

            if fake:
                world.step(a.dt)
            else:
                time.sleep(a.dt)
    except KeyboardInterrupt:
        print("\n중단: 스로틀 0으로 마무리합니다.")
    finally:
        try:
            if ksp is not None and not fake:
                ksp.set_throttle(0.0)
        except Exception:
            pass
        try:
            uno.close() if not fake else None
        except Exception:
            pass
        if ksp is not None and not fake:
            try:
                ksp.close()
            except Exception:
                pass

    if rows:
        with open(out, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print("로그 저장:", out, "(%d행)" % len(rows))
        for line in summarize(rows, a.mode, pts):
            print(" ", line)


if __name__ == "__main__":
    main()
