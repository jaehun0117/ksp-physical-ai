"""sim_check.py - vstick.py, stick_test.py, flight_cmd.py 를 가짜 기체로 확인하는 계산 시험 (KSP 불필요)

가짜 기체: 각가속도 = K * p * 명령 (1.5단계 측정값), 점 질량 + 구형 행성(대기 저항 없음), 시간 간격 0.05초.
실제 KSP 의 공기 저항, 지연, 잡음, 질량 중심 이동, 엔진 짐벌은 들어 있지 않다.
논리, 부호 처리, 가상 서보 층의 동작만 확인한다.

사용: python sim_check.py
"""
import contextlib
import io as _io
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vstick as vs  # noqa: E402

MU, RB, ATM = 3.5316e12, 600000.0, 70000.0


def rot(axis, ang):
    a = np.asarray(axis, float)
    n = np.linalg.norm(a)
    if n < 1e-12:
        return np.eye(3)
    a = a / n
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)


class SimShip:
    """자세 + (선택) 궤도 운동. R: 관성계 -> 기체 좌표계. 기체 y축이 코."""

    def __init__(self, s=1.0, p=-1.0, K=(2.85, 5.4, 2.85), dt=0.05, bits_q=1 / 1024, noise=0.002, seed=0,
                 orbit=False):
        self.s, self.p, self.K = s, p, np.array(K)
        self.dt, self.q, self.noise = dt, bits_q, noise
        self.rng = np.random.default_rng(seed)
        self.w = np.zeros(3)
        self.u = np.zeros(3)
        self.ubuf = np.zeros(3)
        self.ut = 0.0
        self._warp = 1
        self.orbit = orbit
        self.auto = False
        self.auto_target = None
        self.fallback_calls = 0
        if not orbit:
            v = self.rng.normal(size=3)
            v /= np.linalg.norm(v)
            self.R = rot(v, self.rng.uniform(0.3, 2.5))
            self.pro = np.array([1.0, 0.0, 0.0])
            self.rad = np.array([0.0, 1.0, 0.0])
        else:
            self.pos = np.array([RB + 80.0, 0.0, 0.0])      # 위 = +x, 북 = +y, 동 = +z
            self.vel = np.array([0.0, 0.0, 0.0])
            up = np.array([1.0, 0.0, 0.0])
            north = np.array([0.0, 1.0, 0.0])
            z = np.cross(north, up)
            self.R = np.vstack([north, up, z])              # 행 = 기체 x, y, z 의 관성계 성분
            self.m, self.m_dry = 20000.0, 5000.0
            self.F, self.isp = 300000.0, 320.0
            self.thr_cmd = 0.0
            self.staged = False
            self.fallback_calls = 0
            self.auto = False
            self.auto_target = None

    # ---- 시간 전진
    def step(self):
        sub = 5
        h = self.dt / sub
        for _ in range(sub):
            ua = self.ubuf
            self.ubuf = self.u
            if self.auto:
                self._autopilot(h)
            else:
                self.w = self.w + self.K * self.p * ua * h
            ang = np.linalg.norm(self.w) * h
            if ang > 0:
                self.R = rot(-self.s * self.w, ang) @ self.R
            if self.orbit:
                self._translate(h)
        self.ut += self.dt
        return self.ut

    def _autopilot(self, h):
        # 비상 대체용 아주 단순한 모델: 코를 목표 쪽으로 천천히 돌리고 각속도는 0
        self.w = np.zeros(3)
        if self.auto_target is not None:
            nose = self.R.T @ np.array([0, 1.0, 0])
            c = np.cross(nose, self.auto_target)
            n = np.linalg.norm(c)
            if n > 1e-9:
                ang = min(math.asin(min(n, 1.0)), 0.5 * h)
                self.R = self.R @ rot(c / n, ang)

    def _translate(self, h):
        r = np.linalg.norm(self.pos)
        acc = -MU / r ** 3 * self.pos
        if self.thr_cmd > 0 and self.staged and self.m > self.m_dry:
            nose = self.R.T @ np.array([0, 1.0, 0])
            F = self.F * self.thr_cmd
            acc = acc + nose * F / self.m
            self.m = max(self.m_dry, self.m - F / (self.isp * 9.80665) * h)
        if np.linalg.norm(self.pos) <= RB + 80.0 and self.vel @ (self.pos / r) < 0 and acc @ (self.pos / r) < 0:
            acc = acc - (acc @ (self.pos / r)) * (self.pos / r)   # 발사대 위
            self.vel = self.vel * 0.0
        self.vel = self.vel + acc * h
        self.pos = self.pos + self.vel * h

    # ---- kRPC 대응
    def w_body(self):
        return tuple(self.w + self.rng.normal(scale=self.noise, size=3))

    def to_body(self, d):
        return tuple(self.R @ np.asarray(d, float))

    def nose_nr(self):
        return tuple(self.R.T @ np.array([0.0, 1.0, 0.0]))

    def prograde_nr(self):
        if self.orbit:
            return vs.unit(tuple(self.vel)) if np.linalg.norm(self.vel) > 1e-3 else self.nose_nr()
        return tuple(self.pro)

    def radial_nr(self):
        return tuple(self.rad) if not self.orbit else vs.unit(tuple(self.pos))

    def srf_to_body(self, d):
        up = self.pos / np.linalg.norm(self.pos)
        north = np.array([0.0, 1.0, 0.0])
        east = np.cross(up, north)
        d_nr = d[0] * up + d[1] * north + d[2] * east
        return tuple(self.R @ d_nr)

    def snapshot(self):
        if self.orbit:
            up = self.pos / np.linalg.norm(self.pos)
            north = np.array([0.0, 1.0, 0.0])
            east = np.cross(up, north)
            U = [tuple(up), tuple(north), tuple(east)]
            vel, pos, tel = tuple(self.vel), tuple(self.pos), self.telemetry()
        else:
            U = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]
            vel, pos, tel = tuple(self.pro), tuple(self.rad), None
        return SimpleNamespace(ut=self.ut, R=[tuple(r) for r in self.R], U=U,
                               w_nr=tuple(self.R.T @ self.w), vel=vel, pos=pos, tel=tel)

    def set_axes(self, pitch, roll, yaw):
        u = np.array([pitch, roll, yaw])
        self.u = np.round(u / self.q) * self.q

    def set_throttle(self, t):
        self.thr_cmd = t

    def activate_next_stage(self):
        self.staged = True

    def flags(self):
        return []

    def diag(self):
        return "가짜 기체"

    def authority(self):
        return None

    def autopilot_steer(self, pitch, heading):
        self.auto = True
        self.fallback_calls += 1
        d = vs.dir_from_pitch_heading(pitch, heading)
        up = self.pos / np.linalg.norm(self.pos)
        north = np.array([0.0, 1.0, 0.0])
        east = np.cross(up, north)
        self.auto_target = d[0] * up + d[1] * north + d[2] * east

    def finish(self):
        self.u = np.zeros(3)
        self.thr_cmd = 0.0

    close = finish

    # ---- 궤도 요소
    def elements(self):
        r = np.linalg.norm(self.pos)
        v2 = float(self.vel @ self.vel)
        eps = v2 / 2 - MU / r
        h = np.cross(self.pos, self.vel)
        hn = np.linalg.norm(h)
        if eps >= 0 or hn < 1e-6:
            if hn < 1e-3 and eps < 0:
                return dict(apo=r - RB, peri=-RB, ecc=1.0, tta=0.0, sma=-1)
            return dict(apo=1e9, peri=-RB, ecc=1.0, tta=1e9, sma=-1)
        a = -MU / (2 * eps)
        evec = np.cross(self.vel, h) / MU - self.pos / r
        e = float(np.linalg.norm(evec))
        apo = a * (1 + e) - RB
        peri = a * (1 - e) - RB
        if e < 1e-6:
            tta = 1e9 if False else 0.0
        else:
            nu = math.acos(clamp1(float(evec @ self.pos) / (e * r)))
            if self.pos @ self.vel < 0:
                nu = 2 * math.pi - nu
            E = 2 * math.atan2(math.sqrt(1 - e) * math.sin(nu / 2), math.sqrt(1 + e) * math.cos(nu / 2))
            M = E - e * math.sin(E)
            n = math.sqrt(MU / a ** 3)
            tta = ((math.pi - M) % (2 * math.pi)) / n
        return dict(apo=apo, peri=peri, ecc=e, tta=tta, sma=a)

    def telemetry(self):
        el = self.elements()
        r = float(np.linalg.norm(self.pos))
        up = self.pos / r
        thrust = self.F if (self.staged and self.m > self.m_dry) else 0.0
        return SimpleNamespace(ut=self.ut, alt=r - RB, speed=float(np.linalg.norm(self.vel)),
                               vspeed=float(self.vel @ up), apo=el["apo"], peri=el["peri"], tta=el["tta"],
                               ecc=el["ecc"], orb_speed=float(np.linalg.norm(self.vel)),
                               mass=self.m, thrust=thrust)

    def burn_info(self):
        el = self.elements()
        return el["apo"], el["sma"], self.isp

    mu = MU
    r_body = RB
    atm = ATM


def clamp1(x):
    return max(-1.0, min(1.0, x))


# ---------------- 시험 1: 가상 서보 층 ----------------
def test_servo():
    ok = True
    # 이상: 그대로 통과
    sv = vs.VirtualServo(ideal=True)
    ok &= abs(sv.step(0.37, 0.0) - 0.37) < 1e-9
    # 지연 + 속도 제한: 0 -> 1 계단. delay 0.1, full_travel 0.4(범위 2 -> 속도 5/s)
    sv = vs.VirtualServo(-1, 1, delay=0.1, full_travel=0.4, backlash=0.0, bits=16)
    t, out = 0.0, []
    while t < 1.0:
        out.append((t, sv.step(1.0, t)))
        t += 0.02
    first = next(tt for tt, y in out if y > 0.05)
    full = next(tt for tt, y in out if y > 0.99)
    print(f"  서보: 계단 응답 첫 움직임 {first:.2f}s (기대 약 0.1), 끝 {full:.2f}s (기대 약 0.1+0.2: 속도 제한 = 범위 2 / 0.4 s = 5/s, 0->1 은 0.2 s)")
    ok &= abs(first - 0.12) < 0.06 and abs(full - 0.3) < 0.06
    # 양자화
    sv = vs.VirtualServo(-1, 1, delay=0.0, full_travel=0.0001, backlash=0.0, bits=4)
    y = sv.step(0.3, 0.0)
    sv_y = sv.step(0.3, 0.1)
    step = 2 / 15
    ok &= abs(((sv_y + 1) / step) - round((sv_y + 1) / step)) < 1e-9
    # 유격: 위로 올린 뒤 같은 값으로 되돌리면 유격만큼 모자란 출력이 남는다
    sv = vs.VirtualServo(-1, 1, delay=0.0, full_travel=0.01, backlash=0.05, bits=16)
    for k in range(20):
        sv.step(0.5, k * 0.02)
    up_out = sv.out
    for k in range(20, 40):
        sv.step(0.5 - 1e-9, k * 0.02)
    print(f"  서보: 유격 상향 출력 {up_out:.3f} (기대 약 0.45)")
    ok &= abs(up_out - 0.45) < 0.01
    return ok


# ---------------- 시험 2: 자세 (stick_test 의 goto) ----------------
def test_attitude(lag="none", ktheta=1.5, bw=None, profs=None, strict=True):
    import stick_test as st
    a = SimpleNamespace(tol=2.0, timeout=25.0, abort_err=120.0)

    class NullW:
        def writerow(self, row):
            pass

    class NullF:
        def flush(self):
            pass

    ok_all = True
    for prof in (profs or (("ideal", "c", "c_hard") if lag == "none" else ("ideal", "c"))):
        n_ok = 0
        n_tot = 0
        times = []
        for s in (1.0, -1.0):
            for p in (-1.0, 1.0):
                for seed in range(2):
                    sim = SimShip(s, p, seed=seed)
                    buf = _io.StringIO()
                    with contextlib.redirect_stdout(buf):
                        cal = vs.calibrate(sim, 0.15)
                    good_cal = cal["s"] == s and cal["p"] == (p, p, p)
                    b = bw if bw is not None else (4.0 if prof != "c_hard" else 2.5)
                    ctl = vs.AttitudeCtl(s=cal["s"], p=cal["p"], K=cal["K"], umax=0.3, bw=b, ktheta=ktheta)
                    cfg = dict(dmin=0.01, dmax=0.10, noise=0.10, seed=seed)
                    panel = vs.StickPanel(prof, sensor=cfg if lag in ("stick", "both") else None)
                    io = vs.LaggedIO(sim, **cfg) if lag in ("state", "both") else sim
                    hold = sim.nose_nr()
                    seq = [lambda: hold, io.prograde_nr, io.radial_nr, io.prograde_nr,
                           lambda: tuple(-x for x in io.prograde_nr())]
                    res = []
                    for i, fn in enumerate(seq):
                        r = st.goto(io, f"t{i}", fn, ctl, panel, a, NullW(), NullF(), prof)
                        res.append(r)
                    n_tot += len(res)
                    n_ok += sum(r["result"] == "도달" for r in res)
                    times += [r["t_reach"] for r in res if r["result"] == "도달"]
                    ok_all &= good_cal
                    if not good_cal:
                        print(f"  보정 불일치 s={s} p={p} -> {cal}")
        print(f"  자세 {prof:<7} 지연={lag:<5} ktheta={ktheta} bw={bw or 4.0}: {n_ok}/{n_tot} 도달, 평균 {np.mean(times) if times else float('nan'):.1f}s")
        if strict and prof in ("ideal", "c"):
            ok_all &= n_ok == n_tot
    return ok_all


# ---------------- 시험 3: 비행 (flight_cmd 의 main 을 가짜 행성에서) ----------------
def test_flight(profile="ideal", lag="none"):
    import flight_cmd as fc
    import vstick
    sim = SimShip(orbit=True, K=(2.85, 5.4, 2.85), seed=1)
    sim.R = sim.R.copy()
    # 가짜 기체를 KrpcIO 대신 쓰도록 바꿔치기
    orig = fc.KrpcIO
    fc.KrpcIO = lambda name: sim
    argv = sys.argv
    sys.argv = ["flight_cmd.py", "--profile", profile, "--log", os.devnull, "--no-fallback", "--lag", lag, "--seed", "3"]
    buf = _io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            fc.main()
    finally:
        fc.KrpcIO = orig
        sys.argv = argv
    out = buf.getvalue()
    el = sim.elements()
    for line in out.strip().splitlines():
        if line.startswith(("결과", "실제", "[")):
            print("  " + line)
    print(f"  최종 궤도: 고점 {el['apo'] / 1000:.1f} km, 근점 {el['peri'] / 1000:.1f} km, 이심률 {el['ecc']:.4f}, 질량 {sim.m:.0f} kg")
    return el["peri"] > ATM + 3000 and abs(el["apo"] - 80000) < 5000


def main():
    results = {}
    print("[1] 가상 서보 층")
    results["서보"] = test_servo()
    print("[2] 자세 제어 + 부호 보정 (s, p 네 조합 x 시드 2, 목표 5개)")
    results["자세"] = test_attitude()
    print("[3] 발사~원형 궤도 (대기 저항 없는 가짜 행성)")
    for prof in ("ideal", "c"):
        print(f" 프로필 {prof}")
        results[f"비행-{prof}"] = test_flight(prof)
    print("[4] 센서 지연 0.01~0.1 s 무작위 + 값 ±10% (stick=조이스틱 센서->KSP, state=기체 상태 읽기)")
    print(" (기본 이득 ktheta 1.5, bw 4.0: 참고용, 통과 기준 아님)")
    for lag in ("stick", "state", "both"):
        test_attitude(lag, strict=False)
    print(" (낮춘 이득 ktheta 0.8, bw 2.5: 통과 기준)")
    for lag in ("stick", "state", "both"):
        results[f"자세-{lag}-낮은이득"] = test_attitude(lag, ktheta=0.8, bw=2.5, profs=("ideal", "c"))
    for lag in ("stick", "state", "both"):
        print(f" 비행 지연={lag}")
        results[f"비행-{lag}"] = test_flight("c", lag)
    print("\n결과:", {k: ("통과" if v else "실패") for k, v in results.items()})
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
