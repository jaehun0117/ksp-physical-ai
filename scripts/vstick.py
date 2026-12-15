"""vstick.py - 가상 조이스틱 공용 부품 (stick_test.py 와 flight_cmd.py 가 함께 씁니다)

들어 있는 것
  VirtualServo / StickPanel : 서보가 스틱을 움직일 때의 불완전함을 소프트웨어로 흉내냄
                              (지연 -> 속도 제한 -> 유격 -> 양자화). 1.5단계 C.
  AttitudeCtl               : 목표 방향 -> 피치/롤/요 축 명령. 각도 오차 -> 목표 각속도 -> 축 명령의 2중 루프.
                              축 이득을 (가용 토크 / 관성모멘트)로 보정해 기체가 달라져도 대역폭을 맞춘다.
  calibrate                 : 짧은 펄스로 축별 부호(p), 좌표계 손잡이 부호(s), 축 가속도(K)를 측정
  StickSensor / LaggedIO    : 센서 지연(무작위)과 값 오차(±%)를 넣는 시험용 층
  Watchdog                  : 자세가 계속 틀어지면 알린다(비행 스크립트가 자동 조종으로 넘기는 데 씀)
  KrpcIO                    : kRPC 연결. autopilot/SAS 없이 control.pitch/roll/yaw/throttle 만 쓴다.

값의 출처 구분
  [측정] 1.5단계 시험에서 궤도 위 약 2 t 기체로 측정: K = 피치 2.85, 롤 5.4, 요 2.85 rad/s^2 (명령 1.0당),
         +명령은 세 축 모두 음(-)의 각속도, 부호 보정 s=+1, p=-1
  [임의] 서보 불완전함의 기본값(지연 0.1 s 등)은 실제 서보를 잰 값이 아니라 임의로 정한 값
  [미확인] kRPC 쪽 속성(available_torque, moment_of_inertia 의 축 순서 등)은 문서 기억 기준이며
           이 프로젝트에서 실제로 확인하지 않았다. stick_test.py 가 측정 K 와 나란히 출력해 비교한다.
"""
import math
import random
import time
from collections import deque
from types import SimpleNamespace

N = (0.0, 1.0, 0.0)  # 기체 좌표계에서 코(앞) 방향. 축: x=피치, y=롤, z=요 (1.5단계 축 시험으로 확인)


# ---------------- 벡터 도구 ----------------
def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return (a[0] / n, a[1] / n, a[2] / n) if n > 1e-12 else (0.0, 1.0, 0.0)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def dir_from_pitch_heading(pitch_deg, heading_deg):
    """지면 기준 좌표계(x=위, y=북, z=동)에서 본 방향 벡터. 피치 90=수직, 방위 90=동쪽."""
    p = math.radians(pitch_deg)
    h = math.radians(heading_deg)
    return (math.sin(p), math.cos(p) * math.cos(h), math.cos(p) * math.sin(h))


# ---------------- 가상 서보 층 (1.5단계 C) ----------------
PROFILES = {
    "ideal": dict(ideal=True),                                                  # 불완전함 없음
    "c": dict(delay=0.10, full_travel=0.40, backlash=0.01, bits=10),            # [임의] 기본
    "c_hard": dict(delay=0.20, full_travel=0.80, backlash=0.03, bits=8),        # [임의] 더 거칠게
}


class VirtualServo:
    """서보 하나. 명령 u가 들어오면 지연 -> 속도 제한 -> 유격 -> 양자화를 거친 값을 돌려준다.

    delay       : 명령이 반영되기까지 걸리는 시간(초)
    full_travel : 가동 범위 전체(hi-lo)를 움직이는 데 걸리는 시간(초). 속도 제한 = (hi-lo)/full_travel
    backlash    : 유격 반폭. 방향을 바꾸면 이 폭만큼 먼저 헛돈다. 움직이는 방향에서는 출력이 명령보다 이만큼 뒤처진다
    bits        : 양자화 비트 수. 단계 수 2^bits - 1
    """

    def __init__(self, lo=-1.0, hi=1.0, delay=0.10, full_travel=0.40, backlash=0.01, bits=10,
                 ideal=False, init=0.0):
        self.lo, self.hi = lo, hi
        self.delay = delay
        self.backlash = backlash
        self.ideal = ideal
        self.rate = (hi - lo) / full_travel if full_travel and full_travel > 0 else None
        self.q = (hi - lo) / (2 ** bits - 1)
        self.init = clamp(init, lo, hi)
        self.buf = deque()
        self.y_rate = self.init
        self.y_play = self.init
        self.out = self.init
        self.t_prev = None

    def step(self, u, t):
        u = clamp(u, self.lo, self.hi)
        if self.ideal:
            self.out = u
            return u
        # 1) 지연: t - delay 이전에 들어온 가장 최근 명령
        self.buf.append((t, u))
        cut = t - self.delay
        while len(self.buf) > 1 and self.buf[1][0] <= cut:
            self.buf.popleft()
        ud = self.buf[0][1] if self.buf[0][0] <= cut else self.init
        # 2) 속도 제한
        dt = 0.0 if self.t_prev is None else max(t - self.t_prev, 0.0)
        self.t_prev = t
        if self.rate is None:
            self.y_rate = ud
        else:
            m = self.rate * dt
            self.y_rate += clamp(ud - self.y_rate, -m, m)
        # 3) 유격
        h = self.backlash
        if self.y_rate > self.y_play + h:
            self.y_play = self.y_rate - h
        elif self.y_rate < self.y_play - h:
            self.y_play = self.y_rate + h
        # 4) 양자화 (lo 를 기준으로 한 격자)
        out = self.lo + round((self.y_play - self.lo) / self.q) * self.q
        self.out = clamp(out, self.lo, self.hi)
        return self.out


class StickSensor:
    """조이스틱 센서 -> 게임패드 -> KSP 경로의 불완전함 (센서 지연·값 오차 시험).

    매 틱마다 지연을 dmin~dmax 사이에서 새로 뽑아, 그만큼 과거의 값을 내보낸다.
    값에는 매 틱 (1 + U(-noise, +noise)) 를 곱한다(곱셈 오차: 0 근처 값은 오차도 작다).
    샘플 시각은 뒤로 가지 않게 한다(이번 틱에 뽑힌 값이 지난 틱 값보다 오래됐으면 지난 값을 유지).
    실제 지연은 게임 틱(약 0.02 s) 단위로만 생긴다: 0.01 s 를 뽑아도 직전 틱 값이 나간다.
    """

    def __init__(self, lo, hi, dmin=0.01, dmax=0.10, noise=0.10, rng=None, init=0.0):
        self.lo, self.hi = lo, hi
        self.dmin, self.dmax, self.noise = dmin, dmax, noise
        self.rng = rng or random.Random()
        self.init = clamp(init, lo, hi)
        self.buf = deque()
        self.last_ts = -math.inf
        self.last_val = self.init
        self.delays = []

    def step(self, u, t):
        self.buf.append((t, u))
        while len(self.buf) > 2 and self.buf[1][0] < t - self.dmax - 0.2:
            self.buf.popleft()
        d = self.rng.uniform(self.dmin, self.dmax)
        pick = None
        for ts, val in reversed(self.buf):
            if ts <= t - d + 1e-9:
                pick = (ts, val)
                break
        if pick is None or pick[0] < self.last_ts:
            ts, val = (self.last_ts, self.last_val)
        else:
            ts, val = pick
        self.last_ts, self.last_val = ts, val
        if ts > -math.inf:
            self.delays.append(t - ts)
        out = val * (1.0 + self.rng.uniform(-self.noise, self.noise))
        return clamp(out, self.lo, self.hi)


class StickPanel:
    """조종석 전체: 피치/롤/요 서보 3개(-1~1)와 스로틀 서보 1개(0~1).
    sensor=dict(dmin, dmax, noise, seed) 를 주면 서보 뒤에 센서 지연·값 오차 단계를 붙인다."""

    def __init__(self, profile="ideal", sensor=None, **override):
        cfg = dict(PROFILES[profile]) if isinstance(profile, str) else dict(profile)
        cfg.update(override)
        self.name = profile if isinstance(profile, str) else "custom"
        self.cfg = cfg
        self.servo = {
            "pitch": VirtualServo(-1.0, 1.0, **cfg),
            "roll": VirtualServo(-1.0, 1.0, **cfg),
            "yaw": VirtualServo(-1.0, 1.0, **cfg),
            "throttle": VirtualServo(0.0, 1.0, **cfg),
        }
        self.sensor = None
        if sensor:
            rng = random.Random(sensor.get("seed"))
            kw = dict(dmin=sensor["dmin"], dmax=sensor["dmax"], noise=sensor["noise"], rng=rng)
            self.sensor = {
                "pitch": StickSensor(-1.0, 1.0, **kw),
                "roll": StickSensor(-1.0, 1.0, **kw),
                "yaw": StickSensor(-1.0, 1.0, **kw),
                "throttle": StickSensor(0.0, 1.0, **kw),
            }

    def _one(self, k, u, t):
        y = self.servo[k].step(u, t)
        return self.sensor[k].step(y, t) if self.sensor else y

    def apply(self, t, pitch, roll, yaw, throttle=None):
        """반환: ((피치, 롤, 요) KSP 에 들어가는 값, 스로틀 값 또는 None)"""
        axes = (self._one("pitch", pitch, t), self._one("roll", roll, t), self._one("yaw", yaw, t))
        th = None if throttle is None else self._one("throttle", throttle, t)
        return axes, th

    def delay_stats(self):
        if not self.sensor:
            return None
        d = self.sensor["pitch"].delays
        return (min(d), sum(d) / len(d), max(d)) if d else None


class LaggedIO:
    """기체 상태 센서(각속도, 자세, 궤도 값)를 늦게·틀리게 읽도록 io 를 감싼다.

    매 틱: io.snapshot() 을 쌓아 두고, 지연을 dmin~dmax 에서 뽑아 그만큼 과거의 스냅샷을 쓴다(시각은 뒤로 가지 않음).
    값 오차: 각속도 각 성분과 궤도·비행 값(고도, 속도, 수직속도, 고점, 근점, 이심률, 고점까지 시간)에
             매 틱 (1 + U(-noise, +noise)) 를 곱한다. 자세(방향)는 늦게만 읽고 크기 오차는 없다(단위 벡터라 % 오차가 정의되지 않음).
    질량·추력·burn_info 는 지연·오차 없이 그대로 읽는다.
    명령(set_axes 등)은 그대로 io 에 전달한다.
    """

    TEL_KEYS = ("alt", "speed", "vspeed", "apo", "peri", "ecc", "tta", "orb_speed")

    def __init__(self, io, dmin=0.01, dmax=0.10, noise=0.10, seed=None):
        self.io = io
        self.dmin, self.dmax, self.noise = dmin, dmax, noise
        self.rng = random.Random(seed)
        first = io.snapshot()
        self.buf = deque([first])
        self.delays = []
        self._use(first)

    def _f(self):
        return 1.0 + self.rng.uniform(-self.noise, self.noise)

    def _use(self, snap, live=None):
        self.cur = snap
        R = snap.R
        w = snap.w_nr
        self._w = tuple(dot(R[i], w) * self._f() for i in range(3))
        if snap.tel is not None:
            t = dict(vars(snap.tel))
            for k in self.TEL_KEYS:
                t[k] = t[k] * self._f()
            if live is not None and live.tel is not None:   # 질량·추력·시각은 지금 값(늦게 읽으면 점화 직후 추력 0으로 보여 단계가 잘못 분리됨)
                for k in ("mass", "thrust", "ut"):
                    t[k] = getattr(live.tel, k)
            self._tel = SimpleNamespace(**t)
        else:
            self._tel = None

    def step(self):
        ut = self.io.step()
        self.buf.append(self.io.snapshot())
        while len(self.buf) > 2 and self.buf[1].ut < ut - self.dmax - 0.2:
            self.buf.popleft()
        d = self.rng.uniform(self.dmin, self.dmax)
        pick = None
        for s in reversed(self.buf):
            if s.ut <= ut - d + 1e-9:
                pick = s
                break
        if pick is None or pick.ut < self.cur.ut:
            pick = self.cur
        self.delays.append(ut - pick.ut)
        self._use(pick, live=self.buf[-1])
        return ut

    def delay_stats(self):
        d = self.delays
        return (min(d), sum(d) / len(d), max(d)) if d else None

    # -- 늦게 읽는 값
    def w_body(self):
        return self._w

    def to_body(self, d):
        R = self.cur.R
        return (dot(R[0], d), dot(R[1], d), dot(R[2], d))

    def srf_to_body(self, d):
        U = self.cur.U
        v = tuple(d[0] * U[0][i] + d[1] * U[1][i] + d[2] * U[2][i] for i in range(3))
        return self.to_body(v)

    def nose_nr(self):
        return tuple(self.cur.R[1])

    def prograde_nr(self):
        return unit(self.cur.vel)

    def radial_nr(self):
        return unit(self.cur.pos)

    def telemetry(self):
        if self._tel is None:
            return self.io.telemetry()
        if self.cur is self.buf[-1] or len(self.buf) == 1:
            # 아직 한 틱도 안 지났으면(시작 직후) 추력·질량은 새로 읽는다
            live = self.io.telemetry()
            t = dict(vars(self._tel))
            t["mass"], t["thrust"] = live.mass, live.thrust
            return SimpleNamespace(**t)
        return self._tel

    # -- 나머지(명령, 정리, 상수)는 그대로
    def __getattr__(self, name):
        return getattr(self.io, name)


def add_lag_args(ap):
    ap.add_argument("--lag", default="none", choices=["none", "stick", "state", "both"],
                    help="지연·오차를 넣을 곳. stick=조이스틱 센서->KSP 입력 경로, state=기체 상태 읽기, both=둘 다")
    ap.add_argument("--lag-min", type=float, default=0.01, help="최소 지연(초)")
    ap.add_argument("--lag-max", type=float, default=0.10, help="최대 지연(초)")
    ap.add_argument("--noise", type=float, default=0.10, help="값 오차 비율(0.10 = ±10%%)")
    ap.add_argument("--seed", type=int, default=None, help="난수 시드(같은 값이면 같은 난수열)")


def lag_cfgs(a):
    """반환: (stick 센서 설정 또는 None, state 설정 또는 None)"""
    base = dict(dmin=a.lag_min, dmax=a.lag_max, noise=a.noise)
    stick = dict(base, seed=a.seed) if a.lag in ("stick", "both") else None
    state = dict(base, seed=None if a.seed is None else a.seed + 1) if a.lag in ("state", "both") else None
    return stick, state


def lag_text(a):
    if a.lag == "none":
        return "지연·오차 없음"
    where = {"stick": "조이스틱 센서->KSP", "state": "기체 상태 읽기", "both": "조이스틱 센서->KSP + 기체 상태 읽기"}[a.lag]
    return f"{where}: 지연 {a.lag_min:.2f}~{a.lag_max:.2f}s 무작위, 값 ±{a.noise * 100:.0f}% 무작위, 시드 {a.seed}"


# ---------------- 자세 제어기 ----------------
class AttitudeCtl:
    """목표 방향(기체 좌표계)과 각속도 -> (피치, 롤, 요) 명령.

    바깥 루프: 각도 오차 -> 목표 각속도 (비례, 상한 wmax, 제동 거리 제한)
    안쪽 루프: 각속도 오차 -> 명령. 이득 = bw / K  (K: 명령 1.0당 각가속도, rad/s^2)
               이득을 K로 나누므로 안쪽 루프 대역폭은 K와 상관없이 약 bw(rad/s)가 된다.
    롤은 각도를 맞추지 않고 각속도만 0으로 줄인다.

    s: 좌표계 손잡이 부호, p: +명령이 만드는 각속도 부호(축별 (피치, 롤, 요))
    """

    def __init__(self, s=1.0, p=(-1.0, -1.0, -1.0), K=(2.85, 5.4, 2.85), ktheta=1.5, bw=4.0,
                 wmax=0.5, umax=1.0, kmin=1.0, kmax=30.0):
        self.s = s
        self.p = tuple(p)
        self.ktheta, self.bw, self.wmax, self.umax = ktheta, bw, wmax, umax
        self.kmin, self.kmax = kmin, kmax
        self.K = [clamp(k, kmin, kmax) for k in K]

    def set_authority(self, K):
        self.K = [clamp(k, self.kmin, self.kmax) for k in K]

    def update(self, t_b, w):
        """반환: ((피치, 롤, 요) 명령, 각도 오차(rad), 목표 각속도 벡터)"""
        t = unit(t_b)
        c = cross(N, t)
        cn = math.hypot(c[0], c[2])
        ang = math.atan2(cn, t[1])
        if cn < 1e-6:
            axis = (0.0, 0.0, 0.0) if t[1] > 0 else (1.0, 0.0, 0.0)  # 정반대면 피치 축으로 돈다
        else:
            axis = (c[0] / cn, 0.0, c[2] / cn)
        a_dec = 0.6 * min(self.K[0], self.K[2]) * self.umax       # 낼 수 있는 제동 가속도의 60%
        mag = min(self.ktheta * ang, self.wmax, math.sqrt(2.0 * a_dec * ang))
        wc = (self.s * mag * axis[0], 0.0, self.s * mag * axis[2])
        um = self.umax
        ux = clamp(self.p[0] * (self.bw / self.K[0]) * (wc[0] - w[0]), -um, um)   # 피치
        uy = clamp(self.p[1] * (self.bw / self.K[1]) * (0.0 - w[1]), -um, um)     # 롤: 각속도만 0으로
        uz = clamp(self.p[2] * (self.bw / self.K[2]) * (wc[2] - w[2]), -um, um)   # 요
        return (ux, uy, uz), ang, wc


# ---------------- 부호·가속도 측정 ----------------
def _pulse(io, axis, u0, want_samples):
    """한 축에 u0 펄스를 0.8초 주고 반대 명령으로 멈춘다. 반환: (끝 각속도, 펄스 시간, 표본)"""
    f_nr = io.nose_nr()
    samples = []
    cmd = [0.0, 0.0, 0.0]
    t0 = io.step()
    ut = t0
    w_end = (0.0, 0.0, 0.0)
    while ut - t0 < 0.8:
        cmd[axis] = u0
        io.set_axes(*cmd)
        ut = io.step()
        w_end = io.w_body()
        if want_samples:
            samples.append((ut, io.to_body(f_nr), w_end))
    t_pulse = ut - t0
    tb = ut
    while ut - tb < 3.0:
        w = io.w_body()
        if norm(w) < 0.02:
            break
        # 펄스 방향으로 계속 돌고 있으면 반대 명령, 반대로 돌고 있으면 원래 방향 명령
        cmd[axis] = -u0 if w[axis] * w_end[axis] > 0 else u0
        io.set_axes(*cmd)
        ut = io.step()
        if want_samples:
            samples.append((ut, io.to_body(f_nr), io.w_body()))
    io.set_axes(0.0, 0.0, 0.0)
    return w_end, t_pulse, samples


def calibrate(io, u0=0.15):
    """피치 -> 요 -> 롤 순으로 짧은 펄스를 주어 측정한다. 불완전함 층(StickPanel)은 거치지 않는다.
    반환: dict(s, p=(피치,롤,요), K=(피치,롤,요 측정 가속도), conf)"""
    names = {0: "피치", 1: "롤", 2: "요"}
    p = [1.0, 1.0, 1.0]
    K = [0.0, 0.0, 0.0]
    s = 1.0
    conf = 0.0
    for axis in (0, 2, 1):
        w_end, t_pulse, samples = _pulse(io, axis, u0, want_samples=(axis == 0))
        if abs(w_end[axis]) < 0.02:
            diag = getattr(io, "diag", lambda: "")()
            raise RuntimeError(
                f"보정 실패: {names[axis]} 펄스에 기체가 거의 반응하지 않았습니다.\n"
                f"  펄스 {u0}, 끝 각속도 ({w_end[0]:+.4f}, {w_end[1]:+.4f}, {w_end[2]:+.4f}) rad/s\n"
                f"  {diag}\n"
                "  확인: 시간 가속이 1배인지, 전력(배터리)이 남았는지, 자세 제어 장치가 켜져 있는지.")
        p[axis] = math.copysign(1.0, w_end[axis] / u0)
        K[axis] = abs(w_end[axis]) / (u0 * t_pulse)
        if axis == 0:
            score = 0.0
            scale = 0.0
            last = samples[0]
            for cur in samples[1:]:
                dt = cur[0] - last[0]
                if dt < 0.08:
                    continue
                db = tuple((cur[1][i] - last[1][i]) / dt for i in range(3))
                wm = tuple(0.5 * (cur[2][i] + last[2][i]) for i in range(3))
                bm = tuple(0.5 * (cur[1][i] + last[1][i]) for i in range(3))
                term = tuple(-x for x in cross(wm, bm))
                score += dot(db, term)
                scale += norm(db) * norm(term)
                last = cur
            conf = abs(score) / scale if scale > 0 else 0.0
            if conf < 0.6:
                raise RuntimeError(f"보정 실패: 방향 벡터와 각속도의 관계가 일관되지 않습니다(신뢰도 {conf:.2f}).")
            s = math.copysign(1.0, score)
    return dict(s=s, p=tuple(p), K=tuple(K), conf=conf)


# ---------------- 감시 ----------------
class Watchdog:
    """각도 오차가 err_deg 이상인 채 t_err 초 지속되거나, 각속도가 w_max 이상인 채 t_w 초 지속되면 이유를 돌려준다."""

    def __init__(self, err_deg=30.0, t_err=2.0, w_max=1.5, t_w=0.5):
        self.err_deg, self.t_err, self.w_max, self.t_w = err_deg, t_err, w_max, t_w
        self.e_since = None
        self.w_since = None

    def update(self, t, err_deg, w_norm):
        self.e_since = (self.e_since if self.e_since is not None else t) if err_deg >= self.err_deg else None
        self.w_since = (self.w_since if self.w_since is not None else t) if w_norm >= self.w_max else None
        if self.e_since is not None and t - self.e_since >= self.t_err:
            return f"자세 오차 {err_deg:.0f}°가 {self.t_err:.1f}초 넘게 {self.err_deg:.0f}° 이상"
        if self.w_since is not None and t - self.w_since >= self.t_w:
            return f"각속도 {w_norm:.2f} rad/s가 {self.t_w:.1f}초 넘게 {self.w_max:.1f} 이상"
        return None


# ---------------- KSP 연결 ----------------
class KrpcIO:
    """kRPC 연결. 조종은 control.pitch/roll/yaw/throttle 만 쓴다(autopilot·SAS 사용 안 함, 단 비상 대체 제외)."""

    def __init__(self, name="vstick"):
        import krpc
        self.conn = krpc.connect(name=name)
        c = self.conn
        self.sc = c.space_center
        self.v = self.sc.active_vessel
        self.ctl = self.v.control
        self.pilot = self.v.auto_pilot
        body = self.v.orbit.body
        self.nr = body.non_rotating_reference_frame
        self.vrf = self.v.reference_frame
        self.srf = self.v.surface_reference_frame   # x=위, y=북, z=동 (kRPC 문서 기억 기준; 발사 전에 코 방향으로 점검함)
        self.mu = body.gravitational_parameter
        self.r_body = body.equatorial_radius
        self.atm = body.atmosphere_depth
        orb = self.v.orbit
        fl = self.v.flight()
        fl_nr = self.v.flight(self.nr)
        fl_body = self.v.flight(body.reference_frame)
        S = c.add_stream
        self._ut = S(getattr, self.sc, "ut")
        self._w = S(self.v.angular_velocity, self.nr)  # 기체 자신의 좌표계에서는 항상 0이라 관성계 기준으로 읽는다
        self._vel = S(getattr, fl_nr, "velocity")
        self._pos = S(self.v.position, self.nr)
        self._alt = S(getattr, fl, "mean_altitude")
        self._speed = S(getattr, fl_body, "speed")
        self._vspeed = S(getattr, fl_body, "vertical_speed")
        self._apo = S(getattr, orb, "apoapsis_altitude")
        self._peri = S(getattr, orb, "periapsis_altitude")
        self._tta = S(getattr, orb, "time_to_apoapsis")
        self._ecc = S(getattr, orb, "eccentricity")
        self._osp = S(getattr, orb, "speed")
        self._mass = S(getattr, self.v, "mass")
        self._thrust = S(getattr, self.v, "available_thrust")
        self._sas = S(getattr, self.ctl, "sas")
        self._warp = S(getattr, self.sc, "warp_rate")
        self._last_ut = self._ut()
        self._stall = 0
        try:
            self.pilot.disengage()
        except Exception:
            pass
        self.ctl.sas = False
        self.ctl.throttle = 0.0

    # -- 시간
    def step(self):
        t0 = time.time()
        while self._ut() == self._last_ut and time.time() - t0 < 1.0:
            time.sleep(0.003)
        if self._ut() == self._last_ut:
            self._stall += 1
            if self._stall >= 3:
                raise RuntimeError("게임 시간이 흐르지 않습니다(일시정지이거나 비행 화면이 아닙니다).")
        else:
            self._stall = 0
        self._last_ut = self._ut()
        return self._last_ut

    # -- 자세
    def w_body(self):
        return tuple(self.sc.transform_direction(tuple(self._w()), self.nr, self.vrf))

    def to_body(self, d_nr):
        return tuple(self.sc.transform_direction(tuple(d_nr), self.nr, self.vrf))

    def srf_to_body(self, d_srf):
        return tuple(self.sc.transform_direction(tuple(d_srf), self.srf, self.vrf))

    def nose_nr(self):
        return tuple(self.sc.transform_direction(N, self.vrf, self.nr))

    def prograde_nr(self):
        return unit(self._vel())

    def radial_nr(self):
        return unit(self._pos())

    def authority(self):
        """K 추정(명령 1.0당 각가속도) = 가용 토크 / 관성모멘트. 실패하면 None. [미확인: 축 순서·값]"""
        try:
            tq = self.v.available_torque          # ((x+, y+, z+), (x-, y-, z-)) N·m
            mi = self.v.moment_of_inertia         # (x, y, z) kg·m^2
            out = []
            for i in range(3):
                if mi[i] <= 1e-6:
                    return None
                out.append(0.5 * (abs(tq[0][i]) + abs(tq[1][i])) / mi[i])
            return out
        except Exception:
            return None

    def snapshot(self):
        """LaggedIO 용 상태 한 장. R: 기체 x,y,z 축을 관성계로 나타낸 행, U: 지면 기준(위,북,동) 축을 관성계로.
        축은 kRPC 스트림으로 받는다(스트림이 안 되면 매번 직접 호출). [미확인: transform_direction 스트림]"""
        if getattr(self, "_axes", None) is None:
            E = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
            tf = self.sc.transform_direction
            try:
                S = self.conn.add_stream
                self._axes = [S(tf, e, self.vrf, self.nr) for e in E]
                self._srf_axes = [S(tf, e, self.srf, self.nr) for e in E]
            except Exception:
                self._axes = [(lambda e=e: tf(e, self.vrf, self.nr)) for e in E]
                self._srf_axes = [(lambda e=e: tf(e, self.srf, self.nr)) for e in E]
        return SimpleNamespace(
            ut=self._ut(), R=[tuple(f()) for f in self._axes], U=[tuple(f()) for f in self._srf_axes],
            w_nr=tuple(self._w()), vel=tuple(self._vel()), pos=tuple(self._pos()), tel=self.telemetry())

    # -- 명령
    def set_axes(self, pitch, roll, yaw):
        self.ctl.pitch = pitch
        self.ctl.roll = roll
        self.ctl.yaw = yaw

    def set_throttle(self, thr):
        self.ctl.throttle = thr

    def activate_next_stage(self):
        self.ctl.activate_next_stage()

    # -- 상태
    def telemetry(self):
        return SimpleNamespace(
            ut=self._ut(), alt=self._alt(), speed=self._speed(), vspeed=self._vspeed(),
            apo=self._apo(), peri=self._peri(), tta=self._tta(), ecc=self._ecc(),
            orb_speed=self._osp(), mass=self._mass(), thrust=self._thrust())

    def burn_info(self):
        orb = self.v.orbit
        return orb.apoapsis, orb.semi_major_axis, self.v.specific_impulse

    def flags(self):
        out = []
        try:
            if self._sas():
                out.append("SAS켜짐")
            if self._warp() > 1.0:
                out.append("시간가속")
        except Exception:
            pass
        return out

    def diag(self):
        out = []
        for label, fn in [
            ("시간가속", lambda: self.sc.warp_rate),
            ("SAS", lambda: self.ctl.sas),
            ("전력", lambda: "%.0f/%.0f" % (self.v.resources.amount("ElectricCharge"),
                                          self.v.resources.max("ElectricCharge"))),
            ("가용 토크", lambda: self.v.available_torque),
        ]:
            try:
                out.append(f"{label}={fn()}")
            except Exception as e:
                out.append(f"{label}=확인불가({type(e).__name__})")
        return ", ".join(out)

    # -- 비상 대체: kRPC 자동 조종
    def autopilot_steer(self, pitch, heading):
        p = self.pilot
        if not p.engaged:
            p.reference_frame = self.srf
            p.engaged = True
        p.target_pitch_and_heading(pitch, heading)

    # -- 정리
    def finish(self):
        """끝낼 때: 모든 입력을 0으로 하고 SAS를 켜 기체가 구르지 않게 한다."""
        try:
            self.pilot.disengage()
        except Exception:
            pass
        try:
            self.ctl.pitch = self.ctl.roll = self.ctl.yaw = 0.0
            self.ctl.throttle = 0.0
            self.ctl.sas = True
        except Exception:
            pass

    close = finish
