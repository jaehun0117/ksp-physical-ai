"""KSP 자세 제어 시험 B단계 (1.5단계): 가상 조이스틱으로 목표 방향 맞추기

목적: kRPC 내장 autopilot과 SAS를 쓰지 않고, 이 파일의 2중 루프 제어기가
      control.pitch/yaw/roll 값(-1~1)만으로 기체를 목표 방향으로 돌리고 유지하는지 본다.
      이 값은 나중에 실물 조이스틱 서보가 낼 값과 같은 종류다.

구조: 각도 오차 -> (비례) -> 목표 각속도 -> (비례) -> 축 명령
      오일러각(피치/방위/롤)은 쓰지 않는다. 방향 벡터와 각속도만 쓴다.
      롤은 각도를 맞추지 않고 각속도만 0으로 줄인다.

사용: 로켓이 궤도에 떠 있는 비행 화면에서 실행. 시간 가속은 1배.
      python attitude_test.py
      python attitude_test.py --umax 0.2   (더 조심스럽게)
주의: 시험 중에는 KSP에서 키보드/마우스로 조종하지 마세요. SAS는 스크립트가 끕니다.
      이 파일은 실제 KSP에서 돌려 본 적이 없습니다(계산 시뮬레이션으로만 확인).
      오류가 나면 메시지를 알려 주세요.

시험 순서: 부호 보정(약 3초) -> 현재 방향 유지 -> 프로그레이드 -> 반경 바깥 방향
           -> 프로그레이드 -> 레트로그레이드(180도 회전)
"""
import argparse
import csv
import math

N = (0.0, 1.0, 0.0)  # 기체 좌표계에서 기체 앞쪽(코) 방향. 롤 축 = y (축 시험으로 확인)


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


# ---------------- 제어기 ----------------
def control(t_b, w, s, p, a):
    """t_b: 기체 좌표계의 목표 방향, w: 기체 좌표계 각속도(rad/s).
    s: 좌표계 손잡이 부호(보정값), p: +명령이 만드는 각속도 부호(측정값, 보통 -1).
    반환: (pitch, roll, yaw 명령), 각도 오차(rad), 목표 각속도 벡터."""
    t = unit(t_b)
    c = cross(N, t)
    cn = math.hypot(c[0], c[2])
    ang = math.atan2(cn, t[1])
    if cn < 1e-6:
        axis = (0.0, 0.0, 0.0) if t[1] > 0 else (1.0, 0.0, 0.0)  # 정반대면 피치 축으로 돈다
    else:
        axis = (c[0] / cn, 0.0, c[2] / cn)
    mag = min(a.ktheta * ang, a.wmax)
    wc = (s * mag * axis[0], 0.0, s * mag * axis[2])
    ux = clamp(p * a.kw * (wc[0] - w[0]), -a.umax, a.umax)        # 피치
    uy = clamp(p * a.kwr * (0.0 - w[1]), -a.umax, a.umax)         # 롤: 각속도만 0으로
    uz = clamp(p * a.kw * (wc[2] - w[2]), -a.umax, a.umax)        # 요
    return (ux, uy, uz), ang, wc


# ---------------- 부호 보정 ----------------
def calibrate(io, umax):
    """피치 축에 짧은 펄스를 주고 (1) +명령이 만드는 각속도 부호 p,
    (2) 방향 벡터 변화와 각속도의 관계 s를 측정한다. 마지막에 반대 펄스로 멈춘다."""
    u0 = min(0.15, umax)
    f_nr = io.nose_nr()
    samples = []
    t0 = io.step()
    ut = t0
    w_end = (0.0, 0.0, 0.0)
    while ut - t0 < 0.8:
        io.set_axes(u0, 0.0, 0.0)
        ut = io.step()
        w_end = io.w_body()
        samples.append((ut, io.to_body(f_nr), w_end))
    tb = ut
    while ut - tb < 3.0:
        w = io.w_body()
        if norm(w) < 0.02:
            break
        # 펄스 방향으로 계속 돌고 있으면 반대 명령, 반대로 돌고 있으면 원래 방향 명령
        io.set_axes(-u0 if w[0] * w_end[0] > 0 else u0, 0.0, 0.0)
        ut = io.step()
        samples.append((ut, io.to_body(f_nr), io.w_body()))
    io.set_axes(0.0, 0.0, 0.0)
    if abs(w_end[0]) < 0.02:
        diag = getattr(io, "diag", lambda: "")()
        raise RuntimeError(
            "보정 실패: 피치 펄스에 기체가 거의 반응하지 않았습니다.\n"
            f"  펄스 {u0}, 경과 게임시간 {ut - t0:.2f}초, 끝 각속도 "
            f"({w_end[0]:+.4f}, {w_end[1]:+.4f}, {w_end[2]:+.4f}) rad/s\n"
            f"  {diag}\n"
            "  확인: 시간 가속이 1배인지, 전력(배터리)이 남았는지, 자세 제어 장치가 켜져 있는지.")
    p = math.copysign(1.0, w_end[0] / u0)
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
    return math.copysign(1.0, score), p, conf


# ---------------- 한 목표로 이동 ----------------
def goto(io, name, target_fn, s, p, a, logw):
    ang0 = None
    t_start = io.step()
    ut = t_start
    ok_since = None
    peak_w = 0.0
    peak_u = 0.0
    while ut - t_start < a.timeout:
        ut = io.step()
        t_b = io.to_body(target_fn())
        w = io.w_body()
        u, ang, wc = control(t_b, w, s, p, a)
        io.set_axes(*u)
        deg = math.degrees(ang)
        if ang0 is None:
            ang0 = deg
        peak_w = max(peak_w, norm(w))
        peak_u = max(peak_u, max(abs(x) for x in u))
        logw.writerow([round(ut, 3), name, round(deg, 2), round(w[0], 4), round(w[1], 4),
                       round(w[2], 4), round(u[0], 4), round(u[1], 4), round(u[2], 4),
                       round(wc[0], 4), round(wc[2], 4)])
        if ut - t_start > 4.0 and deg > ang0 + 20.0:
            io.set_axes(0.0, 0.0, 0.0)
            raise RuntimeError(f"{name}: 오차가 커지고 있어 중단합니다({ang0:.0f}° -> {deg:.0f}°).")
        if deg < a.tol and norm(w) < 0.03:
            ok_since = ok_since if ok_since is not None else ut
            if ut - ok_since >= 1.0:
                print(f"{name}: 시작 오차 {ang0:6.1f}° -> {ut - t_start:5.1f}초 도달 | "
                      f"최대 각속도 {peak_w:.2f} rad/s, 최대 명령 {peak_u:.2f}")
                return True
        else:
            ok_since = None
    print(f"{name}: 시작 오차 {ang0:6.1f}° -> 시간 초과, 남은 오차 {deg:.1f}°, 각속도 {norm(w):.3f} rad/s")
    return False


# ---------------- KSP 연결 ----------------
class KrpcIO:
    def __init__(self):
        import time
        import krpc
        self.time = time
        self.conn = krpc.connect(name="attitude-test")
        self.sc = self.conn.space_center
        self.v = self.sc.active_vessel
        self.ctl = self.v.control
        self.nr = self.v.orbit.body.non_rotating_reference_frame
        self.vrf = self.v.reference_frame
        fl = self.v.flight(self.nr)
        c = self.conn
        self._ut = c.add_stream(getattr, self.sc, "ut")
        self._w = c.add_stream(self.v.angular_velocity, self.nr)  # 기체 자신의 좌표계에서는 항상 0이라 관성계 기준으로 읽는다
        self._vel = c.add_stream(getattr, fl, "velocity")
        self._pos = c.add_stream(self.v.position, self.nr)
        self._last_ut = self._ut()
        try:
            self.v.auto_pilot.engaged = False
        except Exception:
            pass
        self.ctl.sas = False
        self.ctl.throttle = 0.0

    def step(self):
        t0 = self.time.time()
        while self._ut() == self._last_ut and self.time.time() - t0 < 1.0:
            self.time.sleep(0.003)
        if self._ut() == self._last_ut:
            self._stall = getattr(self, "_stall", 0) + 1
            if self._stall >= 3:
                raise RuntimeError("게임 시간이 흐르지 않습니다(일시정지이거나 비행 화면이 아닙니다).")
        else:
            self._stall = 0
        self._last_ut = self._ut()
        return self._last_ut

    def diag(self):
        """실패 원인 추정용 상태 요약."""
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
            except Exception as e:  # 이름이 달라도 시험은 계속
                out.append(f"{label}=확인불가({type(e).__name__})")
        return ", ".join(out)

    def w_body(self):
        return tuple(self.sc.transform_direction(tuple(self._w()), self.nr, self.vrf))

    def to_body(self, d_nr):
        return tuple(self.sc.transform_direction(tuple(d_nr), self.nr, self.vrf))

    def nose_nr(self):
        return tuple(self.sc.transform_direction(N, self.vrf, self.nr))

    def prograde_nr(self):
        return unit(self._vel())

    def radial_nr(self):
        return unit(self._pos())

    def set_axes(self, pitch, roll, yaw):
        self.ctl.pitch = pitch
        self.ctl.roll = roll
        self.ctl.yaw = yaw

    def close(self):
        try:
            self.ctl.pitch = self.ctl.roll = self.ctl.yaw = 0.0
            self.ctl.sas = True
        except Exception:
            pass


def run(io, a, logw):
    s, p, conf = calibrate(io, a.umax)
    print(f"보정: 손잡이 부호 s={s:+.0f}, +명령의 각속도 부호 p={p:+.0f}, 신뢰도 {conf:.2f}")
    if p > 0:
        print("  (주의: 축 시험에서는 +명령이 음(-) 각속도였습니다. 기체가 달라졌는지 확인하세요.)")
    hold = io.nose_nr()
    seq = [
        ("유지", lambda: hold),
        ("프로그레이드", io.prograde_nr),
        ("반경 바깥", io.radial_nr),
        ("프로그레이드2", io.prograde_nr),
        ("레트로그레이드", lambda: tuple(-x for x in io.prograde_nr())),
    ]
    results = []
    for name, fn in seq:
        results.append(goto(io, name, fn, s, p, a, logw))
    print(f"결과: {sum(results)}/{len(results)} 목표 도달")
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--umax", type=float, default=0.3, help="축 명령 상한(0~1)")
    ap.add_argument("--ktheta", type=float, default=1.5, help="각도 오차 -> 목표 각속도 게인(1/s)")
    ap.add_argument("--kw", type=float, default=1.5, help="피치/요 각속도 게인")
    ap.add_argument("--kwr", type=float, default=0.8, help="롤 각속도 게인")
    ap.add_argument("--wmax", type=float, default=0.5, help="목표 각속도 상한(rad/s)")
    ap.add_argument("--tol", type=float, default=2.0, help="도달 판정 오차(도)")
    ap.add_argument("--timeout", type=float, default=20.0, help="목표당 제한 시간(초)")
    ap.add_argument("--log", default="attitude_test.csv")
    a = ap.parse_args()

    io = KrpcIO()
    logf = open(a.log, "w", newline="", encoding="utf-8")
    logw = csv.writer(logf)
    logw.writerow(["ut", "target", "err_deg", "wx", "wy", "wz", "u_pitch", "u_roll", "u_yaw",
                   "wc_x", "wc_z"])
    try:
        run(io, a, logw)
    finally:
        io.close()
        logf.close()
    print("끝. 위 출력과 attitude_test.csv를 알려 주세요.")


if __name__ == "__main__":
    main()
