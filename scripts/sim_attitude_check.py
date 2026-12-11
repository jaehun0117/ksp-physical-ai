"""attitude_test.py의 제어 논리를 가짜 기체로 확인하는 계산 시험 (KSP 불필요).

가짜 기체: 각가속도 = K * p * 명령 (축 시험에서 측정한 K), 좌표계 손잡이 s는 +1/-1 둘 다 시험.
실제 KSP의 반응(지연, 잡음, 질량 변화)은 들어 있지 않다. 논리와 부호 처리가 맞는지만 본다.

사용: python scripts/sim_attitude_check.py
"""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import attitude_test as at  # noqa: E402


class NullWriter:
    def writerow(self, row):
        pass


class SimIO:
    def __init__(self, s, p, seed=0, K=(2.85, 5.4, 2.85), dt=0.05, q=1 / 512, noise=0.002):
        self.s, self.p, self.K, self.dt, self.q, self.noise = s, p, np.array(K), dt, q, noise
        self.rng = np.random.default_rng(seed)
        # R: 관성계 -> 기체 좌표계. 무작위 초기 자세
        v = self.rng.normal(size=3)
        v /= np.linalg.norm(v)
        self.R = self._rot(v, self.rng.uniform(0.3, 2.5))
        self.w = np.zeros(3)
        self.u = np.zeros(3)
        self.ubuf = np.zeros(3)
        self.ut = 0.0
        # 관성계 기준 목표들
        self.pro = np.array([1.0, 0.0, 0.0])
        self.rad = np.array([0.0, 1.0, 0.0])

    @staticmethod
    def _rot(axis, ang):
        a = np.asarray(axis, float)
        n = np.linalg.norm(a)
        if n < 1e-12:
            return np.eye(3)
        a = a / n
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)

    def step(self):
        sub = 5
        h = self.dt / sub
        for _ in range(sub):
            ua = self.ubuf
            self.ubuf = self.u
            self.w = self.w + self.K * self.p * ua * h
            # 기체 좌표계에서 본 고정 벡터: db/dt = -s * w x b
            ang = np.linalg.norm(self.w) * h
            if ang > 0:
                self.R = self._rot(-self.s * self.w, ang) @ self.R
        self.ut += self.dt
        return self.ut

    def w_body(self):
        return tuple(self.w + self.rng.normal(scale=self.noise, size=3))

    def to_body(self, d):
        return tuple(self.R @ np.asarray(d, float))

    def nose_nr(self):
        return tuple(self.R.T @ np.array([0.0, 1.0, 0.0]))

    def prograde_nr(self):
        return tuple(self.pro)

    def radial_nr(self):
        return tuple(self.rad)

    def set_axes(self, pitch, roll, yaw):
        u = np.array([pitch, roll, yaw])
        self.u = np.round(u / self.q) * self.q


def main():
    args = SimpleNamespace(umax=0.3, ktheta=1.5, kw=1.5, kwr=0.8, wmax=0.5, tol=2.0, timeout=20.0)
    ok_all = True
    for s in (+1.0, -1.0):
        for p in (-1.0, +1.0):
            for seed in range(3):
                io = SimIO(s, p, seed)
                at_s, at_p, conf = at.calibrate(io, args.umax)
                # run()은 보정도 다시 하므로, 여기서는 goto를 직접 순서대로 호출한다
                hold = io.nose_nr()
                seq = [lambda: hold, io.prograde_nr, io.radial_nr, io.prograde_nr,
                       lambda: tuple(-x for x in io.prograde_nr())]
                import io as _io
                import contextlib
                buf = _io.StringIO()
                with contextlib.redirect_stdout(buf):
                    r = [at.goto(io, f"t{i}", fn, at_s, at_p, args, NullWriter()) for i, fn in enumerate(seq)]
                good = (at_s == s and at_p == p and all(r))
                ok_all &= good
                print(f"s={s:+.0f} p={p:+.0f} seed={seed}: 보정 s={at_s:+.0f} p={at_p:+.0f} 신뢰도 {conf:.2f} "
                      f"| 목표 {sum(r)}/5 도달 {'OK' if good else 'FAIL'}")
    print("전체:", "통과" if ok_all else "실패")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
