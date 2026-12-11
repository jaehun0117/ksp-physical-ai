"""KSP 가상 조이스틱 축 입력 시험 (1.5단계 준비)

목적: kRPC로 보내는 축 입력(피치/요/롤, -1~1)이 로켓을 어느 방향으로, 얼마나 빠르게
      돌리는지 측정한다. 이 값으로 나중에 자세 PID의 부호와 게인을 정한다.

사용: 로켓이 궤도(또는 우주)에 떠 있는 비행 화면에서 실행. 발사대에서는 효과가 없다.
      python axis_test.py --amp 0.3 --dur 1.0
주의: 시험 중에는 KSP에서 키보드/마우스로 조종하지 마세요. 끝나면 SAS를 다시 켭니다.
      이 파일은 KSP에서 직접 돌려 본 적이 없습니다. 오류가 나면 메시지를 알려 주세요.
"""
import argparse
import csv
import time

import krpc


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--amp", type=float, default=0.3, help="축 입력 크기(0~1)")
    p.add_argument("--dur", type=float, default=1.0, help="입력을 주는 시간(초)")
    p.add_argument("--log", default="axis_test.csv")
    a = p.parse_args()

    conn = krpc.connect(name="axis-test")
    sc = conn.space_center
    v = sc.active_vessel
    ctl = v.control
    body = v.orbit.body
    nr = body.non_rotating_reference_frame
    fl = v.flight()

    def attitude():
        return fl.pitch, fl.heading, fl.roll

    def rates():
        """기체 좌표계 기준 각속도(rad/s): (x=피치축, y=롤축, z=요축)."""
        w = v.angular_velocity(nr)
        return sc.transform_direction(w, nr, v.reference_frame)

    logf = open(a.log, "w", newline="", encoding="utf-8")
    log = csv.writer(logf)
    log.writerow(["test", "t", "cmd", "pitch", "heading", "roll", "wx", "wy", "wz"])

    tests = [("pitch", +1), ("pitch", -1), ("yaw", +1), ("yaw", -1), ("roll", +1), ("roll", -1)]
    summary = []
    try:
        for axis, sign in tests:
            # 안정화: SAS로 잠깐 자세를 잡고 끈다
            ctl.pitch = ctl.yaw = ctl.roll = 0.0
            ctl.sas = True
            time.sleep(4.0)
            ctl.sas = False
            time.sleep(0.5)

            p0, h0, r0 = attitude()
            peak = [0.0, 0.0, 0.0]
            name = f"{axis}{'+' if sign > 0 else '-'}"
            t0 = time.time()
            setattr(ctl, axis, sign * a.amp)
            while time.time() - t0 < a.dur + 2.0:
                el = time.time() - t0
                if el >= a.dur:
                    setattr(ctl, axis, 0.0)  # 입력 끝, 나머지는 관성으로 도는 모습 기록
                cmd = sign * a.amp if el < a.dur else 0.0
                pt, hd, rl = attitude()
                w = rates()
                for i in range(3):
                    if abs(w[i]) > abs(peak[i]):
                        peak[i] = w[i]
                log.writerow([name, round(el, 3), cmd, round(pt, 2), round(hd, 2),
                              round(rl, 2), round(w[0], 4), round(w[1], 4), round(w[2], 4)])
                time.sleep(0.05)
            logf.flush()
            p1, h1, r1 = attitude()
            summary.append((name, p1 - p0, wrap180(h1 - h0), wrap180(r1 - r0), peak))
            print(f"{name}: Δ피치 {p1 - p0:+6.1f}° Δ방위 {wrap180(h1 - h0):+6.1f}° "
                  f"Δ롤 {wrap180(r1 - r0):+6.1f}° | 최대 각속도 x {peak[0]:+.3f} "
                  f"y {peak[1]:+.3f} z {peak[2]:+.3f} rad/s")
    finally:
        try:
            ctl.pitch = ctl.yaw = ctl.roll = 0.0
            ctl.sas = True
        except Exception:
            pass
        logf.close()
    print("끝. 위 6줄과 axis_test.csv를 알려 주세요.")


if __name__ == "__main__":
    main()
