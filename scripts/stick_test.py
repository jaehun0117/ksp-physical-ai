"""stick_test.py - 가상 조이스틱 시험 (1.5단계 C)

기체의 자세를 5개 목표로 차례로 돌린다. 제어기의 출력은 '가상 서보 층'(지연, 속도 제한, 유격, 양자화)을
거쳐 KSP 에 들어간다. 프로필을 여러 개 주면(기본: ideal,c) 같은 목표를 같은 순서로 프로필마다 반복해,
서보의 불완전함 때문에 도달 시간과 넘침이 얼마나 나빠지는지 비교한다.
기준 기록: logs/attitude_test_B_umax0.2.csv (autopilot 없이 axis 명령만 쓴 1.5단계 시험)

준비
  - KSP 비행 화면, 궤도 위(대기 밖) 기체, 시간 가속 1배, kRPC 서버 실행
  - 시험 중에는 손대지 마세요(SAS 켜기, WASD, 시간 가속 모두 시험을 무효로 만듭니다)

실행
  python stick_test.py                         # ideal,c 두 프로필
  python stick_test.py --profile c_hard        # 더 거친 서보
  python stick_test.py --umax 0.2              # 기준 시험과 같은 상한으로 비교
  python stick_test.py --lag stick             # 조이스틱 센서 지연 0.01~0.1 s + 값 ±10%
  python stick_test.py --lag state             # 기체 상태 읽기 지연 + 값 ±10%
출력: stick_test_<날짜시각>.csv (매 줄 flush), stick_test_summary.csv

주의: 이 파일은 KSP 에서 실행해 보지 않았습니다. 논리와 부호 처리는 sim_check.py 의 가짜 기체에서만 확인했습니다.
"""
import argparse
import csv
import math
import time

from vstick import (AttitudeCtl, KrpcIO, LaggedIO, StickPanel, PROFILES, Watchdog, add_lag_args, calibrate,
                    lag_cfgs, lag_text, norm)


def goto(io, name, target_fn, ctl, panel, a, logw, logf, profile):
    """한 목표로 돌린다. 반환: dict(결과, 시간, 최대 각속도, 도달 후 이탈 최대 오차 ...)"""
    t0 = io.step()
    err0 = None
    reached_since = None
    in_band = False
    peak_after = 0.0
    wmax_seen = 0.0
    result = "시간초과"
    t_reach = float("nan")
    wd = Watchdog(err_deg=a.abort_err, t_err=3.0, w_max=2.0, t_w=0.5)
    while True:
        ut = io.step()
        t = ut - t0
        t_b = io.to_body(target_fn())
        w = io.w_body()
        cmd, ang, wc = ctl.update(t_b, w)
        err = math.degrees(ang)
        (up, ur, uy), _ = panel.apply(ut, cmd[0], cmd[1], cmd[2])
        io.set_axes(up, ur, uy)
        wn = norm(w)
        wmax_seen = max(wmax_seen, wn)
        if err0 is None:
            err0 = err
        logw.writerow([profile, name, f"{ut:.3f}", f"{err:.3f}", f"{w[0]:.4f}", f"{w[1]:.4f}", f"{w[2]:.4f}",
                       f"{cmd[0]:.4f}", f"{cmd[1]:.4f}", f"{cmd[2]:.4f}", f"{up:.4f}", f"{ur:.4f}", f"{uy:.4f}"])
        logf.flush()
        if err < a.tol:
            if not in_band:
                in_band = True
                t_reach = t
            elif err > peak_after:
                peak_after = err
        elif in_band:
            peak_after = max(peak_after, err)
        if err < a.tol and wn < 0.03:
            reached_since = reached_since if reached_since is not None else ut
            if ut - reached_since >= 1.0:
                result = "도달"
                break
        else:
            reached_since = None
        if t > 4.0 and err > err0 + 20.0:
            result = "중단(오차 증가)"
            break
        why = wd.update(t, err, wn)
        if why:
            result = f"중단({why})"
            break
        if t > a.timeout:
            break
    io.set_axes(0.0, 0.0, 0.0)
    return dict(profile=profile, target=name, result=result, err0=err0, t_reach=t_reach,
                t_total=t, wmax=wmax_seen, peak_after=peak_after)


def main():
    ap = argparse.ArgumentParser(description="가상 조이스틱 시험")
    ap.add_argument("--profile", default="ideal,c", help="쉼표로 구분. 선택: " + ", ".join(PROFILES))
    ap.add_argument("--umax", type=float, default=0.3, help="축 명령 상한(0~1)")
    ap.add_argument("--ktheta", type=float, default=1.5, help="각도 오차 -> 목표 각속도 게인(1/s)")
    ap.add_argument("--bw", type=float, default=4.0, help="안쪽 루프 목표 대역폭(rad/s). 서보 지연이 크면 낮추세요")
    ap.add_argument("--wmax", type=float, default=0.5, help="목표 각속도 상한(rad/s)")
    ap.add_argument("--tol", type=float, default=2.0, help="도달 판정 오차(도)")
    ap.add_argument("--timeout", type=float, default=25.0, help="목표당 제한 시간(초)")
    ap.add_argument("--abort-err", type=float, default=120.0, help="오차가 이 값 이상으로 3초 지속되면 중단(도)")
    ap.add_argument("--log", default=None)
    add_lag_args(ap)
    a = ap.parse_args()
    stick_cfg, state_cfg = lag_cfgs(a)
    profiles = [x.strip() for x in a.profile.split(",") if x.strip()]
    for pr in profiles:
        if pr not in PROFILES:
            raise SystemExit(f"알 수 없는 프로필 {pr}. 선택: {', '.join(PROFILES)}")
    log_name = a.log or time.strftime("stick_test_%Y%m%d_%H%M%S.csv")

    io = KrpcIO("stick-test")
    print("시험 시작. 지금부터 손대지 마세요.")
    fl = io.flags()
    if fl:
        print("  주의: " + ", ".join(fl) + " -> 시간 가속은 1배로, SAS는 꺼 두세요.")
        if "시간가속" in fl:
            io.finish()
            raise SystemExit("시간 가속이 켜져 있어 중단합니다.")
    logf = open(log_name, "w", newline="", encoding="utf-8")
    logw = csv.writer(logf)
    logw.writerow(["profile", "target", "ut", "err_deg", "wx", "wy", "wz",
                   "cmd_pitch", "cmd_roll", "cmd_yaw", "out_pitch", "out_roll", "out_yaw"])
    rows = []
    try:
        cal = calibrate(io, min(0.15, a.umax))
        s, p, K = cal["s"], cal["p"], cal["K"]
        print(f"보정: s={s:+.0f}, p(피치,롤,요)={tuple(int(x) for x in p)}, 신뢰도 {cal['conf']:.2f}")
        print(f"  측정 K(피치,롤,요) = {K[0]:.2f}, {K[1]:.2f}, {K[2]:.2f} rad/s^2   [기준: 2.85, 5.4, 2.85]")
        est = io.authority()
        if est:
            print(f"  참고: 가용 토크/관성모멘트 추정 K = {est[0]:.2f}, {est[1]:.2f}, {est[2]:.2f}  (측정과 크게 다르면 kRPC 속성 해석이 틀린 것)")
        if p[0] > 0:
            print("  주의: 기준 시험에서는 +명령이 음(-)의 각속도였습니다. 기체가 달라졌는지 확인하세요.")
        print("지연·오차: " + lag_text(a) + "  (보정은 지연·오차 없이 했습니다)")
        for pr in profiles:
            panel = StickPanel(pr, sensor=stick_cfg)
            run_io = LaggedIO(io, **state_cfg) if state_cfg else io
            ctl = AttitudeCtl(s=s, p=p, K=K, ktheta=a.ktheta, bw=a.bw, wmax=a.wmax, umax=a.umax)
            hold = io.nose_nr()  # 프로필마다 시작 자세를 다시 잡는다
            seq = [
                ("유지", lambda: hold),
                ("프로그레이드", run_io.prograde_nr),
                ("반경 바깥", run_io.radial_nr),
                ("프로그레이드2", run_io.prograde_nr),
                ("레트로그레이드", lambda: tuple(-x for x in run_io.prograde_nr())),
            ]
            print(f"\n--- 프로필 {pr}: {panel.cfg} ---")
            for name, fn in seq:
                r = goto(run_io, name, fn, ctl, panel, a, logw, logf, pr)
                rows.append(r)
                print(f"  {name:<8} {r['result']:<8} 시작오차 {r['err0']:6.1f}°  도달 {r['t_reach']:5.1f}s  "
                      f"최대각속도 {r['wmax']:.2f}  도달 후 최대오차 {r['peak_after']:.1f}°")
                if r["result"].startswith("중단"):
                    print("  중단 사유가 있어 이 프로필은 여기서 멈춥니다.\n  " + io.diag())
                    break
            for label, st in (("조이스틱 센서", panel.delay_stats()),
                              ("상태 읽기", run_io.delay_stats() if run_io is not io else None)):
                if st:
                    print(f"  실제 {label} 지연: 최소 {st[0]:.3f}s, 평균 {st[1]:.3f}s, 최대 {st[2]:.3f}s")
    finally:
        io.finish()
        logf.close()
    with open("stick_test_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["# " + lag_text(a)])
        w.writerow(["profile", "target", "result", "err0_deg", "t_reach_s", "wmax", "peak_after_deg"])
        for r in rows:
            w.writerow([r["profile"], r["target"], r["result"], f"{r['err0']:.1f}",
                        f"{r['t_reach']:.2f}", f"{r['wmax']:.3f}", f"{r['peak_after']:.2f}"])
    print("\n요약(프로필별 도달 수 / 평균 도달 시간):")
    for pr in profiles:
        rr = [r for r in rows if r["profile"] == pr]
        ok = [r for r in rr if r["result"] == "도달"]
        mt = sum(r["t_reach"] for r in ok) / len(ok) if ok else float("nan")
        print(f"  {pr:<8} {len(ok)}/{len(rr)} 도달, 평균 {mt:.1f}s")
    print(f"끝. {log_name}, stick_test_summary.csv 와 위 출력을 알려 주세요.")


if __name__ == "__main__":
    main()
