"""flight_cmd.py - 가상 조이스틱으로 하는 발사~원형 궤도 (새로 작성한 비행 명령)

ksp_ascent_pid.py(v3.1)와 달리 kRPC 자동 조종(autopilot)으로 자세를 맞추지 않습니다.
자세 제어기가 피치/롤/요 축 값과 스로틀을 만들고, 가상 서보 층(지연, 속도 제한, 유격, 양자화)을 거쳐
control.pitch/roll/yaw/throttle 로만 넣습니다. 나중에 로봇 손이 실제 조이스틱을 움직일 때와 같은 입구입니다.

비행 순서
  0 점검   시간 가속 1배, SAS 꺼짐, 연료·추력 확인
  1 상승   1 km 까지 수직, 이후 피치 = 90 - 90 * ((고도-1km)/44km)^0.7 (동쪽 방위 90), 고도 45 km 이후 수평
           스로틀 최대, 고점이 목표에 가까워지면 줄이고 목표에 닿으면 0
  2 관성   대기 밖까지 진행 방향 유지(기체가 대기 밖으로 나가는 동안 고점 보정 소량 추력)
  3 원형화 고점 직전에 점화, 수평 가속 + 수직 속도 보정, 근점이 목표의 98% 이상이거나
           (이심률 <= 0.003 이고 근점 > 대기 + 3 km) 이면 종료
안전
  - 자세가 틀어져 감시 장치가 울리면 kRPC 자동 조종으로 넘어가 비행을 이어간다(--no-fallback 으로 끔). 로그에 표시됨.
  - 원형화 연소 240 초 상한, 엔진 꺼짐 감지 시 다음 단계 분리(최대 6회)
  - 끝나거나 예외가 나면 입력을 0으로 하고 SAS 를 켠다

실행
  1. 새 기체를 발사대에 두고(발사 직전) 시간 가속 1배, kRPC 서버 실행. 발사대를 떠나기 전 SAS 는 꺼 둔다.
  2. python flight_cmd.py                       # 이상적인 서보(ideal)
     python flight_cmd.py --profile c           # 불완전한 서보(지연 0.1 s 등)
     python flight_cmd.py --target 80000 --umax 0.6
     python flight_cmd.py --use-authority --lag stick    # 조이스틱 센서 지연 0.01~0.1 s + 값 ±10%
     python flight_cmd.py --use-authority --lag state    # 기체 상태 읽기 지연 + 값 ±10% (고점 등도 ±10%)
  3. 비행 중 손대지 마세요. 시험이 무효가 됩니다.
출력: flight_cmd_<날짜시각>.csv (매 줄 flush)

주의: KSP 에서 실행해 보지 않았습니다. 상승·원형화 논리는 sim_check.py 의 단순 가짜 행성(대기 저항 없음)에서만
확인했습니다. 실제 기체의 공기 저항, 연료 소모에 따른 질량 변화, 기체 형상별 토크는 시험해야 압니다.
기본 이득은 약 2 t 기체에서 측정한 값 기반이라 큰 기체에서는 반응이 둔해 --umax 를 올려야 할 수 있습니다.
"""
import argparse
import csv
import math
import time

from vstick import (AttitudeCtl, KrpcIO, LaggedIO, StickPanel, PROFILES, Watchdog, add_lag_args, clamp,
                    dir_from_pitch_heading, dot, lag_cfgs, lag_text, norm)

G0 = 9.80665


def pitch_program(alt, a):
    if alt < a.turn_start:
        return 90.0
    frac = clamp((alt - a.turn_start) / (a.turn_end - a.turn_start), 0.0, 1.0)
    return 90.0 - 90.0 * frac ** a.turn_exp


def main():
    ap = argparse.ArgumentParser(description="가상 조이스틱 발사~원형 궤도")
    ap.add_argument("--target", type=float, default=80000.0, help="목표 원형 궤도 고도(m)")
    ap.add_argument("--heading", type=float, default=90.0, help="방위(도). 90=동쪽")
    ap.add_argument("--profile", default="ideal", help="서보 프로필: " + ", ".join(PROFILES))
    ap.add_argument("--umax", type=float, default=0.5, help="축 명령 상한(0~1)")
    ap.add_argument("--ktheta", type=float, default=1.5)
    ap.add_argument("--bw", type=float, default=4.0)
    ap.add_argument("--wmax", type=float, default=0.5)
    ap.add_argument("--turn-start", type=float, default=1000.0)
    ap.add_argument("--turn-end", type=float, default=45000.0)
    ap.add_argument("--turn-exp", type=float, default=0.7)
    ap.add_argument("--use-authority", action="store_true", help="kRPC 의 가용 토크/관성모멘트로 축 이득을 보정(미확인 기능)")
    ap.add_argument("--no-fallback", action="store_true", help="감시 장치가 울려도 자동 조종으로 넘기지 않음")
    ap.add_argument("--burn-cap", type=float, default=240.0)
    ap.add_argument("--log", default=None)
    add_lag_args(ap)
    a = ap.parse_args()
    stick_cfg, state_cfg = lag_cfgs(a)
    if a.profile not in PROFILES:
        raise SystemExit(f"알 수 없는 프로필 {a.profile}")
    log_name = a.log or time.strftime("flight_cmd_%Y%m%d_%H%M%S.csv")

    raw = KrpcIO("flight-cmd")
    io = LaggedIO(raw, **state_cfg) if state_cfg else raw
    fl = io.flags()
    if "시간가속" in fl:
        raise SystemExit("시간 가속이 켜져 있습니다. 1배로 하고 다시 실행하세요.")
    if fl:
        print("주의: " + ", ".join(fl))
    tel = io.telemetry()
    if tel.thrust < 1.0:
        print("추력이 0 입니다. 아직 스테이지 점화 전이면 정상(시작 시 점화), 아니면 기체를 확인하세요.")
    print(f"목표 고도 {a.target / 1000:.0f} km, 프로필 {a.profile}, umax {a.umax}, "
          f"토크 보정 {'켬' if a.use_authority else '끔'}")
    print("지연·오차: " + lag_text(a))
    print("이득은 1.5단계 측정값(s=+1, p=-1, 약 2 t 기체 기준)을 씁니다. " + io.diag())

    panel = StickPanel(a.profile, sensor=stick_cfg)
    ctl = AttitudeCtl(s=1.0, p=(-1.0, -1.0, -1.0), ktheta=a.ktheta, bw=a.bw, wmax=a.wmax, umax=a.umax)
    wd = Watchdog(err_deg=45.0, t_err=3.0, w_max=2.0, t_w=0.5)
    logf = open(log_name, "w", newline="", encoding="utf-8")
    logw = csv.writer(logf)
    logw.writerow(["# " + lag_text(a) + f" | profile {a.profile} umax {a.umax} use_authority {a.use_authority}"])
    logw.writerow(["ut", "phase", "alt", "speed", "vspeed", "apo", "peri", "ecc", "thr_cmd", "thr_out",
                   "pitch_cmd_deg", "err_deg", "cmd_pitch", "cmd_roll", "cmd_yaw",
                   "out_pitch", "out_roll", "out_yaw", "wx", "wy", "wz", "mass", "mode"])

    phase = "상승"
    mode = "stick"
    t_start = None
    burn_t0 = None
    stages_used = 0
    last_stage_t = -99.0
    last_auth_t = -99.0
    ok = False
    final = None
    try:
        io.set_throttle(1.0)
        io.activate_next_stage()
        stages_used += 1
        t_start = io.step()
        print("점화. 상승 시작.")
        while True:
            ut = io.step()
            tel = io.telemetry()
            mu, rb, atm = io.mu, io.r_body, io.atm
            r = rb + tel.alt
            g = mu / (r * r)
            thr = 0.0
            pitch_deg = 90.0
            tgt_srf = None

            if phase == "상승":
                pitch_deg = pitch_program(tel.alt, a)
                tgt_srf = dir_from_pitch_heading(pitch_deg, a.heading)
                err_apo = a.target - tel.apo
                if err_apo <= 0 and tel.alt > 1000.0:
                    thr = 0.0
                    phase = "관성"
                    print(f"[{ut - t_start:5.0f}s] 고점 {tel.apo / 1000:.1f} km 도달 -> 관성 비행")
                elif err_apo < 3000.0:
                    thr = clamp(err_apo / 3000.0, 0.05, 1.0)
                else:
                    thr = 1.0
            if phase == "관성":
                # 진행 방향(관성계)을 그대로 유지. 대기에 남아 고점이 깎이면 소량 추력으로 보충
                # 기록·비상 대체용 피치 = 진행 방향이 지평선 위로 든 각도
                pitch_deg = math.degrees(math.asin(clamp(dot(io.prograde_nr(), io.radial_nr()), -1.0, 1.0)))
                thr = 0.0
                if tel.apo < a.target - 500.0 and tel.alt < atm:
                    thr = 0.1
                # 원형화 연소 시간 추정
                orbit_apo, sma, isp = io.burn_info()
                ra = rb + tel.apo
                v_circ = math.sqrt(mu / ra)
                v_apo = math.sqrt(max(mu * (2.0 / ra - 1.0 / sma), 0.0)) if sma > 0 else 0.0
                dv = max(v_circ - v_apo, 0.0)
                acc = tel.thrust / tel.mass if tel.mass > 0 else 0.0
                burn_t = dv / acc if acc > 0 else float("inf")
                lead = min(burn_t / 2.0, a.burn_cap / 2.0)
                if tel.alt > atm and tel.tta <= lead:
                    phase = "원형화"
                    burn_t0 = ut
                    print(f"[{ut - t_start:5.0f}s] 원형화 점화: dv {dv:.0f} m/s, 연소 약 {burn_t:.0f}s")
            if phase == "원형화":
                acc = tel.thrust / tel.mass if tel.mass > 0 else 0.0
                v = tel.orb_speed
                # 중력 - 원심력을 추력의 수직 성분으로 상쇄하는 피치(수평 기준 위로), 수직 속도 보정
                if acc > 0:
                    ff = math.degrees(math.asin(clamp((g - v * v / r) / acc, -0.5, 1.0)))
                else:
                    ff = 0.0
                trim = clamp(-0.5 * tel.vspeed, -10.0, 10.0)
                pitch_deg = clamp(ff + trim, -10.0, 45.0)
                tgt_srf = dir_from_pitch_heading(pitch_deg, a.heading)
                thr = 1.0
                miss = a.target * 0.98 - tel.peri
                if miss < 5000.0:
                    thr = clamp(miss / 5000.0, 0.05, 1.0)
                done_peri = tel.peri >= a.target * 0.98
                done_ecc = tel.ecc <= 0.003 and tel.peri > atm + 3000.0
                if done_peri or done_ecc:
                    ok = True
                    final = (tel.apo, tel.peri, tel.ecc)
                    print(f"[{ut - t_start:5.0f}s] 원형화 종료: {tel.apo / 1000:.1f} x {tel.peri / 1000:.1f} km, 이심률 {tel.ecc:.4f}")
                    break
                if ut - burn_t0 > a.burn_cap:
                    print("연소 상한(%.0fs)에 도달해 중단합니다. 연료 또는 추력을 확인하세요." % a.burn_cap)
                    final = (tel.apo, tel.peri, tel.ecc)
                    break

            # 엔진 꺼짐 감지 -> 다음 단계 분리
            if thr > 0.05 and tel.thrust < 1.0 and ut - last_stage_t > 1.5:
                if stages_used < 6:
                    io.activate_next_stage()
                    stages_used += 1
                    last_stage_t = ut
                    print(f"[{ut - t_start:5.0f}s] 추력 없음 -> 다음 단계 분리 ({stages_used}번째)")
                else:
                    print("추력이 없고 분리할 단계도 없습니다. 중단합니다.")
                    break

            # 자세 명령
            if tgt_srf is None:  # 관성: 진행 방향
                t_b = io.to_body(io.prograde_nr())
            else:
                t_b = io.srf_to_body(tgt_srf)
            w = io.w_body()
            if a.use_authority and ut - last_auth_t > 1.0:
                est = io.authority()
                if est:
                    ctl.set_authority(est)
                last_auth_t = ut
            cmd, ang, wc = ctl.update(t_b, w)
            err = math.degrees(ang)
            if mode == "stick":
                (up, ur, uy), th_out = panel.apply(ut, cmd[0], cmd[1], cmd[2], thr)
                io.set_axes(up, ur, uy)
                io.set_throttle(th_out)
                why = wd.update(ut - t_start, err, norm(w)) if tel.alt > 300.0 else None
                if why and not a.no_fallback:
                    mode = "autopilot"
                    print(f"[{ut - t_start:5.0f}s] 감시 경보: {why} -> kRPC 자동 조종으로 넘깁니다. {io.diag()}")
            else:
                up = ur = uy = 0.0
                th_out = thr
                io.set_throttle(thr)
                if tgt_srf is not None:
                    io.autopilot_steer(pitch_deg, a.heading)
                else:
                    io.autopilot_steer(max(0.0, pitch_deg), a.heading)
            logw.writerow([f"{ut:.2f}", phase, f"{tel.alt:.0f}", f"{tel.speed:.1f}", f"{tel.vspeed:.1f}",
                           f"{tel.apo:.0f}", f"{tel.peri:.0f}", f"{tel.ecc:.5f}", f"{thr:.3f}", f"{th_out:.3f}",
                           f"{pitch_deg:.2f}", f"{err:.2f}", f"{cmd[0]:.3f}", f"{cmd[1]:.3f}", f"{cmd[2]:.3f}",
                           f"{up:.3f}", f"{ur:.3f}", f"{uy:.3f}", f"{w[0]:.4f}", f"{w[1]:.4f}", f"{w[2]:.4f}",
                           f"{tel.mass:.0f}", mode])
            logf.flush()
            if ut - t_start > 1800:
                print("30분이 넘어 중단합니다.")
                break
    finally:
        io.set_throttle(0.0)
        io.finish()
        logf.close()
    if final:
        print(f"결과: 고점 {final[0] / 1000:.1f} km, 근점 {final[1] / 1000:.1f} km, 이심률 {final[2]:.4f}, "
              f"{'성공' if ok else '미달'}, 조종 방식 마지막: {mode}")
        if io is not raw:
            try:
                tr = raw.telemetry()
                print(f"  (위 값은 오차가 섞인 센서 값입니다. 실제: 고점 {tr.apo / 1000:.1f} km, "
                      f"근점 {tr.peri / 1000:.1f} km, 이심률 {tr.ecc:.4f})")
            except Exception:
                pass
    for label, st in (("조이스틱 센서", panel.delay_stats()),
                      ("상태 읽기", io.delay_stats() if io is not raw else None)):
        if st:
            print(f"실제 {label} 지연: 최소 {st[0]:.3f}s, 평균 {st[1]:.3f}s, 최대 {st[2]:.3f}s")
    print(f"끝. {log_name} 과 위 출력을 알려 주세요.")


if __name__ == "__main__":
    main()
