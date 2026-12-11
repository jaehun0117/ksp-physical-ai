"""KSP 자동 상승 + 원궤도 진입 (1단계: 소프트웨어만으로 PID 제어) - v2

필요: KSP 안에 kRPC 모드(서버 실행 중) + `pip install krpc`
실행: python ksp_ascent_pid.py --apoapsis 80000 --heading 90
주의: 스크립트가 끝날 때까지 비행 화면을 떠나지 마세요(발사대 복귀/되돌리기 금지).
      KSP에서 직접 SAS를 켜거나 WASD를 누르면 자동 조종과 충돌합니다.

v2 변경점
  - 로그를 한 줄 쓸 때마다 디스크에 기록(중간에 멈춰도 CSV가 남음)
  - 원궤도 진입 연소 시간을 로켓 방정식(Isp)으로 계산
  - 원궤도 진입 연소 중 피치를 수직속도 PID로 조절해 수평 유지
  - 추력 상실 / 연소 시간 초과 시 루프를 빠져나오도록 안전장치 추가
  - 약 2초마다 상태를 화면에 출력
"""
import argparse
import csv
import math
import time

import krpc

G0 = 9.80665


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, out_min=0.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.prev_err = None

    def update(self, err, dt):
        if dt <= 0:
            return max(self.out_min, min(self.out_max, self.kp * err))
        d = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.prev_err = err
        trial = self.integral + err * dt
        out = self.kp * err + self.ki * trial + self.kd * d
        if self.out_min < out < self.out_max:  # 포화 중엔 적분 정지(anti-windup)
            self.integral = trial
        return max(self.out_min, min(self.out_max, out))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def pitch_program(alt, turn_start=1000.0, turn_end=45000.0):
    """고도에 따른 목표 피치(도). 1km에서 기울이기 시작, 45km에서 수평."""
    if alt < turn_start:
        return 90.0
    frac = clamp((alt - turn_start) / (turn_end - turn_start), 0.0, 1.0)
    return 90.0 - 90.0 * frac ** 0.7


def main():
    ap_args = argparse.ArgumentParser()
    ap_args.add_argument("--apoapsis", type=float, default=80000.0, help="목표 궤도 고도(m)")
    ap_args.add_argument("--heading", type=float, default=90.0, help="90=동쪽")
    ap_args.add_argument("--log", default="ascent_log.csv")
    ap_args.add_argument("--no-warp", action="store_true")
    a = ap_args.parse_args()

    conn = krpc.connect(name="ksp-ascent-pid")
    sc = conn.space_center
    v = sc.active_vessel
    body = v.orbit.body
    ctl = v.control
    pilot = v.auto_pilot

    ut = conn.add_stream(getattr, sc, "ut")
    alt = conn.add_stream(getattr, v.flight(), "mean_altitude")
    apo = conn.add_stream(getattr, v.orbit, "apoapsis_altitude")
    peri = conn.add_stream(getattr, v.orbit, "periapsis_altitude")
    speed = conn.add_stream(getattr, v.flight(body.reference_frame), "speed")
    vspeed = conn.add_stream(getattr, v.flight(body.reference_frame), "vertical_speed")
    mass = conn.add_stream(getattr, v, "mass")
    thrust = conn.add_stream(getattr, v, "available_thrust")

    logf = open(a.log, "w", newline="", encoding="utf-8")
    log = csv.writer(logf)
    log.writerow(["ut", "phase", "alt", "speed", "vspeed", "apo", "peri",
                  "pitch_cmd", "throttle", "mass", "thrust"])
    logf.flush()

    state = {"phase": "launch", "pitch": 90.0, "last_print": -1e9}

    def write_log():
        log.writerow([round(ut(), 2), state["phase"], round(alt(), 1), round(speed(), 1),
                      round(vspeed(), 1), round(apo(), 1), round(peri(), 1),
                      round(state["pitch"], 2), round(ctl.throttle, 3),
                      round(mass(), 1), round(thrust(), 1)])
        logf.flush()  # 중간에 멈춰도 기록이 남도록 매번 디스크에 씀
        if ut() - state["last_print"] > 2.0:
            state["last_print"] = ut()
            print(f"[{state['phase']}] 고도 {alt():8.0f} m | 속도 {speed():6.0f} | "
                  f"원지점 {apo():9.0f} | 근지점 {peri():9.0f} | "
                  f"피치 {state['pitch']:5.1f} | 스로틀 {ctl.throttle:4.2f}")

    last_stage_time = [0.0]
    dead = {"since": None}

    def auto_stage():
        # 추력이 사라지면 다음 단계 분리 (연타 방지 1초)
        if thrust() < 0.1 and ut() - last_stage_time[0] > 1.0:
            ctl.activate_next_stage()
            last_stage_time[0] = ut()

    def engines_dead(t):
        """추력이 없고 분리할 단도 없어 3초 넘게 그대로면 True."""
        if thrust() < 0.1:
            auto_stage()
            if dead["since"] is None:
                dead["since"] = t
            return t - dead["since"] > 3.0
        dead["since"] = None
        return False

    try:
        # ---------- 1) 발사 ----------
        pilot.reference_frame = v.surface_reference_frame
        pilot.target_pitch_and_heading(90, a.heading)
        pilot.engaged = True
        ctl.throttle = 1.0
        for n in (3, 2, 1):
            print(n)
            time.sleep(1)
        ctl.activate_next_stage()
        last_stage_time[0] = ut()
        print("발사")

        # ---------- 2) 상승: 피치 프로그램 + 스로틀 PID ----------
        state["phase"] = "ascent"
        thr_pid = PID(kp=10.0, ki=0.2, kd=0.0)  # 오차는 목표 대비 비율로 정규화
        t_prev = ut()
        while apo() < a.apoapsis * 0.999:
            t = ut()
            dt = t - t_prev
            t_prev = t
            state["pitch"] = pitch_program(alt())
            pilot.target_pitch_and_heading(state["pitch"], a.heading)
            err = (a.apoapsis - apo()) / a.apoapsis
            ctl.throttle = max(thr_pid.update(err, dt), 0.05)
            if engines_dead(t):
                print("상승 중 추력이 없어 중단합니다(연료 소진?).")
                return
            write_log()
            time.sleep(0.1)
        ctl.throttle = 0.0
        print("목표 원지점 도달, 대기권 이탈 대기")

        # ---------- 3) 코스팅: 대기권 밖까지 ----------
        state["phase"] = "coast"
        atm = body.atmosphere_depth
        while alt() < atm:
            ctl.throttle = 0.2 if apo() < a.apoapsis * 0.98 else 0.0
            pilot.target_pitch_and_heading(pitch_program(alt()), a.heading)
            if engines_dead(ut()):
                print("코스팅 중 추력이 없어 중단합니다.")
                return
            write_log()
            time.sleep(0.1)
        ctl.throttle = 0.0

        # ---------- 4) 원지점 정렬 + 원궤도 진입 연소 ----------
        state["phase"] = "circularize"
        mu = body.gravitational_parameter
        r = v.orbit.apoapsis  # 천체 중심에서 원지점까지 거리(m)
        a_sma = v.orbit.semi_major_axis
        v_apo = math.sqrt(mu * (2.0 / r - 1.0 / a_sma))
        v_circ = math.sqrt(mu / r)
        dv = v_circ - v_apo
        F = max(thrust(), 1.0)
        m0 = mass()
        isp = v.specific_impulse  # 현재 단 기준 비추력(초)
        if isp > 0:
            ve = isp * G0
            burn_time = m0 * (1.0 - math.exp(-dv / ve)) * ve / F  # 로켓 방정식
        else:
            burn_time = dv / (F / m0)
        print(f"필요 dv ≈ {dv:.0f} m/s, 연소 시간 ≈ {burn_time:.0f} s "
              f"(추력 {F/1000:.0f} kN, 질량 {m0/1000:.1f} t, Isp {isp:.0f} s)")

        # 수평 자세로 대기
        pilot.reference_frame = v.surface_reference_frame
        state["pitch"] = 0.0
        pilot.target_pitch_and_heading(0.0, a.heading)
        pilot.engaged = True
        # 연소는 원지점 5초 전부터 시작. 연소 중 고도를 유지하므로 정확한 중심 맞추기는 필요 없음.
        # (burn_time은 현재 단 기준 참고값일 뿐이며, 단이 바뀌면 훨씬 길어질 수 있음)
        start_ut = ut() + v.orbit.time_to_apoapsis - 5.0
        if not a.no_warp and start_ut - ut() > 10:
            sc.warp_to(start_ut - 5)
        while ut() < start_ut:
            write_log()
            time.sleep(0.2)

        # 연소: 스로틀 PID(근지점 오차) + 피치 PID(수직속도를 0으로)
        circ_pid = PID(kp=5.0, ki=0.05)
        vs_pid = PID(kp=0.15, ki=0.02, out_min=-10.0, out_max=10.0)
        max_burn = 240.0
        t_start = t_prev = ut()
        while True:
            t = ut()
            dt = t - t_prev
            t_prev = t
            # 근지점이 목표의 98%에 닿거나, 거의 원형이면서 대기권(약 70km) 위로 올라오면 종료
            if peri() >= a.apoapsis * 0.98 or (
                    v.orbit.eccentricity <= 0.003 and peri() > body.atmosphere_depth + 3000):
                break
            if t - t_start > max_burn:
                print("연소가 240초를 넘어 중단합니다.")
                break
            if engines_dead(t):
                print("연소 중 추력이 없어 중단합니다(연료 소진?).")
                break
            # 속도가 낮을수록 중력을 추력으로 받쳐야 하므로 피치를 위로 든다(선행 보정),
            # 남은 수직속도 오차는 PID로 보정해 고도를 유지한다.
            r_now = body.equatorial_radius + alt()
            g_eff = mu / r_now ** 2 - v.orbit.speed ** 2 / r_now
            a_acc = max(thrust() * max(ctl.throttle, 0.3) / mass(), 1.0)
            pitch_ff = math.degrees(math.asin(clamp(g_eff / a_acc, -0.5, 0.9)))
            trim = vs_pid.update(-vspeed(), dt)
            state["pitch"] = clamp(pitch_ff + trim, -15.0, 60.0)
            pilot.target_pitch_and_heading(state["pitch"], a.heading)
            err = (a.apoapsis - peri()) / a.apoapsis
            ctl.throttle = max(circ_pid.update(err, dt), 0.05)
            write_log()
            time.sleep(0.1)
        ctl.throttle = 0.0
        pilot.engaged = False
        ctl.sas = True

        state["phase"] = "done"
        write_log()
        print(f"완료: 원지점 {apo():.0f} m, 근지점 {peri():.0f} m, 이심률 {v.orbit.eccentricity:.4f}")
    except Exception as e:
        print("오류로 중단:", repr(e))
        raise
    finally:
        try:
            ctl.throttle = 0.0
        except Exception:
            pass
        logf.close()


if __name__ == "__main__":
    main()
