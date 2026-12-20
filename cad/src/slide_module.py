"""KSP physical AI - slide axis module (plate, standoffs, legs, fork test piece).

All lengths in mm. Coordinates:
  X : along the slide rail (stem travel)
  Y : perpendicular to rail, servo is on the -Y side
  Z : up, plate top surface = Z 0
The stem (lever) line is X-axis through Y=0 (assumed at the board centre line).

Values marked MEASURED come from the user's caliper readings (2026-12-15).
Values marked ASSUMED are placeholders to be checked on the real parts.
"""
import os
import sys
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)

P = dict(
    # slide module
    travel=35.0,            # MEASURED
    board_L=60.0, board_W=21.0,   # MEASURED
    hole_dx=53.0, hole_dy=15.0, hole_d=3.0,  # MEASURED (centre spacing read as such)
    board_T=2.0, body_H=7.0,      # MEASURED
    stem_w_low=5.0, stem_w_up=4.0, stem_low_h=3.8, stem_t=1.0,  # MEASURED (step height 3.8 above body top, 2026-12-18)
    cap_L=25.0, cap_W=11.0, cap_H=10.0, cap_gap=14.8,  # MEASURED 2026-12-18: body top -> cap bottom 14.8 (old 19 was from board bottom?)
    # servo MG996R-like
    sv_L=40.3, sv_W=20.0, sv_total_L=53.6,   # drawing 40.3/20/53.6, user 40.3/20
    sv_axis_from_end=10.0,                   # MEASURED (10 + 30)
    ear_hole_dx=48.6, ear_hole_dy=10.0, ear_hole_d=4.0,  # MEASURED
    sv_ear_under=28.0, sv_ear_top=30.5, sv_horn_seat=41.0, sv_horn_top=47.5,  # MEASURED
    # layout / design choices
    d=40.0,                 # servo axis to stem line distance (adjustable)
    gap_arm=1.5,            # arm bottom above slide body top
    plate_t=4.0, x_half=40.0, margin=5.0,
    sv_clear=0.4,           # cutout clearance per side
    ear_pilot=2.6,          # ASSUMED screw pilot in plate for servo ears
    stand_od=7.0, stand_pilot=2.2,   # ASSUMED (M2.5 self tapping into board holes)
    leg_w=10.0, leg_clear=3.0, pin_d=6.0, pin_fit=0.2,
    fork_widths=(5.1, 5.2, 5.3, 5.4),
)


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False)
            .translate((x0, y0, z0)))


def cyl(x, y, z0, z1, d):
    return (cq.Workplane("XY").workplane(offset=z0).center(x, y)
            .circle(d / 2.0).extrude(z1 - z0))


def derive(p):
    q = dict(p)
    q["horn_top_above_plate"] = p["sv_horn_top"] - p["sv_ear_under"]          # arm bottom Z
    q["stack_over_standoff"] = p["board_T"] + p["body_H"] + p["gap_arm"]
    q["standoff_h"] = q["horn_top_above_plate"] - q["stack_over_standoff"]
    q["sv_near"] = -p["d"] + p["sv_axis_from_end"]
    q["sv_far"] = q["sv_near"] - p["sv_L"]
    q["sv_cy"] = (q["sv_near"] + q["sv_far"]) / 2.0
    q["ear_ext"] = (p["sv_total_L"] - p["sv_L"]) / 2.0
    q["y_max"] = p["board_W"] / 2.0 + 5.5
    q["y_min"] = q["sv_far"] - q["ear_ext"] - p["margin"]
    q["leg_len"] = (p["sv_ear_under"] - p["plate_t"]) + p["leg_clear"]
    q["arm_len_min"] = ((p["d"] ** 2 + (p["travel"] / 2) ** 2) ** 0.5)
    return q


def build_plate(q):
    plate = box(-q["x_half"], q["x_half"], q["y_min"], q["y_max"], -q["plate_t"], 0)
    c = q["sv_clear"]
    cut = box(-(q["sv_W"] / 2 + c), q["sv_W"] / 2 + c, q["sv_far"] - c, q["sv_near"] + c,
              -q["plate_t"] - 1, 1)
    plate = plate.cut(cut)
    for sx in (-1, 1):
        for sy in (-1, 1):
            plate = plate.cut(cyl(sx * q["ear_hole_dy"] / 2, q["sv_cy"] + sy * q["ear_hole_dx"] / 2,
                                  -q["plate_t"] - 1, 1, q["ear_pilot"]))
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * q["hole_dx"] / 2, sy * q["hole_dy"] / 2
            plate = plate.union(cyl(x, y, 0, q["standoff_h"], q["stand_od"]))
            plate = plate.cut(cyl(x, y, q["standoff_h"] - 7.0, q["standoff_h"] + 1, q["stand_pilot"]))
    for sx in (-1, 1):
        for y in (q["y_max"] - 6.0, q["y_min"] + 6.0):
            plate = plate.cut(cyl(sx * (q["x_half"] - 6.0), y, -q["plate_t"] - 1, 1,
                                  q["pin_d"] + q["pin_fit"]))
    return plate


def leg_positions(q):
    return [(sx * (q["x_half"] - 6.0), y) for sx in (-1, 1)
            for y in (q["y_max"] - 6.0, q["y_min"] + 6.0)]


def build_leg(q):
    w = q["leg_w"]
    leg = box(-w / 2, w / 2, -w / 2, w / 2, 0, q["leg_len"])
    leg = leg.union(cyl(0, 0, q["leg_len"], q["leg_len"] + q["plate_t"], q["pin_d"]))
    return leg


def build_fork_test(q):
    widths = q["fork_widths"]
    pitch = 11.0
    L = pitch * len(widths)
    t = test = box(0, L, 0, 16, 0, 4.0)
    for i, w in enumerate(widths):
        cx = pitch * (i + 0.5)
        t = t.cut(box(cx - w / 2, cx + w / 2, 6.0, 17.0, -1, 5.0))
    return t


# ---- ghost parts (preview / interference check only, not for printing) ----
def ghost_servo(q):
    zb = -q["sv_ear_under"]
    near, far = q["sv_near"], q["sv_far"]
    body = box(-q["sv_W"] / 2, q["sv_W"] / 2, far, near, zb, 36.6 - q["sv_ear_under"])
    ears = box(-q["sv_W"] / 2, q["sv_W"] / 2, far - q["ear_ext"], near + q["ear_ext"],
               0, q["sv_ear_top"] - q["sv_ear_under"])
    boss = cyl(0, -q["d"], 36.6 - q["sv_ear_under"], q["sv_horn_seat"] - q["sv_ear_under"], 12)
    horn = cyl(0, -q["d"], q["sv_horn_seat"] - q["sv_ear_under"],
               q["sv_horn_top"] - q["sv_ear_under"], 14)
    return body.union(ears).union(boss), horn


def ghost_slide(q):
    zb = q["standoff_h"]
    board = box(-q["board_L"] / 2, q["board_L"] / 2, -q["board_W"] / 2, q["board_W"] / 2,
                zb, zb + q["board_T"])
    body = box(-23, 23, -8, 8, zb + q["board_T"], zb + q["board_T"] + q["body_H"])
    ztop = zb + q["board_T"] + q["body_H"]
    stem = box(-q["stem_w_low"] / 2, q["stem_w_low"] / 2, -q["stem_t"] / 2, q["stem_t"] / 2,
               ztop, ztop + q["stem_low_h"])
    stem = stem.union(box(-q["stem_w_up"] / 2, q["stem_w_up"] / 2, -q["stem_t"] / 2, q["stem_t"] / 2,
                          ztop + q["stem_low_h"], ztop + q["cap_gap"]))
    cap = box(-q["cap_L"] / 2, q["cap_L"] / 2, -q["cap_W"] / 2, q["cap_W"] / 2,
              ztop + q["cap_gap"], ztop + q["cap_gap"] + q["cap_H"])
    return board.union(body), stem, cap


def vol(w):
    return w.val().Volume()


def main():
    q = derive(P)
    plate = build_plate(q)
    leg = build_leg(q)
    fork = build_fork_test(q)
    cq.exporters.export(plate, os.path.join(OUT, "plate_with_standoffs.stl"))
    cq.exporters.export(leg, os.path.join(OUT, "leg_x4.stl"))
    cq.exporters.export(fork, os.path.join(OUT, "fork_width_test.stl"))
    sv, horn = ghost_servo(q)
    sl, stem, cap = ghost_slide(q)
    for name, w in (("ghost_servo", sv), ("ghost_horn", horn), ("ghost_slide", sl),
                    ("ghost_stem", stem), ("ghost_cap", cap)):
        cq.exporters.export(w, os.path.join(OUT, name + ".stl"))
    legs_all = None
    for (x, y) in leg_positions(q):
        lg = leg.translate((x, y, -q["plate_t"] - q["leg_len"])).translate((0, 0, 0))
        # pin goes up through the plate: leg top at plate bottom
        lg = leg.translate((x, y, -q["plate_t"] - q["leg_len"]))
        legs_all = lg if legs_all is None else legs_all.union(lg)
    cq.exporters.export(legs_all, os.path.join(OUT, "ghost_legs.stl"))

    print("derived:")
    for k in ("horn_top_above_plate", "stack_over_standoff", "standoff_h", "sv_near", "sv_far",
              "sv_cy", "y_max", "y_min", "leg_len", "arm_len_min"):
        print("  %-22s %.2f" % (k, q[k]))
    print("plate size: %.1f x %.1f x %.1f" % (2 * q["x_half"], q["y_max"] - q["y_min"], q["plate_t"]))
    print("interference volumes (mm^3), should be ~0:")
    checks = [
        ("servo body/ears vs plate", sv, plate),
        ("servo horn vs plate", horn, plate),
        ("slide board/body vs plate", sl, plate),
        ("stem vs plate", stem, plate),
        ("cap vs plate", cap, plate),
        ("servo vs slide", sv, sl),
        ("horn vs stem", horn, stem),
        ("horn vs cap", horn, cap),
        ("legs vs servo", legs_all, sv),
        ("legs vs plate (pins fill holes)", legs_all, plate),
    ]
    for n, a, b in checks:
        try:
            v = vol(a.intersect(b))
        except Exception as e:
            v = float("nan")
        print("  %-34s %.3f" % (n, v))


if __name__ == "__main__":
    main()
