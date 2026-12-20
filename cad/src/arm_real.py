"""KSP physical AI - fan arm (fork) built for the user's REAL double-bar horn.

Same coordinates as slide_module.py (mm, plate top Z=0, X along rail, servo axis at (0,-d)).

REAL horn (user, 2026-12-18): length 38, centre disc width 12, neck ~9, tip dia 5,
  hub dia 8.5, plate T=2, hub+plate T=5, max height with servo 47.
ESTIMATED from the photo (+-0.3 mm): taper profile, hole pitch ~3 mm, first hole ~7.2 mm from centre.
ASSUMED: horn hole dia, centre screw head dia (access hole 5). Horn top is FLAT at Z=19 (47 - 28),
  plate 2 mm on top (Z17..19), connector boss dia 8.5 x 3 UNDER the plate (Z14..17).

Design: arm top is ONE flat plane (print it upside down, no supports).
  cup  : R14 around the servo axis, Z 17.5..24.5, holds the horn plate in a pocket,
         access hole for the centre screw, two screw slots + counterbores
  bar  : Z 19.5..24.5 (fork height unchanged -> printed plate/standoffs stay valid)
  fork : crowned (convex) walls, width fork_w
"""
import os, sys, math
sys.argv = [sys.argv[0], "out"]
import cadquery as cq
import slide_module as sm

H = dict(L=38.0, center_W=12.0, hub_D=8.5, hub_h=3.0, plate_t=2.0,
         w_neck_c=10.2, slope=0.26,      # full width(r) = 10.2 - 0.26 r  (photo fit)
         r_taper_end=16.2, tip_R=2.9,
         hole_r=(7.2, 10.2))             # first two holes each side (photo estimate)
A = dict(
    horn_total_top=47.0,                 # user: max height with servo
    R_cup=14.0, skirt=1.5, clear=0.3,
    hub_clear=0.6, hub_roof_gap=0.4,
    access_d=5.0,                        # ASSUMED screw access hole
    slot_w=2.3, slot_r=(6.6, 10.8), cb_w=4.4, cb_r=(7.4, 10.4), cb_depth=2.5,
    bar_w=14.0, fork_z0=19.5, arm_t=5.0,
    fork_w=5.3, fork_w_up=None, tip_margin=5.0, crown_R=40.0, crown_relief=0.8, crown_half=6.0,
)


def levels():
    # horn top is FLAT (no protrusion). Plate 2 mm on top, 3 mm connector boss underneath (total 5).
    top = A["horn_total_top"] - 28.0                # servo ear underside is Z=0 reference
    return top, top


def horn_outline(c, z0, z1, cy):
    hg = z1 - z0
    s = (cq.Workplane("XY").workplane(offset=z0).center(0, cy)
         .circle(H["center_W"] / 2 + c).extrude(hg))
    rt = H["r_taper_end"]
    w0 = (H["w_neck_c"]) / 2 + c
    w1 = (H["w_neck_c"] - H["slope"] * rt) / 2 + c
    for sg in (1, -1):
        pts = [(-w0, cy), (w0, cy), (w1, cy + sg * rt), (-w1, cy + sg * rt)]
        arm = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(hg)
        tip = cq.Workplane("XY").workplane(offset=z0).center(0, cy + sg * rt).circle(H["tip_R"] + c).extrude(hg)
        s = s.union(arm).union(tip)
    return s


def ghost_horn(q):
    hub_top, plate_top = levels()
    cy = -q["d"]
    plate = horn_outline(0.0, plate_top - H["plate_t"], plate_top, cy)
    boss = sm.cyl(0, cy, plate_top - H["plate_t"] - H["hub_h"], plate_top - H["plate_t"], H["hub_D"])
    return plate.union(boss)


def build_arm(q, a=None, fork_w=None, fork_w_up=None):
    a = dict(A if a is None else a)
    if fork_w:
        a["fork_w"] = fork_w
    if fork_w_up:
        a["fork_w_up"] = fork_w_up
    hub_top, plate_top = levels()
    cy = -q["d"]
    fz0 = a["fork_z0"]; fz1 = fz0 + a["arm_t"]
    zs = plate_top - a["skirt"]
    tip_r = q["arm_len_min"] + a["tip_margin"]
    bar = sm.box(-a["bar_w"] / 2, a["bar_w"] / 2, cy, cy + tip_r, fz0, fz1)
    cup = sm.cyl(0, cy, zs, fz1, 2 * a["R_cup"])
    arm = bar.union(cup)
    arm = arm.cut(horn_outline(a["clear"], zs - 1, plate_top, cy))
    arm = arm.cut(sm.cyl(0, cy, plate_top - 0.05, fz1 + 1, a["access_d"]))
    for sg in (1, -1):
        r0, r1 = a["slot_r"]; sw = a["slot_w"]
        yc = cy + sg * (r0 + r1) / 2
        arm = arm.cut(cq.Workplane("XY").workplane(offset=zs - 1).center(0, yc)
                      .slot2D(r1 - r0 + sw, sw, angle=90).extrude(fz1 - zs + 2))
        c0, c1 = a["cb_r"]; cw = a["cb_w"]
        yc2 = cy + sg * (c0 + c1) / 2
        arm = arm.cut(cq.Workplane("XY").workplane(offset=fz1 - a["cb_depth"]).center(0, yc2)
                      .slot2D(c1 - c0 + cw, cw, angle=90).extrude(a["cb_depth"] + 1))
    # fork with crowned walls; optional 2-level slot: wide stem part (low) / narrow stem part (up)
    fs = q["d"] - 2.0
    R = a["crown_R"]
    yc = cy + (q["d"] + q["arm_len_min"]) / 2.0
    body_top = q["standoff_h"] + q["board_T"] + q["body_H"]
    zstep = min(max(body_top + q["stem_low_h"], fz0), fz1) if a.get("fork_w_up") else fz1
    levels_ = [(a["fork_w"], fz0, zstep)]
    if a.get("fork_w_up") and zstep < fz1:
        levels_.append((a["fork_w_up"], zstep, fz1))
    for i, (fw, za, zb_) in enumerate(levels_):
        wide = fw + 2 * a["crown_relief"]
        zc0 = fz0 - 1 if i == 0 else za
        zc1 = fz1 + 1 if i == len(levels_) - 1 else zb_
        arm = arm.cut(sm.box(-wide / 2, wide / 2, cy + fs, cy + tip_r + 1, zc0, zc1))
    for fw, za, zb_ in levels_:
        wide = fw + 2 * a["crown_relief"]
        win = sm.box(-wide / 2 - 1, wide / 2 + 1, yc - a["crown_half"], yc + a["crown_half"], za, zb_)
        for sg in (1, -1):
            bump = sm.cyl(sg * (fw / 2 + R), yc, za, zb_, 2 * R).intersect(win)
            arm = arm.union(bump)
    return arm


def rot(w, deg, cy):
    return w.rotate((0, cy, 0), (0, cy, 1), deg)


def export_variant(arm, tag):
    cq.exporters.export(arm, "arms_real/arm_double_real_%s.step" % tag)
    cq.exporters.export(arm, "arms_real/arm_double_real_%s.stl" % tag)
    pr = arm.rotate((0, 0, 0), (1, 0, 0), 180)
    pr = pr.translate((0, 0, -pr.val().BoundingBox().zmin))
    cq.exporters.export(pr, "arms_real/arm_double_real_%s_print.stl" % tag)


def check(q, arm, horn, sv, sl, stem, cap, plate, cy, label):
    thmax = math.degrees(math.atan(q["travel"] / 2 / q["d"]))
    print("--", label)
    worst = 0.0
    for th in (-thmax, 0.0, thmax):
        ar_ = rot(arm, -th, cy); hr = rot(horn, -th, cy)
        dx = q["d"] * math.tan(math.radians(th))
        st = stem.translate((dx, 0, 0)); cp = cap.translate((dx, 0, 0))
        v = {k: sm.vol(ar_.intersect(o)) for k, o in
             (("horn", hr), ("stem", st), ("cap", cp), ("slidebody", sl), ("servo", sv), ("plate", plate))}
        worst = max(worst, max(v.values()))
        print("  th %+6.1f  " % th + "  ".join("%s=%.2f" % kv for kv in v.items()))
    return worst


def main():
    q = sm.derive(sm.P)
    q["standoff_h"] = 9.0           # keep the plate that is already being printed
    cy = -q["d"]
    hub_top, plate_top = levels()
    horn = ghost_horn(q)
    sv, _ = sm.ghost_servo(q)
    sl, stem, cap = sm.ghost_slide(q)
    plate = sm.build_plate(q)
    os.makedirs("arms_real", exist_ok=True)
    cq.exporters.export(horn, "arms_real/horn_double_real.step")
    cq.exporters.export(horn, "arms_real/horn_double_real.stl")
    armA = build_arm(q)
    armB = build_arm(q, fork_w_up=4.3)
    for tag, arm in (("A_single", armA), ("B_stepped", armB)):
        export_variant(arm, tag)
        bb = arm.val().BoundingBox()
        print("%s bbox z %.2f..%.2f vol %.0f" % (tag, bb.zmin, bb.zmax, arm.val().Volume()))
        check(q, arm, horn, sv, sl, stem, cap, plate, cy, tag)
    # positive controls
    print("control A fork 4.6 @0deg stem overlap %.2f (expect >0)" %
          sm.vol(build_arm(q, fork_w=4.6).intersect(stem)))
    print("control B upper 3.6 @0deg stem overlap %.2f (expect >0)" %
          sm.vol(build_arm(q, fork_w_up=3.6).intersect(stem)))
    print("slide: body top Z=18, step at Z=%.1f, cap bottom Z=%.1f ; fork Z %.1f..%.1f ; arm top -> cap gap %.1f" %
          (18 + q["stem_low_h"], 18 + q["cap_gap"], A["fork_z0"], A["fork_z0"] + A["arm_t"],
           18 + q["cap_gap"] - (A["fork_z0"] + A["arm_t"])))
    # narrow fork test piece
    q2 = dict(q); q2["fork_widths"] = (4.1, 4.2, 4.3, 4.4)
    cq.exporters.export(sm.build_fork_test(q2), "arms_real/fork_width_test_narrow.stl")
    cq.exporters.export(sm.build_fork_test(q2), "arms_real/fork_width_test_narrow.step")


if __name__ == "__main__":
    main()
