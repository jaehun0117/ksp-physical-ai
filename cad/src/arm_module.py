"""KSP physical AI - fan arm (fork) for each servo horn type.

Same coordinate system as slide_module.py:
  X along rail, Y toward the stem (+Y), servo axis at (0, -d), plate top Z=0.
The arm rests on the horn top (Z = horn_top_above_plate). Its underside has a
pocket shaped like the horn so the horn nests in it; screws go down through
the arm slots into the horn holes. The fork at the far end grips the slide stem.

HORN DIMENSIONS ARE ASSUMED (typical MG996R accessory horns), not measured.
"""
import os, sys, math
import cadquery as cq
sys.argv = [sys.argv[0], "out"] if len(sys.argv) < 2 else sys.argv
import slide_module as sm

A = dict(
    arm_t=5.0,            # arm thickness above horn top
    lip=1.5,              # pocket depth (how much of the horn plate is captured)
    pocket_clear=0.3,     # clearance around horn outline
    bar_w=12.0,           # arm bar width
    fork_w=5.3,           # fork slot width (pick from fork_width_test)
    tip_margin=5.0,       # arm tip beyond max stem radius
    screw_slot_w=2.3,     # M2 screw slot width
    horn_plate_t=2.0,     # ASSUMED horn plate thickness
    crown_R=40.0, crown_relief=0.8, crown_half=6.0,   # convex fork walls (0 = flat)
)

# ASSUMED horn shapes: arms = list of angles (deg, 0 = toward stem),
# R = centre to arm tip, w0/w1 = arm width at centre/tip, hub = hub diameter
HORNS = {
    "x4":     dict(kind="arms", angles=[0, 90, 180, 270], R=20.0, w0=8.0, w1=5.0, hub=11.0),
    "star6":  dict(kind="arms", angles=[0, 60, 120, 180, 240, 300], R=16.0, w0=6.5, w1=4.0, hub=11.0),
    "double": dict(kind="arms", angles=[0, 180], R=20.0, w0=10.0, w1=5.0, hub=13.0),
    "disc":   dict(kind="disc", D=24.0, hub=11.0),
}


def horn_outline(h, c, z0, z1, cx, cy):
    """Solid of the horn plate outline grown by clearance c, between z0 and z1."""
    hgt = z1 - z0
    wp = cq.Workplane("XY").workplane(offset=z0)
    if h["kind"] == "disc":
        return wp.center(cx, cy).circle(h["D"] / 2 + c).extrude(hgt)
    s = wp.center(cx, cy).circle(h["hub"] / 2 + c).extrude(hgt)
    rt = h["R"] - h["w1"] / 2
    for a in h["angles"]:
        w0, w1 = h["w0"] / 2 + c, h["w1"] / 2 + c
        pts = [(-w0, 0), (w0, 0), (w1, rt), (-w1, rt)]
        arm = (cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(hgt)
               .union(cq.Workplane("XY").workplane(offset=z0).center(0, rt).circle(w1).extrude(hgt)))
        arm = arm.rotate((0, 0, 0), (0, 0, 1), -a).translate((cx, cy, 0))
        s = s.union(arm)
    return s


def horn_reach(h):
    return h["D"] / 2 if h["kind"] == "disc" else h["R"]


def build_arm(q, h, a):
    zb = q["horn_top_above_plate"]           # arm underside (outside pocket)
    zt = zb + a["arm_t"]
    cy = -q["d"]
    r_hub = horn_reach(h) + 3.0
    r_max = q["arm_len_min"]
    tip_r = r_max + a["tip_margin"]
    bw = a["bar_w"]
    # bar from servo axis to tip
    bar = sm.box(-bw / 2, bw / 2, cy, cy + tip_r, zb, zt)
    # rounded hub disc over the horn, extended down by the lip
    hub = sm.cyl(0, cy, zb - a["lip"], zt, 2 * r_hub)
    arm = bar.union(hub)
    # pocket for the horn (lip zone only; arm underside rests on horn top)
    arm = arm.cut(horn_outline(h, a["pocket_clear"], zb - a["lip"] - 1, zb, 0, cy))
    # centre relief: horn screw head / spline, and screwdriver access
    arm = arm.cut(sm.cyl(0, cy, zb - a["lip"] - 1, zt + 1, h["hub"] + 0.6))
    # screw slots along the horn arms that lie on the arm axis (0 and 180 deg),
    # for the disc along both directions
    r0 = h["hub"] / 2 + 2.0
    r1 = horn_reach(h) - 1.5
    sw = a["screw_slot_w"]
    for sgn in (1, -1):
        if h["kind"] == "arms" and not any(abs(((x - (0 if sgn > 0 else 180)) + 180) % 360 - 180) < 1
                                           for x in h["angles"]):
            continue
        y0, y1 = (cy + r0, cy + r1) if sgn > 0 else (cy - r1, cy - r0)
        slot = (cq.Workplane("XY").workplane(offset=zb - 1).center(0, (y0 + y1) / 2)
                .slot2D(y1 - y0 + sw, sw, angle=90).extrude(a["arm_t"] + 2))
        arm = arm.cut(slot)
    # fork: open slot at the tip, radial range covers stem radius d .. r_max
    fs = q["d"] - 2.0
    if a.get("crown_R"):
        R = a["crown_R"]; wide = a["fork_w"] + 2 * a["crown_relief"]
        arm = arm.cut(sm.box(-wide / 2, wide / 2, cy + fs, cy + tip_r + 1, zb - 1, zt + 1))
        yc = cy + (q["d"] + q["arm_len_min"]) / 2.0     # centre of stem travel along the arm
        win = sm.box(-wide / 2 - 1, wide / 2 + 1, yc - a["crown_half"], yc + a["crown_half"], zb - 1, zt)
        for sgn in (1, -1):
            bump = sm.cyl(sgn * (a["fork_w"] / 2 + R), yc, zb - 1, zt + 1, 2 * R).intersect(win)
            arm = arm.union(bump)
    else:
        fork = sm.box(-a["fork_w"] / 2, a["fork_w"] / 2, cy + fs, cy + tip_r + 1, zb - 1, zt + 1)
        arm = arm.cut(fork)
    return arm


def ghost_horn(q, h, a):
    zt = q["horn_top_above_plate"]
    cy = -q["d"]
    plate = horn_outline(h, 0.0, zt - a["horn_plate_t"], zt, 0, cy)
    hub = sm.cyl(0, cy, q["sv_horn_seat"] - q["sv_ear_under"], zt, h["hub"])
    return plate.union(hub)


def rot(w, deg, cy):
    return w.rotate((0, cy, 0), (0, cy, 1), deg)


def main():
    q = sm.derive(sm.P)
    a = dict(A)
    os.makedirs("arms", exist_ok=True)
    sv, _ = sm.ghost_servo(q)
    sl, stem, cap = sm.ghost_slide(q)
    plate = sm.build_plate(q)
    thmax = math.degrees(math.atan(q["travel"] / 2 / q["d"]))
    cy = -q["d"]
    for name, h in HORNS.items():
        arm = build_arm(q, h, a)
        horn = ghost_horn(q, h, a)
        cq.exporters.export(arm, "arms/arm_%s.stl" % name)  # crowned fork
        cq.exporters.export(arm, "arms/arm_%s.step" % name)
        cq.exporters.export(horn, "arms/horn_%s_assumed.step" % name)
        cq.exporters.export(horn, "arms/horn_%s_assumed.stl" % name)
        res = []
        for th in (-thmax, 0.0, thmax):
            ar = rot(arm, -th, cy)          # positive th moves fork toward +X
            hr = rot(horn, -th, cy)
            # stem moves with the arm: x = d*tan(th)
            st = stem.translate((q["d"] * math.tan(math.radians(th)), 0, 0))
            cp = cap.translate((q["d"] * math.tan(math.radians(th)), 0, 0))
            v = {k: sm.vol(ar.intersect(o)) for k, o in
                 (("horn", hr), ("stem", st), ("cap", cp), ("slidebody", sl), ("servo", sv), ("plate", plate))}
            res.append((th, v))
        bb = arm.val().BoundingBox()
        print("%-7s size %.1f x %.1f x %.1f  vol %.0f" % (name, bb.xlen, bb.ylen, bb.zlen, arm.val().Volume()))
        for th, v in res:
            print("   th %+6.1f  " % th + "  ".join("%s=%.2f" % kv for kv in v.items()))


if __name__ == "__main__":
    main()
