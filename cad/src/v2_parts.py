"""v2: straight-edge parts (no circles/arcs except where needed), plus servo gussets.
Curves that remain on purpose: horn pocket outline (must match the horn), fork crowned walls
(they stop the fork scraping the stem), round screw pilot holes (ear pilots, standoff pilots).
Everything else: squares, rectangles, 45-degree chamfers.
"""
import os, sys, math
sys.argv = [sys.argv[0], "out"]
import cadquery as cq
import slide_module as sm
import arm_real as ar

OUT = "v2"
G = dict(L=10.0, h=12.0, w=12.0)       # gusset: horizontal leg on plate underside, vertical leg on servo flank


def sq(x, y, z0, z1, s):
    return sm.box(x - s / 2, x + s / 2, y - s / 2, y + s / 2, z0, z1)


def plate_v2(q, pilots=True):
    plate = sm.box(-q["x_half"], q["x_half"], q["y_min"], q["y_max"], -q["plate_t"], 0)
    c = q["sv_clear"]
    plate = plate.cut(sm.box(-(q["sv_W"] / 2 + c), q["sv_W"] / 2 + c, q["sv_far"] - c, q["sv_near"] + c,
                             -q["plate_t"] - 1, 1))
    for sx in (-1, 1):
        for sy in (-1, 1) if pilots else ():   # servo ear pilots stay round (screw threads)
            plate = plate.cut(sm.cyl(sx * q["ear_hole_dy"] / 2, q["sv_cy"] + sy * q["ear_hole_dx"] / 2,
                                     -q["plate_t"] - 1, 1, q["ear_pilot"]))
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * q["hole_dx"] / 2, sy * q["hole_dy"] / 2
            plate = plate.union(sq(x, y, 0, q["standoff_h"], q["stand_od"]))          # square standoff
            plate = plate.cut(sm.cyl(x, y, q["standoff_h"] - 7.0, q["standoff_h"] + 1, q["stand_pilot"]))
    for (x, y) in sm.leg_positions(q):
        plate = plate.cut(sq(x, y, -q["plate_t"] - 1, 1, q["pin_d"] + q["pin_fit"]))   # square pin hole
    return plate


def leg_v2(q):
    w = q["leg_w"]
    leg = sm.box(-w / 2, w / 2, -w / 2, w / 2, 0, q["leg_len"])
    return leg.union(sq(0, 0, q["leg_len"], q["leg_len"] + q["plate_t"], q["pin_d"]))        # square pin


def gusset(g=G):
    """right triangle in XZ, extruded along Y. corner at origin: top face z=0 (plate underside),
    vertical face x=0 (cutout wall / servo flank side), hypotenuse from (L,0) to (0,-h)."""
    tri = cq.Workplane("XZ").polyline([(0, 0), (g["L"], 0), (0, -g["h"])]).close().extrude(g["w"] / 2, both=True)
    return tri


def gusset_positions(q):
    out = []
    xe = q["sv_W"] / 2 + q["sv_clear"]          # cutout wall
    for sx in (-1, 1):
        for yc in (q["sv_near"] - 10.0, q["sv_far"] + 10.0):
            out.append((sx, xe, yc))
    return out


def place_gusset(q, sx, xe, yc):
    g = gusset()
    if sx < 0:
        g = g.mirror("YZ")
    return g.translate((sx * xe, yc, -q["plate_t"]))


def arm_v2(q, a=None):
    a = dict(ar.A if a is None else a)
    hub_top, plate_top = ar.levels()
    cy = -q["d"]
    fz0 = a["fork_z0"]; fz1 = fz0 + a["arm_t"]
    zs = plate_top - a["skirt"]
    tip_r = q["arm_len_min"] + a["tip_margin"]
    bar = sm.box(-a["bar_w"] / 2, a["bar_w"] / 2, cy, cy + tip_r, fz0, fz1)
    Rc, ch = a["R_cup"], 7.0
    pts = [(-Rc, cy - Rc + ch), (-Rc + ch, cy - Rc), (Rc - ch, cy - Rc), (Rc, cy - Rc + ch),
           (Rc, cy + Rc - ch), (Rc - ch, cy + Rc), (-Rc + ch, cy + Rc), (-Rc, cy + Rc - ch)]
    cup = cq.Workplane("XY").workplane(offset=zs).polyline(pts).close().extrude(fz1 - zs)
    arm = bar.union(cup)
    arm = arm.cut(ar.horn_outline(a["clear"], zs - 1, plate_top, cy))
    arm = arm.cut(sq(0, cy, plate_top - 0.05, fz1 + 1, a["access_d"]))                      # square access hole
    for sg in (1, -1):
        r0, r1 = a["slot_r"]; sw = a["slot_w"]
        yc = cy + sg * (r0 + r1) / 2
        arm = arm.cut(sm.box(-sw / 2, sw / 2, yc - (r1 - r0 + sw) / 2, yc + (r1 - r0 + sw) / 2, zs - 1, fz1 + 1))
        c0, c1 = a["cb_r"]; cw = a["cb_w"]
        yc2 = cy + sg * (c0 + c1) / 2
        arm = arm.cut(sm.box(-cw / 2, cw / 2, yc2 - (c1 - c0 + cw) / 2, yc2 + (c1 - c0 + cw) / 2,
                             fz1 - a["cb_depth"], fz1 + 1))
    # fork (same as v1 A): crowned walls kept
    fs = q["d"] - 2.0
    R = a["crown_R"]; wide = a["fork_w"] + 2 * a["crown_relief"]
    arm = arm.cut(sm.box(-wide / 2, wide / 2, cy + fs, cy + tip_r + 1, fz0 - 1, fz1 + 1))
    yc = cy + (q["d"] + q["arm_len_min"]) / 2.0
    win = sm.box(-wide / 2 - 1, wide / 2 + 1, yc - a["crown_half"], yc + a["crown_half"], fz0, fz1)
    for sg in (1, -1):
        bump = sm.cyl(sg * (a["fork_w"] / 2 + R), yc, fz0, fz1, 2 * R).intersect(win)
        arm = arm.union(bump)
    return arm


def flip(w):
    p = w.rotate((0, 0, 0), (1, 0, 0), 180)
    return p.translate((0, 0, -p.val().BoundingBox().zmin))


def main():
    q = sm.derive(sm.P); q["standoff_h"] = 9.0
    cy = -q["d"]
    os.makedirs(OUT, exist_ok=True)
    plate = plate_v2(q); leg = leg_v2(q); arm = arm_v2(q); gs = gusset()
    exp = lambda w, n: (cq.exporters.export(w, f"{OUT}/{n}.step"), cq.exporters.export(w, f"{OUT}/{n}.stl"))
    exp(plate, "plate_v2"); cq.exporters.export(plate_v2(q, pilots=False).translate((0, 0, q["plate_t"])), f"{OUT}/plate_v2_nopilot_print.stl"); cq.exporters.export(plate_v2(q, pilots=False), f"{OUT}/plate_v2_nopilot.step"); exp(leg, "leg_v2"); exp(arm, "arm_v2")
    # print orientations
    cq.exporters.export(plate.translate((0, 0, q["plate_t"])), f"{OUT}/plate_v2_print.stl")
    cq.exporters.export(flip(arm), f"{OUT}/arm_v2_print.stl")
    # gusset: lay on the vertical-leg face (x=0 plane) -> no overhang, no support
    gp = gs.rotate((0, 0, 0), (0, 1, 0), 90)          # x axis -> -z? make sure min z = 0
    gp = gp.translate((0, 0, -gp.val().BoundingBox().zmin))
    exp(gs, "gusset"); cq.exporters.export(gp, f"{OUT}/gusset_print.stl")
    # checks
    sv, _ = sm.ghost_servo(q); horn = ar.ghost_horn(q)
    sl, stem, cap = sm.ghost_slide(q)
    legs = None
    for (x, y) in sm.leg_positions(q):
        lg = leg.translate((x, y, -q["plate_t"] - q["leg_len"])); legs = lg if legs is None else legs.union(lg)
    gall = None
    for (sx, xe, yc) in gusset_positions(q):
        g = place_gusset(q, sx, xe, yc); gall = g if gall is None else gall.union(g)
    print("plate bbox", [round(v, 1) for v in (plate.val().BoundingBox().xlen, plate.val().BoundingBox().ylen, plate.val().BoundingBox().zlen)])
    print("overlaps static (should be 0):")
    for n, a1, a2 in (("legs/plate", legs, plate), ("legs/servo", legs, sv), ("servo/plate", sv, plate),
                      ("gussets/servo", gall, sv), ("gussets/plate", gall, plate), ("gussets/legs", gall, legs),
                      ("slide/plate", sl, plate)):
        print("  %-14s %.3f" % (n, sm.vol(a1.intersect(a2))))
    # gusset contact: touching area with plate underside / cutout wall (volume of dilated overlap)
    thmax = math.degrees(math.atan(q["travel"] / 2 / q["d"]))
    print("arm v2 sweep:")
    for th in (-thmax, 0.0, thmax):
        ar_ = ar.rot(arm, -th, cy); hr = ar.rot(horn, -th, cy)
        dx = q["d"] * math.tan(math.radians(th))
        v = {k: sm.vol(ar_.intersect(o)) for k, o in (("horn", hr), ("stem", stem.translate((dx, 0, 0))),
             ("cap", cap.translate((dx, 0, 0))), ("slide", sl), ("servo", sv), ("plate", plate), ("gussets", gall))}
        print("  th %+6.1f  " % th + "  ".join("%s=%.2f" % kv for kv in v.items()))
    print("control: fork 4.6 overlaps stem %.2f" % sm.vol(arm_v2(q, dict(ar.A, fork_w=4.6)).intersect(stem)))
    bb = arm.val().BoundingBox(); print("arm v2 bbox", round(bb.xlen,1), round(bb.ylen,1), round(bb.zlen,1), "vol %.0f" % arm.val().Volume())
    # assembly
    asm = cq.Assembly(name="servo_slide_module_v2")
    for n, w, c in (("plate_v2", plate, (0.85, 0.85, 0.85)), ("legs_v2_x4", legs, (0.75, 0.75, 0.75)),
                    ("servo_simplified", sv, (0.2, 0.45, 0.8)), ("horn", horn, (0.9, 0.55, 0.2)),
                    ("arm_v2", arm, (0.48, 0.37, 0.75)), ("gussets_x4", gall, (0.95, 0.4, 0.4))):
        asm.add(w, name=n, color=cq.Color(*c))
    base = cq.importers.importStep("slide_split/slide_base_fixed.step"); knob = cq.importers.importStep("slide_split/slide_knob_moving.step")
    asm.add(base, name="slide_base_fixed", color=cq.Color(0.25, 0.6, 0.35)); asm.add(knob, name="slide_knob_moving", color=cq.Color(0.9, 0.8, 0.2))
    asm.save(f"{OUT}/servo_slide_assembly_v2.step")
    return q, dict(plate=plate, legs=legs, sv=sv, horn=horn, arm=arm, gall=gall, base=base, knob=knob)


if __name__ == "__main__":
    main()
