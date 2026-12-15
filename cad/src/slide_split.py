import sys, os
sys.argv=["x","out"]
import cadquery as cq, trimesh
import slide_module as m
q=m.derive(m.P)
zb=q["standoff_h"]; ztop=zb+q["board_T"]+q["body_H"]
SLOT_W=q["stem_t"]+0.4; SLOT_D=2.0; SLOT_L=q["travel"]+q["stem_w_low"]; SINK=1.5
base,_,_=m.ghost_slide(q)
for sx in (-1,1):
    for sy in (-1,1):
        base=base.cut(m.cyl(sx*q["hole_dx"]/2, sy*q["hole_dy"]/2, zb-1, zb+q["board_T"]+1, q["hole_d"]))
base=base.cut(m.box(-SLOT_L/2,SLOT_L/2,-SLOT_W/2,SLOT_W/2,ztop-SLOT_D,ztop+1))
_,stem,cap=m.ghost_slide(q)
ext=m.box(-q["stem_w_low"]/2,q["stem_w_low"]/2,-q["stem_t"]/2,q["stem_t"]/2,ztop-SINK,ztop+0.01)
knob=stem.union(ext).union(cap)
os.makedirs("slide_split",exist_ok=True)
for n,w in (("slide_base_fixed",base),("slide_knob_moving",knob)):
    cq.exporters.export(w,"slide_split/%s.step"%n); cq.exporters.export(w,"slide_split/%s.stl"%n)
asm=cq.Assembly(name="slide_assembly")
asm.add(base,name="slide_base_fixed",color=cq.Color(0.25,0.6,0.35))
asm.add(knob,name="slide_knob_moving",color=cq.Color(0.9,0.8,0.2))
asm.save("slide_split/slide_assembly.step")
for dx in (-q["travel"]/2,0,q["travel"]/2):
    print("x=%+5.1f overlap %.3f"%(dx,m.vol(base.intersect(knob.translate((dx,0,0))))))
print("control x=+20 (past slot end) overlap %.3f (expect >0)"%m.vol(base.intersect(knob.translate((20.5,0,0)))))
for n in ("slide_base_fixed","slide_knob_moving"):
    t=trimesh.load("slide_split/%s.stl"%n); print(n,"watertight",t.is_watertight,"bounds",t.bounds.round(2).tolist())
a=cq.importers.importStep("slide_split/slide_assembly.step"); print("assembly solids:",len(a.solids().vals()))
