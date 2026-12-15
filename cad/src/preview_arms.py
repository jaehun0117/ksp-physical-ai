import sys, math, numpy as np, trimesh
sys.argv=["x","out"]
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, matplotlib.colors as mc
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import cadquery as cq, arm_module as am, slide_module as sm
q=sm.derive(sm.P); cy=-q["d"]
def tm(w):
    cq.exporters.export(w,"/tmp/_t.stl"); return trimesh.load("/tmp/_t.stl")
def draw(ax,items,elev,azim,box=None):
    L=np.array([0.4,-0.6,0.7]); L/=np.linalg.norm(L)
    if elev<0: L=np.array([0.3,-0.5,-0.8]); L/=np.linalg.norm(L)
    allv=[]
    for m,c in items:
        s=0.5+0.5*np.clip(m.face_normals@L,0,1)
        pc=Poly3DCollection(m.vertices[m.faces],edgecolor="none")
        pc.set_facecolor(np.clip(np.array(mc.to_rgb(c))[None]*s[:,None],0,1)); ax.add_collection3d(pc); allv.append(m.vertices)
    v=np.vstack(allv); lo,hi=v.min(0),v.max(0); c=(lo+hi)/2; r=(hi-lo).max()/2
    ax.set_xlim(c[0]-r,c[0]+r); ax.set_ylim(c[1]-r,c[1]+r); ax.set_zlim(c[2]-r,c[2]+r)
    ax.set_box_aspect((1,1,1)); ax.view_init(elev=elev,azim=azim); ax.set_axis_off()
names={"x4":"X자 4갈래","star6":"별 6갈래","double":"양쪽 막대","disc":"원판"}
fig=plt.figure(figsize=(14,7.2))
for i,n in enumerate(am.HORNS):
    arm=tm(cq.importers.importStep("arms/arm_%s.step"%n)); horn=tm(cq.importers.importStep("arms/horn_%s_assumed.step"%n))
    ax=fig.add_subplot(2,4,i+1,projection="3d"); draw(ax,[(arm,"#9aa4b1")],90,-90); ax.set_title(n+" top",fontsize=10)
    ax=fig.add_subplot(2,4,i+5,projection="3d"); draw(ax,[(arm,"#9aa4b1"),(horn,"#e08a2e")],-35,-60); ax.set_title(n+" underside + horn",fontsize=10)
plt.tight_layout(); plt.savefig("arms_preview.png",dpi=100)
# assembly at max angle with double horn
th=math.degrees(math.atan(17.5/q["d"]))
arm=am.rot(am.build_arm(q,am.HORNS["double"],am.A),-th,cy); horn=am.rot(am.ghost_horn(q,am.HORNS["double"],am.A),-th,cy)
sv,_=sm.ghost_servo(q); sl,stem,cap=sm.ghost_slide(q); dx=q["d"]*math.tan(math.radians(th))
items=[(tm(sm.build_plate(q)),"#b8b8b8"),(tm(sv),"#3b82c4"),(tm(horn),"#e08a2e"),(tm(arm),"#7a5fc0"),
       (tm(sl),"#3f9a5a"),(tm(stem.translate((dx,0,0))),"#d0463c"),(tm(cap.translate((dx,0,0))),"#e6c93a")]
fig=plt.figure(figsize=(12,6))
ax=fig.add_subplot(1,2,1,projection="3d"); draw(ax,items,28,-60); ax.set_title("assembly, arm at +23.6 deg",fontsize=10)
ax=fig.add_subplot(1,2,2,projection="3d"); draw(ax,items,90,-90); ax.set_title("top view",fontsize=10)
plt.tight_layout(); plt.savefig("assembly_preview.png",dpi=100)
