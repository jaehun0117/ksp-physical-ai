import sys, trimesh, numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import cadquery as cq
sys.argv=["x","out"]
import slide_module as m
# positive control: does the check see an overlap if the plate had no cutout?
q=m.derive(m.P)
sv,horn=m.ghost_servo(q)
full=m.box(-q["x_half"],q["x_half"],q["y_min"],q["y_max"],-q["plate_t"],0)
print("control overlap (expect >0): %.1f"%m.vol(sv.intersect(full)))
parts=[("plate_with_standoffs","#b8b8b8"),("ghost_legs","#6e6e6e"),("ghost_servo","#3b82c4"),
       ("ghost_horn","#e08a2e"),("ghost_slide","#3f9a5a"),("ghost_stem","#d0463c"),("ghost_cap","#e6c93a")]
meshes=[(trimesh.load("out/%s.stl"%n),c) for n,c in parts]
def draw(ax,elev,azim):
    for mesh,c in meshes:
        tri=mesh.vertices[mesh.faces]
        pc=Poly3DCollection(tri,facecolor=c,edgecolor="none",alpha=1.0)
        # simple shading
        n=mesh.face_normals
        light=np.array([0.4,-0.6,0.7]); light/=np.linalg.norm(light)
        s=0.55+0.45*np.clip(n@light,0,1)
        import matplotlib.colors as mc
        base=np.array(mc.to_rgb(c))
        pc.set_facecolor(np.clip(base[None,:]*s[:,None],0,1))
        ax.add_collection3d(pc)
    allv=np.vstack([mm.vertices for mm,_ in meshes])
    lo,hi=allv.min(0),allv.max(0); ctr=(lo+hi)/2; r=(hi-lo).max()/2
    ax.set_xlim(ctr[0]-r,ctr[0]+r); ax.set_ylim(ctr[1]-r,ctr[1]+r); ax.set_zlim(ctr[2]-r,ctr[2]+r)
    ax.set_box_aspect((1,1,1)); ax.view_init(elev=elev,azim=azim); ax.set_axis_off()
fig=plt.figure(figsize=(14,6.5))
for i,(e,a,t) in enumerate([(24,-62,"isometric"),(90,-90,"top view"),(0,0,"side view (from +X)")]):
    ax=fig.add_subplot(1,3,i+1,projection="3d"); draw(ax,e,a); ax.set_title(t,fontsize=11)
plt.tight_layout(); plt.savefig("preview.png",dpi=110)
