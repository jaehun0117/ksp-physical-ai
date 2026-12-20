import sys, numpy as np, trimesh
sys.argv=["x","out"]
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import cadquery as cq, v2_parts as v
q,P=v.main()
def tm(w): cq.exporters.export(w,"/tmp/_t.stl"); return trimesh.load("/tmp/_t.stl")
cols=dict(plate=(0.85,0.85,0.85),legs=(0.7,0.7,0.7),sv=(0.2,0.45,0.8),horn=(0.9,0.55,0.2),arm=(0.48,0.37,0.75),gall=(0.95,0.35,0.35),base=(0.25,0.6,0.35),knob=(0.9,0.8,0.2))
def draw(ax,keys,elev,azim):
    L=np.array([0.4,-0.6,0.7]); L/=np.linalg.norm(L); allv=[]
    for k in keys:
        m=tm(P[k]); s=0.5+0.5*np.clip(m.face_normals@L,0,1); pc=Poly3DCollection(m.vertices[m.faces],edgecolor="none")
        pc.set_facecolor(np.clip(np.array(cols[k])[None]*s[:,None],0,1)); ax.add_collection3d(pc); allv.append(m.vertices)
    vv=np.vstack(allv); lo,hi=vv.min(0),vv.max(0); c=(lo+hi)/2; r=(hi-lo).max()/2
    ax.set_xlim(c[0]-r,c[0]+r); ax.set_ylim(c[1]-r,c[1]+r); ax.set_zlim(c[2]-r,c[2]+r); ax.set_box_aspect((1,1,1)); ax.view_init(elev=elev,azim=azim); ax.set_axis_off()
fig=plt.figure(figsize=(15,6))
ax=fig.add_subplot(1,3,1,projection="3d"); draw(ax,["plate","legs","sv","horn","arm","base","knob"],24,-58); ax.set_title("v2 assembly",fontsize=10)
ax=fig.add_subplot(1,3,2,projection="3d"); draw(ax,["sv","gall","legs"],-38,-50); ax.set_title("underside: servo + 4 gussets (red) + legs",fontsize=10)
ax=fig.add_subplot(1,3,3,projection="3d"); draw(ax,["arm"],90,-90); ax.set_title("arm v2 top (straight edges)",fontsize=10)
plt.tight_layout(); plt.savefig("v2/v2_preview.png",dpi=100)
