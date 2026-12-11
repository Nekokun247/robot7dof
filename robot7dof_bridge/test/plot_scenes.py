"""Vẽ bố trí các kịch bản trong config/scenes nhìn từ trên xuống -> config/scenes/scenes_top.png.
Chạy: python3 test/plot_scenes.py        (kịch bản S*: scenes_top.png, scenes_3d.png)
      PREFIX=A python3 test/plot_scenes.py  (kịch bản so sánh A*: scenes_top_A.png, scenes_3d_A.png)
Cần matplotlib, scipy, pyyaml."""
import glob, math, os, yaml, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from scipy.spatial import ConvexHull
def R(rpy):
    r,p,y=[math.radians(v) for v in rpy]
    Rx=np.array([[1,0,0],[0,math.cos(r),-math.sin(r)],[0,math.sin(r),math.cos(r)]])
    Ry=np.array([[math.cos(p),0,math.sin(p)],[0,1,0],[-math.sin(p),0,math.cos(p)]])
    Rz=np.array([[math.cos(y),-math.sin(y),0],[math.sin(y),math.cos(y),0],[0,0,1]])
    return Rz@Ry@Rx
def draw(ax,o,fc,ec,lw=1.0,z=2):
    if o["type"]=="cylinder":
        ax.add_patch(Circle(o["position"][:2],o["size"][1],fc=fc,ec=ec,lw=lw,zorder=z)); return
    sx,sy,sz=o["size"]; Rm=R(o.get("rpy",[0,0,o.get("yaw",0)]))
    pts=np.array([[a*sx/2,b*sy/2,c*sz/2] for a in(-1,1) for b in(-1,1) for c in(-1,1)])@Rm.T+np.array(o["position"])
    h=ConvexHull(pts[:,:2]); ax.add_patch(Polygon(pts[h.vertices,:2],fc=fc,ec=ec,lw=lw,zorder=z))
BX, BY = 70.0, 250.0                 # đế robot trong hệ world (mm): world -> base_link = [70, 250, 0]
PREFIX=os.environ.get("PREFIX","S"); SUF="" if PREFIX=="S" else "_"+PREFIX
files=sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "scenes", PREFIX+"*.yaml")))
NC=min(5,len(files)); NR=(len(files)+4)//5
fig,axs=plt.subplots(NR,NC,figsize=(3.2*NC,3.6*NR+0.4),dpi=150,squeeze=False)
for ax,f in zip(axs.flat,files):
    d=yaml.safe_load(open(f)); name=os.path.basename(f)[:-5]
    ax.add_patch(Polygon([(0,0),(600,0),(600,500),(0,500)],fc="none",ec="#c98a3c",lw=1.5,ls="--",zorder=0))
    ax.add_patch(Circle((BX,BY),45,fc="#d9d6cf",ec="#8a877f",zorder=1)); ax.text(BX,BY-75,"đế",ha="center",fontsize=7,color="#555")
    ax.plot([BX,BX+272],[BY,BY],color="#b9b5ab",lw=6,solid_capstyle="round",zorder=1)
    for o in d.get("obstacles",[]): draw(ax,o,"#e9e6df","#6f6c66")
    for o in d.get("objects",[]): draw(ax,o,"#2f6fde","#1d4ea6",z=3)
    for k,(x,y,yw) in d.get("places",{}).items():
        ax.plot(x,y,marker="x",ms=9,mew=2,color="#d1495b",zorder=4)
        ax.annotate("",xy=(x+40*math.cos(math.radians(yw)),y+40*math.sin(math.radians(yw))),xytext=(x,y),arrowprops=dict(arrowstyle="->",color="#d1495b",lw=1),zorder=4)
    g=d["pick"].get("grasp_rpy") and f"rpy {d['pick']['grasp_rpy']}" or d["pick"].get("grasp","top")
    ax.set_title(f"{name}\ngắp: {g}",fontsize=9)
    ax.set_xlim(-20,620); ax.set_ylim(-20,520); ax.set_aspect("equal"); ax.tick_params(labelsize=7)
    ax.grid(color="#eee",lw=0.6)
fig.text(0.5,0.015,"Nhìn từ trên xuống (x, y mm, hệ world). Xám: vật cản (hình chiếu; hộp nghiêng vẽ theo bao lồi). Xanh: vật cần gắp. ✕ đỏ + mũi tên: chỗ thả và yaw. Thanh xám nhạt: tay ở home. Khung nét đứt cam: mép ván (x 0…600, y 0…500); đế robot tại (70, 250).",ha="center",fontsize=9,color="#444")
plt.tight_layout(rect=(0,0.04,1,1)); plt.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "scenes", "scenes_top"+SUF+".png")); print("ok")


# ---------------- hình 3D: ván, robot ở home (đường nối gốc các khâu), vật cản, vật
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from robot7dof_bridge import kin  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402


def box_faces(o):
    sx, sy, sz = o["size"]
    Rm = R(o.get("rpy", [0, 0, o.get("yaw", 0)]))
    c = np.array([[a * sx / 2, b * sy / 2, z * sz / 2] for a in (-1, 1) for b in (-1, 1) for z in (-1, 1)]) @ Rm.T \
        + np.array(o["position"])
    idx = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [[c[i] for i in f] for f in idx]


def cyl_faces(o, n=24):
    h, r = o["size"]
    x, y, z = o["position"]
    t = np.linspace(0, 2 * np.pi, n + 1)
    lo = [(x + r * np.cos(a), y + r * np.sin(a), z - h / 2) for a in t]
    hi = [(x + r * np.cos(a), y + r * np.sin(a), z + h / 2) for a in t]
    return [lo, hi] + [[lo[i], lo[i + 1], hi[i + 1], hi[i]] for i in range(n)]


F = kin.fk_frames(np.zeros(7))
arm = np.array([f[:3, 3] * 1000 for f in F]) + np.array([BX, BY, 0])
fig = plt.figure(figsize=(3.2 * NC, 3.8 * NR + 0.4), dpi=140)
for i, f in enumerate(files):
    ax = fig.add_subplot(NR, NC, i + 1, projection="3d")
    d = yaml.safe_load(open(f))
    name = os.path.basename(f)[:-5]
    ax.add_collection3d(Poly3DCollection([[(0, 0, 0), (600, 0, 0), (600, 500, 0), (0, 500, 0)]],
                                         facecolor="#3a3a3a", alpha=0.25, edgecolor="#c98a3c"))
    ax.plot(arm[:, 0], arm[:, 1], arm[:, 2], color="#e07b1f", lw=3, marker="o", ms=2.5)
    for o in d.get("obstacles", []):
        ax.add_collection3d(Poly3DCollection(cyl_faces(o) if o["type"] == "cylinder" else box_faces(o),
                                             facecolor="#3ec13e", edgecolor="#1f7a1f", lw=0.3, alpha=0.55))
    for o in d.get("objects", []):
        ax.add_collection3d(Poly3DCollection(cyl_faces(o) if o["type"] == "cylinder" else box_faces(o),
                                             facecolor="#2f6fde", edgecolor="#1d4ea6", lw=0.3, alpha=0.9))
    for k, (x, y, yw) in d.get("places", {}).items():
        ax.scatter([x], [y], [0], marker="x", s=40, color="#d1495b")
    ax.set_xlim(0, 600); ax.set_ylim(0, 500); ax.set_zlim(0, 400)
    ax.set_box_aspect((600, 500, 400)); ax.view_init(elev=28, azim=-125)
    ax.set_title(name, fontsize=9); ax.tick_params(labelsize=6)
fig.text(0.5, 0.01, "Nhìn 3D (mm). Cam: robot ở home (nối gốc các khâu). Xanh lá: vật cản. Xanh dương: vật. ✕: chỗ thả. "
         "Mặt xám viền cam: ván.", ha="center", fontsize=9, color="#444")
plt.tight_layout(rect=(0, 0.03, 1, 1))
plt.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "scenes", "scenes_3d"+SUF+".png"))
print("ok 3d")
