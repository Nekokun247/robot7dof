"""Mô hình vật cản trong Gazebo và cách đặt tên để đồng bộ sang Planning Scene.

Tên model trong Gazebo mang luôn kích thước, nên node scene_sync không cần sổ ghi riêng:
    <id>__b_<dài x>_<rộng y>_<cao z>     hộp,  mm          vd  wall__b_220_40_180
    <id>__c_<cao>_<bán kính>             trụ,  mm          vd  pole1__c_250_20
Planning Scene dùng <id>. Model không theo mẫu này (robot, vật cần gắp "cube", mặt đất) thì không đồng bộ.
Mọi toạ độ ở đây theo hệ world của dự án: gốc ở góc ván, mặt ván z = 0, đơn vị mm và độ.
"""
import math
import re

NAME_RE = re.compile(r"^(?P<id>[A-Za-z0-9_\-]+?)__(?P<k>[bc])_(?P<s>\d+(?:_\d+){1,2})$")


def encode(oid, kind, size_mm):
    s = "_".join(str(int(round(v))) for v in size_mm)
    return f"{oid}__{'b' if kind == 'box' else 'c'}_{s}"


def decode(name):
    """'wall__b_220_40_180' -> ('wall', 'box', [220, 40, 180]); không khớp mẫu -> None."""
    m = NAME_RE.match(name)
    if not m:
        return None
    size = [float(v) for v in m.group("s").split("_")]
    kind = "box" if m.group("k") == "b" else "cylinder"
    if (kind == "box" and len(size) != 3) or (kind == "cylinder" and len(size) != 2):
        return None
    return m.group("id"), kind, size


def _geom(kind, size_mm):
    if kind == "box":
        sx, sy, sz = [v / 1000 for v in size_mm]
        return f"<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>"
    h, r = [v / 1000 for v in size_mm]
    return f"<cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder>"


def model_sdf(name, kind, size_mm, pos_mm, yaw_deg=0.0, static=True, rgba=(0.25, 0.75, 0.25, 1), mass=0.2,
              mu=1.0):
    """Chuỗi SDF của một hộp / trụ. pos_mm = tâm hình (hệ world, mm)."""
    x, y, z = [v / 1000 for v in pos_mm]
    g = _geom(kind, size_mm)
    col = " ".join(f"{c:.2f}" for c in rgba)
    if kind == "box":
        sx, sy, sz = [v / 1000 for v in size_mm]
        ixx, iyy, izz = mass * (sy * sy + sz * sz) / 12, mass * (sx * sx + sz * sz) / 12, mass * (sx * sx + sy * sy) / 12
    else:
        h, r = [v / 1000 for v in size_mm]
        ixx = iyy = mass * (3 * r * r + h * h) / 12
        izz = mass * r * r / 2
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>{'true' if static else 'false'}</static>
    <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {math.radians(yaw_deg):.5f}</pose>
    <link name="link">
      <inertial><mass>{mass}</mass>
        <inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="c"><geometry>{g}</geometry>
        <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry>{g}</geometry>
        <material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>
    </link>
  </model>
</sdf>"""


def models_from_scene(cfg):
    """Từ file kịch bản (yaml đã đọc): danh sách (tên model, kind, size, pos, yaw, static, màu).
    Vật cản -> tên mã hoá (được đồng bộ); vật cần gắp -> giữ nguyên id, động (có trọng lực), không đồng bộ."""
    out = []
    for o in cfg.get("obstacles") or []:
        kind = o.get("type", "box")
        out.append((encode(o["id"], kind, o["size"]), kind, o["size"], o["position"], o.get("yaw", 0), True,
                    (0.25, 0.75, 0.25, 1)))
    for o in cfg.get("objects") or []:
        kind = o.get("type", "box")
        out.append((o["id"], kind, o["size"], o["position"], o.get("yaw", 0), False, (0.18, 0.43, 0.87, 1)))
    return out
