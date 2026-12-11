"""Sinh file world SDF: mặt đất, ánh sáng, khung camera và camera độ sâu ảo nhìn thẳng xuống.

Khung camera theo CAD của người dùng (meshes/cam_frame.STL, toạ độ world): cột 2020 đứng ở mép ván x = 580…600,
tay đòn 2020 vươn tới camera. Hình khung (mesh) nằm trong workcell.urdf.xacro; ở đây chỉ có các HỘP bao của khung
(id cam_*, mã hoá kích thước) để scene_sync đưa vào Planning Scene và để Gazebo có va chạm.
Tham số (mm, hệ world của dự án: gốc ở góc ván, mặt ván z = 0):
  cam_x, cam_y, cam_z   gốc camera = giữa mặt kính, mặc định (393.13, 250, 706.6) theo CAD
Camera ảo bắt chước Orbbec Gemini đã đo ở giai đoạn 6: 640×480, fx = fy ≈ 454 px (ngang ≈ 70°), 30 fps,
độ sâu 0.25–2.5 m, nhiễu độ sâu σ ≈ 1.5 mm. Ảnh độ sâu đã căn theo ảnh màu (cùng khung camera_color_optical_frame).
"""
import math

from robot7dof_gazebo.shapes import encode

FX = 453.8
W, H = 640, 480
HFOV = 2 * math.atan(W / 2 / FX)


# Hộp bao khung camera, đo từ meshes/cam_frame.STL (mm, hệ world): (id, kích thước, tâm)
FRAME_PARTS = [
    ("cam_foot", [48.0, 76.0, 30.0], [576.0, 250.0, 15.0]),          # đế + ke bắt xuống ván
    ("cam_column", [20.0, 20.0, 801.0], [590.0, 250.0, 400.5]),      # cột 2020
    ("cam_brace", [34.0, 16.0, 126.0], [563.5, 250.0, 737.5]),       # ke góc cột – tay đòn
    ("cam_arm", [200.0, 20.0, 20.0], [480.0, 250.0, 737.7]),         # tay đòn 2020
    ("cam_body", [27.0, 70.0, 23.0], [393.1, 250.0, 716.5]),         # camera + gá
]


def _static_box(name, size, pos, yaw=0.0, rgba="0.7 0.7 0.72 1", visible=True):
    sx, sy, sz = [v / 1000 for v in size]
    x, y, z = [v / 1000 for v in pos]
    g = f"<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>"
    vis = (f'<visual name="v"><geometry>{g}</geometry><material><ambient>{rgba}</ambient>'
           f'<diffuse>{rgba}</diffuse></material></visual>') if visible else ""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {math.radians(yaw):.5f}</pose>
      <link name="link">
        <collision name="c"><geometry>{g}</geometry></collision>
        {vis}
      </link>
    </model>"""


def make_world(cam=(393.13, 250.0, 706.6), name="workcell", depth_noise_m=0.0015, fps=30, frame_visible=False):
    """frame_visible=False: khung đã vẽ bằng mesh trong URDF workcell, hộp bao chỉ có va chạm (không hiện)."""
    cx, cy, cz = cam
    frame = "".join(_static_box(encode(i, "box", sz), sz, p, 0.0, visible=frame_visible) for i, sz, p in FRAME_PARTS)
    # khung camera: x tới (nhìn), y trái, z lên. Quay sao cho x nhìn xuống (−z world), chiều ngang ảnh dọc +x world
    # (cạnh 600 mm của ván nằm theo chiều 640 px). R = Rz(90°)·Ry(90°) -> rpy = (0, π/2, π/2)
    cam = f"""
    <model name="camera">
      <static>true</static>
      <pose>{cx / 1000:.4f} {cy / 1000:.4f} {cz / 1000:.4f} 0 1.570796 1.570796</pose>
      <link name="camera_link">
        <sensor name="rgbd" type="rgbd_camera">
          <always_on>true</always_on>
          <update_rate>{fps}</update_rate>
          <topic>camera</topic>
          <gz_frame_id>camera_color_optical_frame</gz_frame_id>
          <camera>
            <horizontal_fov>{HFOV:.5f}</horizontal_fov>
            <image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
            <clip><near>0.25</near><far>2.5</far></clip>
            <depth_camera><clip><near>0.25</near><far>2.5</far></clip></depth_camera>
            <noise><type>gaussian</type><mean>0</mean><stddev>{depth_noise_m}</stddev></noise>
          </camera>
        </sensor>
      </link>
    </model>"""
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0.3 0.25 3 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <pose>0 0 -0.03 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual>
      </link>
    </model>{frame}{cam}
  </world>
</sdf>
"""
