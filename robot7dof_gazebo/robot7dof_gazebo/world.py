"""Sinh file world SDF: mặt đất, ánh sáng, khung camera chữ Γ (nhôm 2020) và camera độ sâu ảo nhìn thẳng xuống.

Tham số (mm, hệ world của dự án: gốc ở góc ván, mặt ván z = 0):
  cam_x, cam_y, cam_z   vị trí camera (tâm quang học), mặc định (300, 250, 700): giữa ván, cao 70 cm
  col_x, col_y          chân cột, mặc định (300, 510): ngay sau mép ván y = 500
Camera ảo bắt chước Orbbec Gemini đã đo ở giai đoạn 6: 640×480, fx = fy ≈ 454 px (ngang ≈ 70°), 30 fps,
độ sâu 0.25–2.5 m, nhiễu độ sâu σ ≈ 1.5 mm. Ảnh độ sâu đã căn theo ảnh màu (cùng khung camera_color_optical_frame).
"""
import math

from robot7dof_gazebo.shapes import encode

FX = 453.8
W, H = 640, 480
HFOV = 2 * math.atan(W / 2 / FX)


def column_parts(col_x, col_y, cam_x, cam_y, cam_z, prof=20.0):
    """Các khối của khung Γ: cột đứng, tay đòn ngang tới camera. Trả về [(id, size, pos)] (mm)."""
    top = cam_z + 40.0                                  # mặt dưới tay đòn cao hơn camera 40 mm (có gá)
    col_h = top + prof
    dx, dy = cam_x - col_x, cam_y - col_y
    arm_len = math.hypot(dx, dy) + prof / 2
    yaw = math.degrees(math.atan2(dy, dx))
    return [
        ("cam_column", [prof, prof, col_h], [col_x, col_y, col_h / 2], 0.0),
        ("cam_arm", [arm_len, prof, prof], [col_x + dx / 2, col_y + dy / 2, top + prof / 2], yaw),
        ("cam_mount", [70.0, 30.0, 30.0], [cam_x, cam_y, cam_z + 15.0], yaw),
    ]


def _static_box(name, size, pos, yaw, rgba="0.7 0.7 0.72 1"):
    sx, sy, sz = [v / 1000 for v in size]
    x, y, z = [v / 1000 for v in pos]
    g = f"<box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box>"
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {math.radians(yaw):.5f}</pose>
      <link name="link">
        <collision name="c"><geometry>{g}</geometry></collision>
        <visual name="v"><geometry>{g}</geometry><material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
      </link>
    </model>"""


def make_world(cam=(300.0, 250.0, 700.0), col=(300.0, 510.0), name="workcell", depth_noise_m=0.0015, fps=30):
    cx, cy, cz = cam
    parts = column_parts(col[0], col[1], cx, cy, cz)
    frame = "".join(_static_box(encode(i, "box", s), s, p, y) for i, s, p, y in parts)
    # khung camera: x tới (nhìn), y trái, z lên. Quay sao cho x nhìn xuống (−z world), chiều ngang ảnh dọc +x world
    # (cạnh 600 mm của ván nằm theo chiều 640 px). R = Rz(90°)·Ry(90°) -> rpy = (0, π/2, π/2)
    cam = f"""
    <model name="camera">
      <static>true</static>
      <pose>{cx / 1000:.4f} {cy / 1000:.4f} {cz / 1000:.4f} 0 1.570796 1.570796</pose>
      <link name="camera_link">
        <visual name="body"><geometry><box><size>0.019 0.068 0.025</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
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
