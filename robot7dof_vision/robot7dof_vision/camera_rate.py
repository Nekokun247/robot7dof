"""Camera tụt khung ở đâu: ngay ở driver / USB, trên đường truyền ROS, hay ở các node xử lý phía sau.

    ros2 run robot7dof_vision camera_rate                 # hai giai đoạn, 10 s mỗi giai đoạn
    ros2 run robot7dof_vision camera_rate --seconds 20 --nominal 30

Chạy hai lần để tách nguyên nhân:
  1. chỉ có camera:  ros2 launch robot7dof_vision camera.launch.py filter:=false enhance:=false tf:=false
  2. đủ mọi node:    launch như lúc chạy robot thật.

Giai đoạn 1 chỉ nhận camera_info (vài trăm byte, không thể rơi vì đường truyền): nhịp này là nhịp driver thật sự lấy được khung.
Giai đoạn 2 nhận thêm ảnh gốc: ít hơn camera_info thì khung rơi trên đường truyền.
Với /obstacles/json in thêm tuổi tin (giờ nhận − giờ chụp) và thời gian phản ứng T_r = chu kỳ + tuổi + 0.10 s, đúng công thức của tầng an toàn.
"""
import argparse
import glob
import json
import os
import statistics as st
import sys
import time

INFO = {"màu": "/camera/color/camera_info", "độ sâu": "/camera/depth/camera_info"}
IMAGE = {"màu": "/camera/color/image_raw", "độ sâu": "/camera/depth/image_raw"}
AFTER = {"độ sâu làn nhanh": "/camera/depth_fast/image_raw", "độ sâu đã lọc": "/camera/depth_filtered/image_raw"}
OBST = "/obstacles/json"
T_ACT_S = 0.10            # s, trùng dyn_obstacles.T_ACT_S
LOW = 0.85                # dưới chừng này của nhịp danh định thì coi là tụt


def rate(stamps):
    """(Hz theo giờ chụp, khoảng cách giữa hai khung: trung vị và lớn nhất, ms). None khi chưa đủ khung."""
    s = sorted(set(stamps))
    if len(s) < 3:
        return None
    gaps = [b - a for a, b in zip(s, s[1:])]
    return (len(s) - 1) / (s[-1] - s[0]), 1000 * st.median(gaps), 1000 * max(gaps)


def verdict(info_hz, image_hz, nominal, median_gap_ms=None):
    """Kết luận cho một luồng ảnh. info_hz: nhịp camera_info; image_hz: nhịp ảnh gốc nhận được."""
    if info_hz is None:
        return "không nhận được camera_info: driver chưa chạy, hoặc tên topic khác"
    if info_hz < LOW * nominal:
        if median_gap_ms is not None and median_gap_ms < 1.3 * 1000 / nominal:
            how = "phần lớn khung vẫn đều nhịp nhưng thỉnh thoảng mất cả cụm"
        else:
            how = f"khung thưa đều, cách nhau {median_gap_ms:.0f} ms" if median_gap_ms is not None else "khung thưa"
        return f"tụt NGAY Ở DRIVER / USB ({info_hz:.1f} Hz, danh định {nominal:g}): {how}"
    if image_hz is None:
        return "driver đủ nhịp nhưng không nhận được ảnh nào"
    if image_hz < LOW * info_hz:
        return f"driver đủ nhịp ({info_hz:.1f} Hz) nhưng ảnh chỉ tới {image_hz:.1f} Hz: rơi trên ĐƯỜNG TRUYỀN ROS hoặc máy quá tải"
    return f"đủ nhịp ({image_hz:.1f} Hz)"


def usb_text(root="/sys/bus/usb/devices", vendor="2bc5"):
    """Tốc độ cổng USB mà hệ điều hành báo cho camera Orbbec."""
    out = []
    for d in glob.glob(os.path.join(root, "*")):
        try:
            with open(os.path.join(d, "idVendor")) as f:
                if f.read().strip().lower() != vendor:
                    continue
            with open(os.path.join(d, "speed")) as f:
                out.append(f.read().strip())
        except OSError:
            continue
    if not out:
        return "không thấy camera Orbbec trong /sys/bus/usb (camera nối qua đường khác?)"
    v = min(float(x) for x in out)
    return f"cổng USB của camera: {v:.0f} Mbit/s" + (
        "  <-- USB 2: độ sâu 1280x800 Y12 ở 30 Hz cần khoảng 370 Mbit/s, gần hết sức tải thật của USB 2" if v <= 480 else "")


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header, String
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=10.0, help="thời gian đo mỗi giai đoạn (s)")
    ap.add_argument("--nominal", type=float, default=30.0, help="nhịp danh định của camera (Hz)")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node("camera_rate")

    def watch(topics, typ):
        """Đếm bằng giờ chụp trong header; nhận dạng thô để không tốn CPU giải mã ảnh."""
        got, subs = {k: [] for k in topics}, []
        for k, t in topics.items():
            def cb(raw, k=k):
                s = deserialize_message(raw, Header).stamp             # header là trường đầu tiên của cả hai loại tin
                got[k].append(s.sec + 1e-9 * s.nanosec)
            subs.append(node.create_subscription(typ, t, cb, qos_profile_sensor_data, raw=True))
        return got, subs

    def spin(sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def show(name, stamps):
        r = rate(stamps)
        print(f"  {name:<18}" + ("không có tin" if r is None else f"{r[0]:5.1f} Hz   khoảng cách khung: thường {r[1]:.0f} ms, dài nhất {r[2]:.0f} ms"))
        return r

    try:
        print(usb_text())
        print(f"tải máy (1 phút): {os.getloadavg()[0]:.1f} trên {os.cpu_count()} nhân")
        info, _s1 = watch(INFO, CameraInfo)
        obs = []
        node.create_subscription(String, OBST, lambda m: obs.append((time.time(), m.data)), 10)
        spin(1.0)
        for v in (*info.values(), obs):
            v.clear()
        spin(a.seconds)
        print(f"\nGiai đoạn 1: chỉ nhận camera_info ({a.seconds:.0f} s)")
        r1 = {k: show(k, v) for k, v in info.items()}
        obs1 = list(obs)

        after = {k: t for k, t in AFTER.items() if node.count_publishers(t)}
        img, _s2 = watch({**IMAGE, **after}, Image)
        spin(1.0)
        for v in (*info.values(), *img.values()):
            v.clear()
        spin(a.seconds)
        print(f"\nGiai đoạn 2: nhận thêm ảnh ({a.seconds:.0f} s)")
        r2 = {k: show("info " + k, v) for k, v in info.items()}
        ri = {k: show("ảnh " + k, v) for k, v in img.items()}

        if len(obs1) >= 3:
            t = [x[0] for x in obs1]
            per = (t[-1] - t[0]) / (len(t) - 1)
            age = st.median(x[0] - float(json.loads(x[1])["stamp"]) for x in obs1)
            print(f"\nvật cản ({OBST}): {1 / per:.1f} Hz, tuổi tin {1000 * age:.0f} ms  ->  T_r = {1000 * (per + max(age, 0.0) + T_ACT_S):.0f} ms")
        print("\nKẾT LUẬN")
        for k in INFO:
            i, m = r1[k], ri[k]
            print(f"  {k}: " + verdict(i and i[0], m and m[0], a.nominal, i and i[1]))
            if i and r2[k] and r2[k][0] < LOW * i[0]:
                print(f"    nhận thêm ảnh làm chính driver chậm lại ({i[0]:.1f} -> {r2[k][0]:.1f} Hz): máy quá tải hoặc driver bị nghẽn khi gửi")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
