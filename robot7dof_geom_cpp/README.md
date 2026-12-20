# robot7dof_geom_cpp — lõi C++ của `robot7dof_bridge/geom.py`

Module Python `_geom_core` (pybind11 + coal C++), dùng cho khoảng cách và kiểm tra va chạm robot–vật cản / tự va chạm.

`geom.py` tự dùng module này nếu import được, không thì chạy bản Python như trước. Python vẫn giữ phần đọc URDF,
Planning Scene, ACM và danh sách cặp (làm một lần mỗi phiên bản cảnh) cùng FK. C++ làm phần chạy mỗi truy vấn:
đặt hình, lọc cặp bằng mặt cầu bao và bao lồi, rồi tính khoảng cách / va chạm chính xác bằng coal. Khi tính, module
**nhả GIL**, nên các luồng Python khác (lập trước, executor ROS) chạy song song được.

## Build

Cần: `coal` cho Python (`pip install coal`, như `geom.py` đang dùng; gói cmeel có sẵn header và thư viện C++) và
pybind11 (`ros-jazzy-pybind11-vendor`, `pybind11-dev` hoặc `pip install pybind11`).

```bash
cd ~/ros2_ws && colcon build --packages-select robot7dof_geom_cpp && source install/setup.bash
python3 -c "import robot7dof_geom_cpp; print('lõi C++ OK')"
```

Thiếu coal hoặc pybind11 thì CMake chỉ cảnh báo và bỏ qua module (workspace vẫn build được), `geom.py` chạy bản Python.

## Bật / tắt / kiểm chéo

- `ROBOT7DOF_GEOM_CPP=0`: dùng bản Python.
- `ROBOT7DOF_GEOM_XCHECK=1`: mỗi truy vấn chạy cả hai bản, in `[geom XCHECK] ... LỆCH` nếu kết quả khác nhau.
  Chậm gấp đôi, chỉ dùng để chẩn đoán.
- `robot7dof_bridge/test/test_geom_cpp.py`: 400 tư thế ngẫu nhiên, robot + khung camera, hộp / trụ / cầu / nón /
  mesh, vật đang cầm. C++ phải trùng Python tới 1e-9 m ở `distances`, `valid`, `clear_of`, `check` và khoảng cách tới
  vật cản động.
- `robot7dof_bridge/test/geom_xcheck.py` (cần robot ảo chạy): so với scene_tools / MoveIt.

## Số đo (17/12, máy 2 nhân)

| Truy vấn | Python | C++ |
|---|---|---|
| `distances` (< 60 mm, gồm tự va chạm) | 0.56 ms | 0.27 ms |
| `valid` | 0.26 ms | 0.10 ms |
| `clear_of` | 0.22 ms | 0.10 ms |
| `check` + khoảng cách nhỏ nhất | 0.51 ms | 0.26 ms |
| khoảng cách tới vật cản động | 0.19 ms | 0.14 ms |

Riêng phần C++ của `distances` mất 0.16 ms cho 192 cặp. Mọi thân robot đều lồi nên mỗi cặp là một lần GJK của coal;
đây gần là mức sàn của thư viện. Phần còn lại là FK (0.05 ms) và dựng kết quả trong Python.
