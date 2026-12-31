# Bản đồ mã nguồn tránh vật cản

Mọi đường dẫn tính từ `robot7dof_bridge/robot7dof_bridge/`, trừ khi ghi khác. Đơn vị trong mã: m, rad, s; hệ `world`. Tên biến có đuôi `_mm`, `_deg`, `_ms` thì theo đuôi.

## 1. Dữ liệu đi qua đâu

```
camera ─ obstacle_detector ─ /obstacles/json ─┬─ vision_scene_sync ─ khối cam_obs_* trong Planning Scene ─ (A) lập đường, (B) giám sát
         (robot7dof_vision)                   ├─ online_exec / online_worker ─ vật ĐANG chuyển động ─────── (C) CBF-QP 100 Hz
                                              └─ bridge_node ─ servo_guard ────────────────────────────── (D) chặn cuối trước MCU
```

| Tầng | Khi nào | Vào từ | File chính |
|---|---|---|---|
| A. Lập đường | trước mỗi đoạn đi xa | `far_move.go_joints_cbf` | `cbf_plan.py` (ba tầng), `cbf_qp.follow_path`, `shape_opt.py` (uốn mượt) |
| A'. Đoạn thẳng gắp/thả | tiến, nhấc, hạ, lùi | `pick_place._straight` | `cbf_qp.quiet_line` (ít đổi chiều khớp) → `track_line` |
| B. Giám sát lúc chạy | cảnh đổi khi robot đang đi | `motion_exec._watch` | `path_monitor.py` |
| C. Trực tuyến | có vật cản động ở gần | `motion_exec._handoff_online` | `online_exec.control_loop`, `online_cbf.OnlineTracker` |
| C'. Né lúc đứng yên | robot đang chờ, đang tìm tư thế gắp, đang lập đường, chờ MoveIt hoặc đang mở kẹp tay không mà vật động lao tới | `motion_exec.guard_here` (cần `--online`); việc dài chạy ở luồng nền qua `far_move.guarded` | như C, không có đường nào để đi |
| D. Chặn cuối | mọi điểm của tầng C | `bridge_node._servo_cmd` | `servo_guard.py`, `safety.py` (ISO 10218-2) |

Khoảng cách và pháp tuyến của cả bốn tầng đều từ `geom.py` (mesh thật, bản sao Planning Scene) và `kin.py`; vật cản động thêm `dyn_obstacles.py`.

## 2. Mỗi file làm gì

| File | Nội dung | Đọc hàm nào trước |
|---|---|---|
| `cbf_qp.py` | bài toán QP một bước, bộ nhớ mặt phẳng, bám đường | `barrier_rows` → `cbf_step` → `follow_path` |
| `pick_access.py` (`j1_*`, `precise_line`) | khử độ rơ J1: quay lấy rơ một chiều rồi giữ J1 khi hạ | `TEST_j1_backlash.md` |
| `cbf_plan.py` | tầng 1 thẳng, tầng 2 điểm vòng, tầng 3 cây tìm kiếm | `plan` |
| `online_cbf.py` | QP có giới hạn gia tốc và biến nới, đồng hồ đường đi; hãm sớm trước vật tĩnh theo tốc độ đang chạy (`brake_rows`, `reach`) | `online_qp` → `OnlineTracker.step` |
| `online_exec.py` | vòng 100 Hz, bộ đệm MCU (`McuLink`), chờ vật đi (`ClearWait`) | `control_loop` |
| `online_worker.py` | chạy `control_loop` trong tiến trình riêng; MoveIt im thì vẫn né, chưa tiến | `_Runtime.ready_for` |
| `escape.py` | thử trước 82 cách chuyển động khớp trong 2.6 s, chọn hướng né rồi giao cho QP; giữa hai mốc giờ có nội suy để vật nhanh không "xuyên" qua tay | `EscapePlanner.step` |
| `geom.SceneMirror` | bản sao Planning Scene, nhiều luồng dùng chung: luồng nào gặp lúc luồng khác đang hỏi thì chờ có cảnh mới | `refresh`, `stale` |
| `dyn_obstacles.py` | đọc `/obstacles/json`, giữ vật cản khi mất camera, đo thời gian phản ứng | `ObstacleStore` |
| `safety.py`, `servo_guard.py` | khoảng cách bảo vệ SSM, hãm hoặc dừng điểm lệnh; bù điểm đang bay theo `ack` (JointState.effort của `/robot/servo_cmd`) | `SSMMonitor` |
| `far_move.py` | chọn bộ lập đường, lập lại, dùng đường đã lập trước | `go_joints_cbf` |
| `far_move._wait_scene`, `pick_place._when_clear` | vật cản mới chắn hẳn: đứng yên chờ nó đi rồi lập lại (tối đa 45 s), không bỏ chu trình | `_when_clear` |
| `move_pose.move_gripper` | đóng / mở kẹp, tự kiểm va chạm dọc hành trình ngón, bỏ qua khối camera của chính vật gắp | |
| `motion_exec.py` | nạp trước xuống MCU, giám sát, dừng, chuyển sang tầng C | `_execute` → `_watch` |
| `path_monitor.py` | robot đang ở đâu trên đường, phần còn lại có va chạm không | `PathProgress`, `path_invalid` |
| `path_timing.py`, `arm_const.py` | luật thời gian, hằng số của tay | |
| `../../robot7dof_vision/robot7dof_vision/obstacles.py` | gom điểm, theo dõi, vận tốc, vật bị tay che | `Tracker` |

## 3. Tham số an toàn nằm ở đâu

| Đại lượng | Nơi đặt | Ghi chú |
|---|---|---|
| Khoảng cách `d_s`, `d_act` | `CBFParams` trong `cbf_qp.py` | tầng A, B, C |
| Gia tốc khớp lớn nhất | `online_f1_acc_dps2` trong `config/bridge.yaml` | 120 °/s², đúng trần của driver |
| `T_r`, `a_stop` | `ssm_T_r`, `ssm_a_stop` trong `config/bridge.yaml` | `T_r` là mức sàn, lúc chạy lấy số đo từ luồng camera nếu lớn hơn. `a_stop` 0.5 m/s² suy từ driver, **chưa đo trên robot** (đo bằng `stop_test`, xem `TEST_vat_can_that.md`) |

Tầng C lấy các tham số này từ `/robot_bridge` lúc khởi động nên chỉ cần sửa `bridge.yaml`.

**`ssm_entering_is_human`:** vật đi vào từ mép ảnh (`motion = entering`) có thể là tay người, nên khoảng cách bảo vệ tính theo tốc độ người. Vì vậy robot chậm lại hoặc dừng khi vật còn khá xa, đó là chủ ý.

## 4. Gỡ lỗi: thấy gì thì xem đâu

| Dòng in / hiện tượng | Nghĩa | Xem |
|---|---|---|
| `Planning Scene đổi ở giây …: phần đường còn lại va chạm` | tầng B dừng đúng | `motion_exec._watch_scene`, `path_monitor.path_invalid` |
| không dừng dù vật đã chắn | vật chưa vào Planning Scene, hoặc nằm trong danh sách bỏ qua | `/obstacles/json`, rồi `PickPlace.excl` và `_ghost_ids` |
| `thẳng bị chặn -> tầng 2` / `tầng 3` | đường thẳng khớp bị chặn, đang tìm vòng | `cbf_plan.plan` |
| `vật cản mới cách điểm đích … mm` | bỏ điểm đích, chọn tư thế khác | `far_move._goal_clearance`, `pick_access.access` |
| `bị chặn: ràng buộc an toàn giữ robot lại` | QP không còn hướng tiến | `cbf_qp._stuck_reason` |
| `khớp quay lui X°` lớn hơn khoảng 1° | đoạn thẳng phải đổi chiều khớp (sát vật cản hoặc giới hạn), dễ rung nhẹ do độ rơ | `cbf_qp.quiet_line` |
| `có vật cản mới (...)`, `đứng yên chờ, tối đa … s` | vật vừa tới chắn mọi đường; robot chờ nó đi | `pick_place._when_clear` |
| `còn vướng khối camera của vật vừa gắp` | camera chưa gỡ khối của vật vừa nhấc, tay nhấc thêm 60 mm cho qua | `pick_place._leave_ghost` |
| `mù N chu kỳ` | mất luồng camera, robot đứng yên | `ObstacleStore.blind` |
| `T_r … ms` tăng cao | camera chậm: chạy `ros2 run robot7dof_vision camera_rate` | `ObstacleStore.reaction_s` |
| `bộ đệm MCU thấp nhất 0 điểm`, `tính bù` nhiều | máy tính khựng | `online_exec.McuLink` |
| `chủ động né N s (J1+ J2-)` | tầng C đang theo một hướng né đã chọn; trong ngoặc là hướng cuối cùng | `escape.py` |
| `từ lúc phát hiện tới lệnh né đầu tiên N ms` | robot dừng quỹ đạo nạp trước rồi mở phiên trực tuyến; robot ảo 176-243 ms | `motion_exec._handoff_online` |
| `vật cản động tới gần lúc robot đang đứng chờ: né tại chỗ` | tầng C', né xong thì lập lại đường từ chỗ mới | `motion_exec.guard_here` |
| `không canh được vật cản nữa (...)`, `move_group trả lời lại sau … s` | MoveIt treo: robot đứng lại trên đường sau 0.3 s (có `--online`), quá 1 s thì bỏ quỹ đạo, chờ tối đa 30 s rồi lập lại | `motion_exec._pause_mute`, `wait_moveit` |
| `mất camera (...): không biết vật cản đã đi chưa, thôi chờ` | camera chết lúc đang chờ vật đi: báo lỗi sau vài giây, không chờ hết 45 s | `far_move._wait_scene_quiet`, `online_exec.BLIND_GIVE_S` |
| `tiến trình điều khiển riêng treo` | tiến trình 100 Hz không báo gì 5 s: bỏ nó, lần sau chạy trong tiến trình chính | `online_worker.WorkerHandle.run` |
| `giám sát ghi đè N` | tầng D sửa lệnh của tầng C | `servo_guard.py`; phía bộ điều khiển: `McuLink.on_state`, `slower` |

Biến môi trường ghi dữ liệu:

| Biến | Ghi ra |
|---|---|
| `ROBOT7DOF_DUMP_FAR=/tmp/far.jsonl` | mỗi bài toán đi xa một dòng, chạy lại bằng `test/planner_bench.py` |
| `ROBOT7DOF_ONLINE_DUMP=/tmp/online.jsonl` | số liệu từng lần chạy tầng C |
| `ROBOT7DOF_ONLINE_QLOG=/tmp/q.csv` | từng điểm 100 Hz đã gửi |

## 5. Sửa gì thì chạy test nào

| Sửa | Chạy (trong `robot7dof_bridge/`) |
|---|---|
| `cbf_qp`, `cbf_plan`, `shape_opt` | `python3 -m pytest -q test/test_quiet_line.py test/test_cbf.py test/test_cbf_plan.py test/test_shape_opt.py` |
| `online_*`, `dyn_obstacles`, `safety`, `servo_guard` | `python3 -m pytest -q test/test_online.py test/test_escape.py test/test_mcu_link.py` |
| `motion_exec`, `path_monitor`, `far_move` | `python3 -m pytest -q test/test_monitor.py test/test_phase2.py test/test_stop_hold.py test/test_block_wait.py test/test_review_31_12.py test/test_review_31_12_lan3.py test/test_loop_closed.py` |
| chọn hướng gắp | `python3 -m pytest -q test/test_grasp_auto.py` |
| cả hệ, có robot ảo | `bash test/exp_semistatic.sh approach cbfplan`, `bash test/exp_dynamic.sh cross_phai online 0.2` |

## 6. Lấy số liệu

| Việc | Lệnh |
|---|---|
| So các bộ lập đường trên robot ảo, lặp N lần | `bash test/run_repeat.sh scenes N`, `bash test/run_repeat.sh semi N` (`METHODS="cbfplan cbf moveit"`) |
| Lặp trên robot thật, có ghi chạm và khe hở | `pick_loop -n 10 --confirm --note --log-dir <thư mục> ...` |
| Gộp các thư mục trên thành bảng | `results_table <thư mục> ... --csv bang.csv` |
| Gia tốc dừng, thời gian dừng | `stop_test --joint 1 --deg 40 --dur 2.5 --repeat 6` |
| So cách xử lý vật cản động trên robot ảo | `bash test/run_dynamic.sh 3` (`METHODS="online noesc offline moveit"`) |
| Hàng trăm vật cản động ngẫu nhiên, không cần ROS | `python3 test/dyn_bench.py -n 100 --csv kq.csv` |
| Vòng kín, không cần ROS: vật động, hai vật, camera và MoveIt trục trặc, vật đặt thêm, nhiều sự cố trùng nhau (25 nhóm) | `python3 test/loop_suite.py -n 12 --csv kq.csv`, một ca: `--only treo:0` |
| Dáng gập sâu ở chỗ gắp (`ROBOT7DOF_ELBOW=fold`, `pick_access.elbow_fold`): được khi vật lao vào khuỷu, mất khi vật cắt ngang sát đế từ bên phải | `python3 test/exp_elbow.py --seed 405 -n 9` |
| Vùng chuyển tiếp: thời gian tới lúc chạm, sai số camera, thời điểm đặt vật | `python3 test/loop_edges.py dang_chay --seed 6 -n 24` (hoặc `dung_yen`, `sai_so`, `luc_dat`) |
| Bộ lập đường tĩnh, 8 nhóm cảnh ngẫu nhiên | `python3 test/avoid_suite.py -n 25 --csv kq.csv` |
| MoveIt treo lúc robot đang chạy (chỉ robot ảo) | `python3 test/exp_fault.py --hang 12 --online` |
| Vật lao vào lúc đang chờ MoveIt / đúng lúc MoveIt treo / lúc đang tìm tư thế gắp (chỉ robot ảo) | `bash test/exp_standing.sh phai 0.2` / `DELAY=0.9 DIST=300 STOP_AT=90 bash test/exp_standing.sh phai 0.2` / `bash test/exp_search.sh phai 0.2` |
| Nhịp camera, `T_r` | `ros2 run robot7dof_vision camera_rate` |
