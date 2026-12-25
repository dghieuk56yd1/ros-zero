# Bản kiểm kê các nguồn tham chiếu

Mọi dữ kiện dưới đây lấy từ file đã đọc trong `_references/` hoặc từ lệnh đã chạy trong phiên kiểm kê ngày 2026-12-24. Chỗ nào chỉ suy ra từ code, chưa tái hiện, được ghi rõ **[đọc code]**. Chỗ nào đã chạy để kiểm chứng được ghi **[đã chạy]**.

## 1. Phạm vi và mức tin cậy

### 1.1. Nguồn và phiên bản đã khóa

| Ký hiệu | Nguồn | Commit | File theo dõi bởi git | Giấy phép |
|---|---|---|---|---|
| **A** | [`duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble`](https://github.com/duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble) | `f045c6c` (2026-12-19) | 212 | Không có file LICENSE ở gốc; `package.xml` ghi Apache-2.0 |
| **B** | [`hungnq676/sorting-robot-sim`](https://github.com/hungnq676/sorting-robot-sim) | `7f77631` (2026-12-22) | 168 | Không có file LICENSE ở gốc; `package.xml` ghi MIT |
| **C** | [`duonghieuk56yd1-ai/esp32-eye-in-hand-arm-ros2-humble`](https://github.com/duonghieuk56yd1-ai/esp32-eye-in-hand-arm-ros2-humble) | `7d6cc57` (2026-12-23) | 87 | Không có file LICENSE ở gốc; `package.xml` ghi MIT |
| **D** | [`pouya-mansournia/ros2-zero-to-robot`](https://github.com/pouya-mansournia/ros2-zero-to-robot) (mã nguồn của website) | `8948f1a` (2026-08-25) | 38 | CC BY 4.0 |

!!! warning "Website D: không truy cập được bản đang chạy"
    `https://pouya-mansournia.github.io/ros2-zero-to-robot/` bị network policy của môi trường chặn (HTTP 403 từ proxy). Nội dung được đọc từ **repo nguồn GitHub Pages** của chính website đó, đủ 20 chương và 2 phụ lục. Bản web có thể khác commit trên nếu tác giả triển khai từ nơi khác. Hình ảnh và SVG chưa được phân tích.

### 1.2. Đã đọc gì, chưa đọc gì

| Nguồn | Đã đọc toàn bộ | Chưa đọc hoặc chỉ lướt (không rút kết luận từ đây) |
|---|---|---|
| A | Firmware (`include`, `src`, `lib`, `tools`), toàn bộ package trong `ros2_ws/src` (config, launch, script, node, xacro), CI, 3 README chính, `buoi/phu_luc_g_cong_thuc.md`, mã nguồn `hoc/` và `encoder_test/` | Phần lớn 24 bài trong `buoi/` (chỉ xem mục lục và tìm từ khóa), nửa sau `docs/GIAI_DOAN_1_ESP32_LAPTOP.md`, `ros2_ws/docs/FREECAD_URDF.md`, file `.rviz`, `.mmd`, `cad/extract_sldasm.py`, file nhị phân |
| B | `controller/`, `sim/`, `ros2_ws/`, `config/`, `robot.xml`, `scene.xml`, `gen_robot.py`, `gen_world.py`, `run_fleet.py`, `check_world.py`, `main.tex`, `so_do_noi_day.md`, các README | `cad_dien.py`, `cad_robot.py`, `draw_*.py`, `exploded_robot.py`, `view_*.py`; một phần `test_agv.py`, `test_fleet.py`, `demo_pickup.py`; file CAD, ảnh, video, `.docx`, `.pdf` |
| C | Firmware, 6 package ROS 2, 15 script, `tools/arm_cli.py`, `docs/*.md`, CI | `moveit.rviz`, ảnh, PDF, cấu hình VS Code |
| D | Văn bản 20 chương + phụ lục A, B | Ảnh, SVG, repo đồng hành `warehouse-amr-ros2` |

### 1.3. Những gì đã chạy để kiểm chứng

| Phép thử | Kết quả | Giới hạn |
|---|---|---|
| A: 6 bộ unit test firmware | **66/66 pass** | PlatformIO registry bị chặn, nên biên dịch bằng `g++` với một shim Unity tối giản tự viết, không phải `pio test` |
| A: test Python không cần ROS (`test_auto_explore`, `test_calibrate_odom`, `test_packet`, `test_urdf`) | 10 + 11 + 27 + 13 = **61 pass** | Chạy trên Python 3.13, không phải 3.10 của Humble. Test cần ROS (`test_bringup_config`, `test_naming_consistency`) và lint **chưa chạy** |
| A: test Python cần ROS của `amr_lidar_bridge` (`test_scan_msg`, `test_bridge_node`) | 7 + 2 = **9 pass** | ROS 2 Humble của RoboStack (conda, Python 3.14), không phải Ubuntu 22.04; gói UDP giả lập, không có ESP32 |
| A: windup của bộ tích phân PID | **Tái hiện được**, xem [A-02](#a-weak) | Tải động cơ giả lập: bánh bị kẹt, vận tốc bằng 0 |
| B: `tools/run_fleet.py --minutes 8` (mặc định 1800 đơn/giờ) | 820 kiện/giờ sau phút 2, 116/555 lần lập kế hoạch thất bại, khoảng cách tâm nhỏ nhất **0.63 m** | MuJoCo 4.2.0, trong khi repo chỉ yêu cầu `mujoco>=3.2`; kết quả có thể khác theo phiên bản |
| B: đếm tiếp xúc robot–robot trong cùng kịch bản 8 phút | **Có 1 lần chạm** (khay `R09` và `R22`, $t = 424.4$ s, độ lún ghi được tối đa 0.3 mm), xem [B-05](#b-weak) | Một seed duy nhất |
| B: `Traffic.waits_for` với ô cụt đang bị chiếm | **Trả về `None`** dù robot đang bị chặn, xem [B-04](#b-weak) | Dựng tình huống 2 robot trên bản đồ thật |
| C: `arm_ibvs/test`, `arm_vision/test` | 7 + 10 = **17 pass** | Python 3.13, numpy 2.5.5 |

**Chưa chạy**: `colcon build`, launch file và mọi node ROS 2 trừ `lidar_bridge` (trong test), Nav2, slam_toolbox, MoveIt 2, `pio run`, phần cứng thật. Vì vậy mọi số liệu hiệu năng trên robot thật bên dưới là **lời tác giả repo**, không phải kết quả đo lại.

### 1.4. Tổng quan

| | A: AMR | B: Đội AGV phân loại | C: Tay máy eye-in-hand |
|---|---|---|---|
| Loại hệ thống | Robot di động vi sai, phần cứng thật | Mô phỏng 40 AGV lật khay | Tay 5 khớp + gripper, phần cứng thật |
| Distro | ROS 2 Humble, Ubuntu 22.04 | ROS 2 Humble (chỉ cầu nối hiển thị) | ROS 2 Humble |
| Ngôn ngữ | C++17 (firmware), Python | Python | C++ (firmware, `ros2_control`), Python |
| Framework chính | PlatformIO + Arduino + micro-ROS, slam_toolbox, Nav2 | MuJoCo (`MjSpec`), rclpy | PlatformIO + Arduino, `ros2_control`, MoveIt 2 + MoveIt Servo, Ultralytics YOLO |
| Giao tiếp ESP32 | micro-ROS qua Wi-Fi UDP 8888; LiDAR qua UDP 8889 | Không có firmware | Serial ASCII 115200 baud, **không** dùng micro-ROS |
| Mô phỏng vật lý | **Không có** | MuJoCo | **Không có** (chỉ `mock_components`) |
| Interface tự định nghĩa (msg, srv, action) | Không | Không | Không |

Toàn bộ tham số YAML ở dạng phẳng (620 tham số) nằm ở [phụ lục tham số YAML](repos/yaml_parameters.md). Các bảng dưới đây chỉ nêu tham số ảnh hưởng đến thuật toán.

---

## 2. Repo A: `esp32-4wd-amr-ros2-humble`

!!! note "Tên repo và robot thật không khớp"
    Tên repo ghi "4wd" nhưng robot là **vi sai 2 bánh chủ động + 1 bánh xoay phía trước**: `robot name="amr_3wd"` trong `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro`. Sách sẽ gọi là *AMR vi sai (repo A)*.

### 2.1. Cây thư mục thực tế

- `firmware_esp32/`: firmware chính
    - `platformio.ini`: env `esp32dev`, `lds006_test`, `native` (Unity)
    - `include/`: `robot_config.h`, `pinout.h`, `secrets.h`
    - `lib/amr_core/src/`: thư viện C++ thuần, không phụ thuộc Arduino (động học, PID, quadrature, LDS-006, gói quét)
    - `src/`: `main.cpp`, `control_task.cpp`, `microros_task.cpp`, `lidar_task.cpp`, `encoders.cpp`, `motor_driver.cpp`, `shared_state.cpp`
    - `test/`: 6 bộ test; `extra_packages/tf2_msgs/`: bản sao để build micro-ROS
- `ros2_ws/`
    - `src/amr_bringup/`: launch, config SLAM và Nav2, script `auto_explore.py`, `calibrate_odom.py`, `save_map.sh`
    - `src/amr_description/`: Xacro, mesh STL, `stl_tool.py`
    - `src/amr_lidar_bridge/`: node UDP sang `LaserScan`
    - `map_1797015747.{pgm,yaml}`: một bản đồ đã lưu; `micro_ros_agent.repos`
- `hoc/`: 11 bài thực hành nhỏ; `buoi/`: 12 buổi học và phụ lục A–H; `encoder_test/`; `cad/`; `docs/`
- `.github/workflows/ci.yml`: `pio test -e native`, `pio run`, `colcon build/test` trong `ros:humble-ros-base`

### 2.2. Package, node, launch

| Package | Build type | Node / executable tự viết |
|---|---|---|
| `amr_bringup` | ament_cmake | `auto_explore.py` (node `auto_explore`), `calibrate_odom.py` (node `odom_calibration`), `save_map.sh` |
| `amr_description` | ament_cmake | không có node; `scripts/stl_tool.py` |
| `amr_lidar_bridge` | ament_python | `lidar_bridge` (lớp `LidarUdpBridge`) |
| Firmware | PlatformIO | node micro-ROS `esp32_base` |

| Launch file | Nội dung | Tham số chính |
|---|---|---|
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/bringup.launch.py` | micro-ROS agent, `robot_state_publisher`, `lidar_bridge`, RViz | `agent_port`, `agent_verbose`, `lidar_port`, `rviz`, `use_sim_time`, `use_meshes` |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam.launch.py` | bringup + `slam_toolbox` (`async_slam_toolbox_node`) | `bringup`, `rviz`, `use_sim_time`, `encoders`, `slam_params_file`, `posegraph` |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam_handheld.launch.py` | SLAM cầm tay, không dùng encoder | `rviz`, `lidar_port`, `use_meshes` |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/navigation.launch.py` | Nav2 + AMCL, hoặc Nav2 + SLAM, hoặc `localization_slam_toolbox_node` | `map`, `params_file`, `slam`, `encoders`, `posegraph`, `bringup`, `rviz`, `use_sim_time`, `autostart`, `log_level` |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/explore.launch.py` | navigation (`slam:=true`) + `auto_explore` | `map_name`, `save_map`, `return_home`, `goal_timeout`, `rviz` |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/launch/display.launch.py` | xem URDF | `model`, `rviz`, `rviz_config`, `preview`, `use_sim_time`, `use_meshes`, `mesh_scale` |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/launch/lidar_bridge.launch.py` | riêng node LiDAR | `udp_port`, `frame_id`, `use_sim_time` |

Các node trong `hoc/`: `esp32_bai7` (pub `esp32/dem`, `std_msgs/Int32`), `esp32_bai8` (sub `esp32/led`, `std_msgs/Bool`), `nguoi_noi` / `nguoi_nghe` (topic `chao`), `ve_tron` (pub `/turtle1/cmd_vel`).

### 2.3. Topic, service, action

| Topic | Kiểu | Publisher → Subscriber | QoS / tần số | Nguồn |
|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 / teleop → `esp32_base` | best effort | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:198` |
| `/odom` | `nav_msgs/Odometry` | `esp32_base` → Nav2, `calibrate_odom` | reliable, 30 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:180` |
| `/joint_states` | `sensor_msgs/JointState` | `esp32_base` → `robot_state_publisher` | best effort, 30 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:185` |
| `/tf` | `tf2_msgs/TFMessage` | `esp32_base` (`odom` → `base_footprint`) | reliable, 30 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:192` |
| `/scan` | `sensor_msgs/LaserScan` | `lidar_bridge` → SLAM, AMCL, costmap | reliable, theo vòng quay LiDAR (~4–5 Hz theo tài liệu repo) | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:96` |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox / map_server → Nav2, `auto_explore` | transient local | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:190` |

- **Service**: gọi `/slam_toolbox/serialize_map` trong `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/save_map.sh`. Repo không tự cung cấp service nào.
- **Action**: client `navigate_to_pose` (`nav2_msgs/action/NavigateToPose`), hàm `send_goal` ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:262`.
- **Ngoài ROS**: gói UDP `AMRL` v1 trên cổng 8889: header 44 byte `<4sBBHIQfffffHH`, 360 tia, tổng 1124 byte. Encoder ở `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_scan_packet.cpp`, decoder ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/packet.py:75`.
- Topic, service nội bộ của Nav2 và slam_toolbox không liệt kê ở đây vì chưa chạy hệ thống để xác nhận.

### 2.4. TF và URDF

```mermaid
flowchart TD
  map -->|"slam_toolbox hoặc AMCL"| odom
  odom -->|"ESP32, 30 Hz"| base_footprint
  base_footprint --> base_link
  base_link -->|"left_wheel_joint"| left_wheel_link
  base_link -->|"right_wheel_joint"| right_wheel_link
  base_link --> caster_wheel_link
  base_link --> chassis_frame_link
  base_link --> laser_frame
  laser_frame --> laser_mount_link
```

Mỗi bánh chủ động có thêm một link con `*_marker_link` để thấy bánh quay trong RViz.

- Mô tả robot: chỉ có **Xacro**, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro`. Tham số: `wheel_radius` 0.055 m, `wheel_separation` 0.223 m, `lidar_height` 0.1475 m, `lidar_x` 0.128 m, `lidar_yaw` 0, `use_meshes`, `mesh_scale`.
- **Không có** SDF, thẻ Gazebo, `ros2_control`, world mô phỏng.

### 2.5. Firmware ESP32

| Task FreeRTOS | Core / ưu tiên | Chu kỳ | File, hàm |
|---|---|---|---|
| Điều khiển động cơ | 1 / 10 | 50 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:57` `controlTask` |
| micro-ROS | 1 / 5 | publish 30 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:269` `microrosTask` |
| LiDAR | 0 / 4 | theo UART | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/lidar_task.cpp:191` `lidarTask` |

Tham số thuật toán trong `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h`:

| Nhóm | Giá trị |
|---|---|
| Hình học | `WHEEL_RADIUS_M` 0.055 m, `WHEEL_SEPARATION_M` 0.223 m |
| Encoder | `ENCODER_PPR` 200, `ENCODER_TICKS_PER_REV` 800; **cả hai bánh `*_SINGLE_CHANNEL` = 1** |
| PID | `PID_KP` 0.05, `PID_KI` 0.60, `PID_KD` 0, `PID_INTEGRAL_LIMIT` 0.80, `PID_D_FILTER_TAU_S` 0.02 s |
| Feedforward | `OPENLOOP_FULL_SPEED_RAD_S` 10 rad/s, `OPENLOOP_MIN_DUTY` 0.35, `USE_FEEDFORWARD` 1 |
| Giới hạn | `MAX_WHEEL_SPEED_RAD_S` 15, `MAX_LINEAR_VEL_MPS` 0.40, `MAX_ANGULAR_VEL_RAD_S` 3.0, `MOTOR_MAX_DUTY` 1.0 |
| Lọc | `WHEEL_VEL_FILTER_ALPHA` 0.5 |
| An toàn | `FAILSAFE_TIMEOUT_MS` 500, `CMD_VEL_TIMEOUT_MS` 500, `DRIVE_FAULT_DETECTION` 1 |
| ROS | `ROS_DOMAIN_ID` 14, node `esp32_base` |
| LiDAR LDS-006 | 360 bin, 0.12–8.0 m, `LIDAR_ANGLE_CLOCKWISE` 0 |

Chân (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/pinout.h`): motor trái 32/33, phải 26/27 (LEDC 20 kHz, 10 bit); encoder trái 18/19, phải 16/17; LiDAR RX 14, TX 13; LED 2.

### 2.6. Thuật toán thực sự có trong code

| Thuật toán | File → hàm |
|---|---|
| Động học vi sai thuận / nghịch | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:7,15` `DiffDriveKinematics::toWheelSpeeds`, `toBodyTwist` |
| Bão hòa giữ nguyên độ cong quỹ đạo | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:22` `limitWheelSpeeds` |
| Odometry tích phân cung tròn chính xác (dùng trung điểm khi góc quay dưới 1e-6 rad) | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:49` `Odometry2D::update` |
| PI(D): đạo hàm trên đại lượng đo + lọc thông thấp, chống windup kiểu clamping | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_pid.cpp:32` `PidController::update` |
| Feedforward affine bù vùng chết | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_open_loop.h:14,23` `openLoopDuty`, `feedforwardPlusPid` |
| Giải mã quadrature x4 bằng LUT; hiệu đếm an toàn khi tràn số | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_quadrature.h:31,36,51` `transition`, `delta`, `tickDelta` |
| Encoder 1 kênh: chiều quay suy từ lệnh | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_quadrature.h:42,46` `directionFromCommand`, `singleChannelDuty` |
| Lọc EMA vận tốc; máy trạng thái Idle / Running / Failsafe / Fault; phát hiện kẹt và chạy ngược | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:57` `controlTask` |
| Phân tích khung LDS-006: checksum, đồng bộ lại | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_lds006.cpp:42` `Lds006Parser::push` |
| Gom điểm theo bin góc, giữ điểm gần nhất | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_scan_packet.cpp:94` `ScanAssembler::addPoint` |
| Đồng bộ thời gian ESP32 với agent; máy trạng thái kết nối lại | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:221,269` `syncTime`, `microrosTask` |
| Chọn timestamp cho scan theo độ lệch đồng hồ | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:27` `select_stamp_ns` |
| Frontier exploration: gom cụm flood fill 8 láng giềng, điểm = khoảng cách − 0.02 × kích thước cụm | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:44,70,112` `frontier_cells`, `find_frontiers`, `choose_frontier` |
| Hiệu chỉnh bán kính và khoảng cách bánh | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/calibrate_odom.py:70,77` `corrected_wheel_radius`, `corrected_wheel_separation` |

**Thuật toán bên thứ ba, repo chỉ cấu hình**: scan matching tương quan + pose graph với Ceres (slam_toolbox); AMCL (likelihood field, 500–2000 hạt); NavFn (`use_astar: false`, tức Dijkstra); Regulated Pure Pursuit 0.20 m/s; inflation layer; `velocity_smoother`. Cấu hình ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml` và `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml`.

**Không có trong repo**: IMU, EKF / `robot_localization`, DWB, MPPI, TEB, SLAM tự viết, `ros2_control`, Behavior Tree tự viết.

### 2.7. Điểm yếu, TODO, rủi ro {#a-weak}

| Mã | Vấn đề | Bằng chứng | Hệ quả |
|---|---|---|---|
| A-01 | Hai encoder đều chạy 1 kênh, chiều quay suy từ lệnh | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:14,15` | Odometry sai khi xe bị đẩy, trôi hoặc trượt ngược. Nhánh phát hiện chạy ngược cần `duty * vel < 0` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:207`), điều kiện gần như không thể xảy ra ở chế độ này [đọc code] |
| A-02 | Chống windup tính trước khi cộng feedforward | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:189,191` | [đã chạy] Mục tiêu 0.2 m/s, bánh kẹt: tổng duty bão hòa ở 0.12 s khi thành phần tích phân mới là 0.262, nhưng tích phân vẫn tăng đến giới hạn 0.800. Khi bánh chạy lại và vượt tốc 20 %, duty còn bão hòa thêm **0.82 s** |
| A-03 | Lượng tử hóa vận tốc lớn | 400 cạnh/vòng (1 kênh, ngắt `CHANGE`), chu kỳ 0.02 s | Mỗi cạnh ứng với $\frac{2\pi/400}{0.02}\approx 0.785$ rad/s, trong khi vận tốc bánh ở 0.2 m/s chỉ 3.64 rad/s, tức khoảng 22 % |
| A-04 | Covariance odometry là hằng số; không có IMU / EKF | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:57` | Không phản ánh sai số tích lũy hay trượt bánh |
| A-05 | `time_increment = 0`, không bù chuyển động trong một vòng quét | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:64` | [mô phỏng] Ở 0.4 rad/s, điểm lệch tới 0.29 m trong phòng 6 x 4 m, xem [chương 3](book/03_lidar_deskew.md#deskew) |
| A-06 | Hình học Nav2: `inflation_radius` 0.13 m, trong khi bán kính ngoại tiếp footprint ≈ 0.273 m (≈ 0.286 m khi tính padding) | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:179,199` | NavFn lập kế hoạch cho một điểm nên có thể sinh đường mà thân xe không quay lọt [đọc code] |
| A-07 | `yaw_goal_tolerance: 3.14` | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:136` | Hướng đích bị bỏ qua khi có encoder (cấu hình không encoder dùng 0.35) |
| A-08 | `auto_explore`: danh sách đen không hết hạn; `finish()` gọi `subprocess` chặn trong callback | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:309` | Có thể bỏ sót vùng; node treo trong lúc lưu bản đồ [đọc code] |
| A-09 | UDP LiDAR và micro-ROS không xác thực; `allowed_source_ip` mặc định rỗng | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml` | Máy bất kỳ trong mạng có thể gửi scan giả |
| A-10 | Chỉ có dừng khẩn bằng phần mềm (timeout 500 ms) | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:37` | Không ngắt được nguồn động cơ khi firmware treo |
| A-11 | Stamp của `/scan` đổi nghĩa theo trạng thái đồng bộ: đầu vòng quét khi ESP32 đã đồng bộ, giờ nhận gói (sau cuối vòng) khi chưa. `max_stamp_skew` 1.0 s cũng quá rộng | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:39` | [đã chạy hàm gốc] Stamp nhảy khoảng một chu kỳ quét (≈ 0.21 s) khi mất đồng bộ, xem [chương 3](book/03_lidar_deskew.md#stamps) |

**Tài liệu lệch so với code** (sách lấy **code** làm chuẩn):

| Thông số | Code | Tài liệu trong repo |
|---|---|---|
| Khoảng cách 2 bánh | 0.223 m | 0.200 m ở `_references/esp32-4wd-amr-ros2-humble/README.md:326`; 18 cm ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/README.md:25` |
| Bán kính bánh | 0.055 m | 3.25 cm ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/README.md:25` |
| `ENCODER_PPR` | 200 | 374 ở `_references/esp32-4wd-amr-ros2-humble/README.md:326`; 480 ở `_references/esp32-4wd-amr-ros2-humble/buoi/phu_luc_g_cong_thuc.md:28` |
| `ROS_DOMAIN_ID` | 14 | "mặc định 0" ở `_references/esp32-4wd-amr-ros2-humble/README.md:602` |
| Tốc độ Nav2 | 0.20 m/s | 0.25 m/s ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/README.md:213` |
| Số unit test firmware | 66 test, 6 bộ | "56 test trong 5 bộ" ở `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/README.md:298` |

Không tìm thấy marker `TODO` / `FIXME` trong code.

---

## 3. Repo B: `sorting-robot-sim`

Mô phỏng trung tâm phân loại bưu kiện: 40 AGV vi sai có khay lật, chạy trên lưới ô 62 × 26 (ô 0.8 m), nhận kiện từ 15 băng tải và đổ vào 224 lỗ.

!!! note "Đây không phải một hệ ROS 2 hoàn chỉnh"
    Lõi điều phối và điều khiển là Python thuần trên MuJoCo. ROS 2 chỉ có **một node cầu nối** để hiển thị và nhận lệnh đi tới ô. Repo không có LiDAR, SLAM, Nav2, URDF, `ros2_control` hay firmware.

### 3.1. Cây thư mục thực tế

- `config/`: `warehouse.yaml`, `robot.yaml`
- `controller/agv.py`: điều khiển 1 AGV
- `sim/`: `traffic.py` (luật, WHCA\*, khóa ô), `dispatch.py` (giao việc, gỡ kẹt), `grid.py`, `orders.py`, `conveyor.py`, `station.py`, `fleet.py`, `robots.py`, `scene.py`
- `models/`: MJCF gồm `scene.xml`, `robot/robot.xml`, `world/warehouse.xml`
- `maps/`: `grid_map.json`, `grid_map.txt`
- `ros2_ws/src/sorting_bridge/`: package ROS 2 duy nhất
- `tools/`: 15 script sinh mô hình, chạy thử, vẽ
- `docs/`, `cad/parts/`, `media/`; `tests/` chỉ có README

### 3.2. ROS 2

| Loại | Chi tiết |
|---|---|
| Package | `sorting_bridge` (ament_python) |
| Node | `sim_bridge`, lớp `SimBridge` ở `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:40` |
| Launch | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/launch/view.launch.py`: `sim_bridge` + RViz; tham số `root`, `viewer`, `parcels` |
| Tham số node | `root`, `rate` 50.0, `parcels` true, `viewer` false |
| Publish | `/map` (`nav_msgs/OccupancyGrid`, 62 × 26, 0.8 m, transient local); `/warehouse/markers`, `/robots/markers` (latched); `/sim/markers` 10 Hz (đều là `visualization_msgs/MarkerArray`) |
| Subscribe | `/<robot>/goal_cell` (`geometry_msgs/Point`, `x` = cột, `y` = hàng) cho `R01`–`R40` |
| TF | `map` → `R01/base_link` … `R40/base_link`, 50 Hz, là **pose thật của MuJoCo** |
| Service, action | Không có |

### 3.3. Mô hình MJCF

- **Robot** `_references/sorting-robot-sim/models/robot/robot.xml` (sinh bởi `_references/sorting-robot-sim/tools/gen_robot.py`): thân freejoint 0.50 × 0.44 m, 24 kg; bánh bán kính 0.085 m, khoảng cách 0.511 m, actuator vận tốc giới hạn ±25 rad/s và ±12 N·m; khay lật 0–40°; xi lanh khí nén ghép bằng ràng buộc `connect`. Cảm biến khai báo: encoder, góc lật, gyro, accelerometer, rangefinder; có camera `qr_cam`.
- **Kho** `_references/sorting-robot-sim/models/world/warehouse.xml` (sinh bởi `_references/sorting-robot-sim/tools/gen_world.py`): bước thời gian 2 ms, integrator `implicitfast`.
- **Ghép cảnh** `_references/sorting-robot-sim/sim/scene.py:18` `build`: gắn 40 robot bằng `MjSpec`; chế độ `fast` tăng bước lên **4 ms** và **tắt toàn bộ cảm biến**.

### 3.4. Thuật toán thực sự có trong code

| Thuật toán | File → hàm |
|---|---|
| Bám đoạn thẳng: $v=\min\big(1.2,\sqrt{2\cdot 0.8\,(d-0.01)}\big)$ m/s với $d$ là quãng đường còn lại, hướng mong muốn $\psi_{seg}-\arctan(1.5\,e_\perp)$, $\omega=4\,\Delta\psi$ chặn ở ±2 rad/s | `_references/sorting-robot-sim/controller/agv.py:90` `AgvController.update` |
| Động học nghịch vi sai | `_references/sorting-robot-sim/controller/agv.py:86` `AgvController._wheels` |
| BFS 4 láng giềng | `_references/sorting-robot-sim/sim/grid.py:27` `GridMap.path` |
| Luật giao thông một chiều | `_references/sorting-robot-sim/sim/traffic.py:66` `Rules.allowed` |
| Heuristic bằng BFS ngược từ đích, có cache | `_references/sorting-robot-sim/sim/traffic.py:112` `Traffic.h` |
| **WHCA\***: A\* trên (ô, hướng, thời điểm), cửa sổ 15 bước × 0.8 s, có kiểm tra đổi chỗ | `_references/sorting-robot-sim/sim/traffic.py:144` `Traffic.plan` |
| Bảng giữ chỗ | `_references/sorting-robot-sim/sim/traffic.py:236,227` `commit`, `release_plan` |
| Khóa ô khi chạy, khóa trước tối đa 3 ô | `_references/sorting-robot-sim/sim/traffic.py:293` `Traffic.advance` |
| Gỡ kẹt: tìm chu trình trong đồ thị ai-chờ-ai, hoặc chờ quá 8 s | `_references/sorting-robot-sim/sim/traffic.py:327` `waits_for`, `_references/sorting-robot-sim/sim/dispatch.py:361` `Dispatcher.resolve` |
| Giao việc tham lam: dãy có đơn chờ lâu nhất trước, robot rảnh gần nhất | `_references/sorting-robot-sim/sim/dispatch.py:219` `Dispatcher.assign` |
| Phát hiện kiện bằng ray casting | `_references/sorting-robot-sim/sim/dispatch.py:129` `Dispatcher.parcel_on` |
| Sinh đơn ngẫu nhiên, trọng số lognormal theo dãy và lỗ | `_references/sorting-robot-sim/sim/orders.py:31` `Orders.step` |
| Băng tải tích lũy theo vùng | `_references/sorting-robot-sim/sim/conveyor.py:95` `Conveyors.drive` |

### 3.5. Điểm yếu, TODO, rủi ro {#b-weak}

| Mã | Vấn đề | Bằng chứng | Hệ quả |
|---|---|---|---|
| B-01 | Định vị dùng pose thật của MuJoCo; đọc mã QR, encoder, IMU mới chỉ được mô tả | `_references/sorting-robot-sim/controller/agv.py:49` `pose`; docstring đầu file ghi rõ điều này | Chưa có thuật toán định vị nào |
| B-02 | Bộ điều phối không nằm trong cầu nối ROS 2 | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:117` chỉ dùng BFS | Ra lệnh qua `/goal_cell` thì robot **không tránh nhau** và không theo luật một chiều |
| B-03 | Hai cách phát hiện kiện khác nhau | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:126` dựa vào khoảng cách tâm, cách mà docstring ở `_references/sorting-robot-sim/sim/dispatch.py:129` nói là gây lỗi | Hành vi trong ROS khác lõi mô phỏng |
| B-04 | `waits_for` không thấy trường hợp bị chặn bởi luật ô cụt | `_references/sorting-robot-sim/sim/traffic.py:317` so với `_references/sorting-robot-sim/sim/traffic.py:327` | [đã chạy] Robot đứng chờ nhưng `waits_for` trả `None`, nên cả phát hiện chu trình lẫn giới hạn 8 s đều bỏ qua |
| B-05 | Khoảng cách an toàn thấp hơn tài liệu | README ghi 0.74 m; đo lại được 0.63 m | [đã chạy] Trái với câu "không va chạm" ở `_references/sorting-robot-sim/README.md:68`: `R22` quay tại chỗ trong ô nhận hàng (24, 25) khi đã lệch tâm ô 17 cm, khay chạm khay `R09` đang nhận kiện ở ô (25, 25). Khóa ô chỉ đảm bảo mỗi ô một robot, không ràng buộc vị trí trong ô. Ngưỡng "< 0.45 m mới có thể chạm" ở `_references/sorting-robot-sim/tools/run_fleet.py:100` cũng sai: khay vuông 0.52 m có thể chạm từ $0.26+0.26\sqrt2\approx 0.63$ m khi một robot quay 45°, và từ $0.52\sqrt2\approx 0.74$ m khi cả hai quay 45°. Nguyên nhân lệch 17 cm **chưa xác định** |
| B-06 | Năng suất dưới mục tiêu: 820 so với 1800 kiện/giờ | [đã chạy]; `_references/sorting-robot-sim/README.md:68` ghi 760–800 | Đơn chờ trung bình 140 s; 21 % lần lập kế hoạch thất bại |
| B-07 | Kế hoạch WHCA\* không đảm bảo tối ưu; heuristic bỏ qua chi phí quay | `_references/sorting-robot-sim/sim/traffic.py:161` gộp trạng thái theo (ô, hướng) sau cửa sổ | Chất lượng đường đi phụ thuộc thứ tự mở nút [đọc code] |
| B-08 | Mô hình vật lý chưa theo thiết kế mới: vẫn 1 xi lanh khí nén, trong khi thiết kế là 2 xi lanh điện 24 V | Ghi chú trong `_references/sorting-robot-sim/config/robot.yaml` | Thời gian lật khay trong mô phỏng không đại diện cho robot thật |
| B-09 | Không có test tự động, CI, mô hình pin, firmware | `_references/sorting-robot-sim/tests/README.md` | Khó phát hiện hồi quy |

**Tài liệu lệch**: `_references/sorting-robot-sim/models/robot/README.md:12` ghi bánh Ø150, khoảng cách 0.36 m, 20 N·m, còn `_references/sorting-robot-sim/config/robot.yaml` ghi Ø170, 0.511 m, 12 N·m. Báo cáo `_references/sorting-robot-sim/docs/bao_cao/main.tex` dùng Raspberry Pi 5 + STM32H743 + LiFePO4, còn sơ đồ đi dây `_references/sorting-robot-sim/docs/dien/so_do_noi_day.md` dùng ESP32-P4 + ZLAC8015D + pin 21700. README ghi "TF 50 robot", code có 40.

**TODO của tác giả**: `_references/sorting-robot-sim/README.md` (mục "Tiến độ") còn mở việc tăng năng suất lên khoảng 1800 kiện/giờ và đưa điều phối vào cầu nối ROS 2.

---

## 4. Repo C: `esp32-eye-in-hand-arm-ros2-humble`

### 4.1. Cây thư mục thực tế

- `firmware/esp32_arm_controller/`: `include/config.h`, `include/motion.h`, `src/main.cpp`
- `ros2_ws/src/`: 6 package
- `scripts/`: 15 script chạy nhanh; `tools/arm_cli.py`: công cụ hiệu chỉnh servo
- `docs/`: `nhat_ky.md` (nhật ký, nguồn số liệu mới nhất), `plan.md`, `research.md`, ảnh
- `.github/workflows/ci.yml`: build + test trong `ros:humble-ros-base`, `pio run`

### 4.2. Package, node, launch

| Package | Build type | Nội dung |
|---|---|---|
| `arm_description` | ament_cmake | Xacro, `display.launch.py` |
| `arm_hardware` | ament_cmake (C++) | plugin `arm_hardware/ArmSerialHardware` (`SystemInterface`) |
| `arm_bringup` | ament_cmake | `robot.launch.py`, `camera.launch.py`, `full_system.launch.py`, cấu hình controller và camera |
| `arm_moveit_config` | ament_cmake | SRDF, `pick_ik`, OMPL, Servo, `moveit.launch.py` |
| `arm_vision` | ament_python | node `yolo_tracker` |
| `arm_ibvs` | ament_python | node `ibvs_node`, `arm_teleop` |

Controller (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml`, 50 Hz): `joint_state_broadcaster`, `arm_controller` (`JointTrajectoryController`, `open_loop_control: true`), `gripper_controller` (`ForwardCommandController`).

`full_system.launch.py` nhận `use_mock_hardware` và `serial_port`, khởi động robot, MoveIt, camera, `yolo_tracker`, rồi `ibvs_node` sau 5 s.

### 4.3. Topic, service, action

| Tên | Kiểu | Hướng | Nguồn |
|---|---|---|---|
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `usb_cam` → `yolo_tracker` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:85` |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `usb_cam` → `ibvs_node` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:140` |
| `/vision/target` | `vision_msgs/Detection2D` | `yolo_tracker` → `ibvs_node` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:80` |
| `/vision/detections` | `vision_msgs/Detection2DArray` | `yolo_tracker` publish | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:81` |
| `/vision/debug_image/compressed` | `sensor_msgs/CompressedImage` | `yolo_tracker` publish | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:82` |
| `/ultrasonic/range` | `sensor_msgs/Range` | plugin phần cứng → `ibvs_node` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp` |
| `/servo_node/delta_joint_cmds` | `control_msgs/JointJog` | `ibvs_node` → MoveIt Servo | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:145` |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | `ibvs_node` và Servo → controller | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:146` |
| `/gripper_controller/commands` | `std_msgs/Float64MultiArray` | `ibvs_node` → controller | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:147` |
| `/ibvs/state` | `std_msgs/String` | `ibvs_node` publish | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:148` |
| `/robot_description`, `/joint_states` | `String`, `JointState` | → `ibvs_node` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:138,139` |
| `/ibvs_node/start`, `/ibvs_node/stop` | service `std_srvs/Trigger` | server | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:150,151` |
| `/yolo_tracker/reset_lock` | service `std_srvs/Trigger` | server | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:101` |
| `/servo_node/start_servo` | service `std_srvs/Trigger` | `ibvs_node` là client | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:149` |

**Action**: repo không tự viết action. `JointTrajectoryController` cung cấp `/arm_controller/follow_joint_trajectory`, `move_group` cung cấp action của MoveIt.

### 4.4. TF và URDF

```mermaid
flowchart TD
  world --> base_link
  base_link -->|"joint1: xoay đế, trục z"| link1
  link1 -->|"joint2: vai, trục y"| link2
  link2 -->|"joint3: khuỷu, trục y"| link3
  link3 -->|"joint4: xoay cổ tay, trục z"| link4
  link4 -->|"joint5: gập cổ tay, trục y"| link5
  link5 -->|"gripper_joint"| finger_link
  link5 --> tool0
  link5 --> camera_link
  camera_link --> camera_optical_frame
  link5 --> ultrasonic_link
```

- File: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.ros2_control.xacro`; tham số `use_mock_hardware`, `serial_port`. Không có SDF hay thẻ Gazebo.
- Kích thước: đế 0.060 m, vai 0.0325 m, bắp tay 0.120 m, cẳng tay 0.130 m, bàn tay 0.100 m. Vị trí camera là số **ước từ ảnh**; quán tính là giá trị tạm.

### 4.5. Firmware ESP32

- Servo điều khiển trực tiếp bằng PWM 50 Hz: GPIO 13, 14, 27, 26, 25, 33. HC-SR04: TRIG 4, ECHO 18.
- Giao thức serial: PC gửi `J,q1..q6`, `P`, `H`, `E`, `D`; ESP32 trả `S,...` 50 Hz, `R,range` 20 Hz, `K`, `B,<lý do reset>`. Không có checksum.
- Watchdog 500 ms: đóng băng tại góc hiện tại.
- Thuật toán: `smooth_step` (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/include/motion.h:7`) giới hạn vận tốc và gia tốc; `median3` (`_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:94`) lọc siêu âm; lưu tư thế vào RTC memory và NVS.

### 4.6. Thuật toán thực sự có trong code

| Thuật toán | File → hàm |
|---|---|
| **IBVS** điểm + độ sâu: $\dot{\mathbf q}=-\lambda\,(\mathbf W\mathbf L\mathbf J_c)^{+}\mathbf W\mathbf e$ | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:22,51` `interaction_matrix`, `ibvs_joint_velocity` |
| Nghịch đảo giả có damping (DLS) | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:102` `dls_pinv` |
| Tránh giới hạn khớp bằng cách loại dần khớp | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:31` `avoid_limits` |
| FK từ URDF, Jacobian số (sai phân tiến) | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:70,84` `Chain.fk`, `Chain.jacobian` |
| Độ sâu: giao tia camera với mặt bàn; dự phòng bằng mô hình pinhole hoặc siêu âm | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:226` `depth` |
| Đường thẳng Cartesian bằng DLS lặp, giữ góc pitch | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:21` `plan_line` |
| Chọn góc xoay cổ tay theo trục vật (tìm trên lưới) | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:86` `plan_twist` |
| Định thời quỹ đạo kiểu smoothstep bậc ba | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:132` `time_path` |
| Máy trạng thái gắp–thả 12 trạng thái | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:29,433` `S`, `step` |
| Trục dài của vật bằng moment bậc hai | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/shape.py:8` `long_axis` |
| Khóa một mục tiêu theo track ID, chuyển giao khi mất ID | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/target_selector.py:31` `TargetSelector` |

**Bên thứ ba, chỉ cấu hình**: YOLOv8s + ByteTrack + MobileSAM (Ultralytics), `pick_ik` chỉ theo vị trí, OMPL RRTConnect, TOTG, MoveIt Servo.

### 4.7. Điểm yếu, TODO, rủi ro {#c-weak}

| Mã | Vấn đề | Bằng chứng | Hệ quả |
|---|---|---|---|
| C-01 | **Hiệu chỉnh servo chưa được commit**: nhật ký ghi J1 88/+1, J2 80/−1, J3 35/+1, J4 85/+1, J5 140/−1, kẹp 90/−1; code vẫn để zero 90 (kẹp 30), dir +1 | `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/include/config.h:40` so với `_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:265` | Nạp firmware từ repo thì tay thật không khớp URDF, có thể **quay ngược chiều J2, J5 và kẹp** |
| C-02 | **Nội tham số camera là số tạm** $f=600$ px; nhật ký ghi đã hiệu chỉnh $f\approx 764$ px | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/wrist_camera.yaml:1` so với `_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:195` | Tiêu cự lệch khoảng 21 %, kéo theo sai độ sâu và sai Jacobian ảnh |
| C-03 | Không có phản hồi vị trí: trạng thái khớp = lệnh | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:271` `read` | Không phát hiện được servo kẹt, võng hoặc trượt |
| C-04 | Mất dữ liệu serial chỉ ghi log, `read()` vẫn trả `OK` | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:271` | Controller tiếp tục chạy khi cáp đã rút [đọc code] |
| C-05 | Độ sâu phụ thuộc FK và mặt bàn; tác giả ghi vai võng 2° làm đầu kẹp thấp 8 mm | `_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:253` | Sai độ sâu, kẹp chạm bàn |
| C-06 | Bàn không có trong planning scene; ảnh không khử méo; độ trễ nhận dạng không được bù | Không tìm thấy `PlanningScene`, `CollisionObject`, `undistort` trong code | MoveIt và Servo không biết có mặt bàn; chỉ còn `min_tool_z` |
| C-07 | Đoạn cuối (REACH) chạy hở; không kiểm tra đã gắp được chưa | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:433` `step` | GRASP → LIFT chỉ theo thời gian |
| C-08 | `pulseIn` chặn tối đa khoảng 15 ms trong vòng lặp chính | `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/src/main.cpp:98` `ultrasonic_update` | Rung nhịp điều khiển servo 100 Hz |
| C-09 | Test IBVS dùng URDF cũ (joint4 pitch, joint5 roll, camera ở phía +x) | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/test/test_ibvs.py` | 7 test pass nhưng **không kiểm chứng đúng cấu hình robot hiện tại** |

**Tài liệu lệch**: README và chú thích trong `config.h` gọi joint4 là *wrist pitch*, joint5 là *wrist roll*. URDF, `ibvs.yaml` và nhật ký **ngược lại**: joint4 = roll, joint5 = pitch. Sách theo URDF. README cũng ghi HC-SR04 dùng ngắt, còn code dùng `pulseIn`, và sơ đồ trạng thái thiếu `TWIST`.

**TODO trong code**: `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/include/config.h:39` "calibrate each servo on the real arm". README còn mở: đo link thật, hiệu chỉnh servo và camera, fine-tune YOLO, đo tỉ lệ thành công. Theo nhật ký, hai mục đầu đã làm trên máy tác giả nhưng chưa vào repo đầy đủ.

**Kết quả theo lời tác giả** (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md`, chưa kiểm chứng): ngày 23/12 tay tự tìm, canh và gắp được chai nằm; quả cam còn lệch; khoảng 18.5 FPS. Chưa có thống kê tỉ lệ thành công.

---

## 5. Nguồn D: *ROS 2: Zero to Robot*

Sách tiếng Anh của Pouya Mansournia, robot xuyên suốt tên ARCHO (AMR kho hàng).

!!! warning "Sách này viết cho ROS 2 Jazzy, không phải Humble"
    README của nguồn ghi "built around ROS 2 Jazzy". Mọi lệnh, tên package, plugin Gazebo và kiểu `cmd_vel` (`TwistStamped`) phải được đối chiếu lại với tài liệu Humble trước khi đưa vào sách.

### 5.1. Mục lục

| Chương | Nội dung chính |
|---|---|
| 1–3 | Kiến trúc ROS 2, môi trường phát triển, giao tiếp thực hành (`archo_interfaces`) |
| 4–6 | URDF / Xacro, TF2, RViz |
| 7–8 | Gazebo, `ros2_control` |
| 9–11 | Odometry và EKF, SLAM, Nav2 |
| 12–14 | Behavior Tree và lifecycle, MoveIt 2, đa robot |
| 15–17 | Docker và CI/CD, Jetson / RPi / ESP32, CAN và EtherCAT |
| 18–20 | Sim-to-real, QoS / DDS / an toàn, kiến trúc cuối |
| Phụ lục A, B | Từ SolidWorks sang URDF; các bản phân phối ROS 2 |

### 5.2. Giá trị sử dụng cho sách

- Mạnh về kiến trúc và quy trình. **Gần như không có dẫn xuất toán**: chỉ thấy công thức vận tốc bánh $\omega_{L,R}=\frac{v\mp\omega L/2}{r}$ ở chương 7. Phần chứng minh của masterbook phải tự viết.
- Khi trích ý từ nguồn này phải ghi công theo CC BY 4.0: tác giả, link, giấy phép, nêu thay đổi.

### 5.3. Chỗ cần cảnh giác khi dùng lại {#d-weak}

| Mã | Vấn đề | Nguồn |
|---|---|---|
| D-01 | Hiệu chỉnh bán kính bánh **ngược chiều**: ra lệnh 5 m, thực đi 4.8 m, sách nhân bán kính với $5/4.8$. Dẫn xuất đúng: với $r_0$ là bán kính cũ, odometry báo $r_0\,\theta = 5$ còn thực tế $r\,\theta = 4.8$, nên $r = r_0\cdot\frac{4.8}{5}$. Repo A cài đặt đúng ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/calibrate_odom.py:70` | `_references/ros2-zero-to-robot/18-sim-to-real.html` mục 18.5 |
| D-02 | Mục hiệu chỉnh khoảng cách bánh nêu ví dụ 330° nhưng không đưa công thức | `_references/ros2-zero-to-robot/18-sim-to-real.html:260` |
| D-03 | Cả `diff_drive_controller` (`enable_odom_tf: true`) và EKF (`publish_tf: true`) cùng phát `odom` → `base_link`, trái với quy tắc chính sách nêu ở chương 5 | `_references/ros2-zero-to-robot/08-ros2-control.html:295`, `_references/ros2-zero-to-robot/09-odometry-sensor-fusion.html:250`, `_references/ros2-zero-to-robot/05-tf2-coordinate-frames.html:303` |
| D-04 | Footprint Nav2 có nửa bề rộng 0.18 m, nhỏ hơn mép ngoài bánh (khoảng 0.22 m) | `_references/ros2-zero-to-robot/11-navigation2.html:219` |
| D-05 | Bán kính bánh không thống nhất giữa các chương (0.05, 0.08, 0.09 m) | Chương 3, 7, 4 và 8 |

---

## 6. Đối chiếu chéo

| Chủ đề | A | B | C | D |
|---|---|---|---|---|
| Động học vi sai | Code C++ | Code Python | – | Khái niệm |
| Điều khiển PID | Code C++ | – | – | Khái niệm |
| Odometry | Code C++ | – (pose thật) | – | Khái niệm |
| EKF / fusion | – | – | – | Cấu hình `robot_localization` |
| SLAM, AMCL | Cấu hình | – | – | Khái niệm |
| Tìm đường trên lưới | Cấu hình NavFn | Code BFS, A\* | – | Khái niệm |
| Bám đường | Cấu hình RPP | Code bám đoạn thẳng | – | Khái niệm |
| Đa robot | – | Code WHCA\*, khóa ô, gỡ kẹt | – | Khái niệm |
| Exploration | Code frontier | – | – | – |
| FK, Jacobian, IK | – | – | Code Python + cấu hình `pick_ik` | Khái niệm |
| Visual servoing | – | – | Code IBVS | – |
| MuJoCo | – | Mô hình MJCF đầy đủ | – | – |
| `ros2_control` | – | – | Code plugin C++ | Cấu hình |
| Firmware ESP32 | micro-ROS | – | Serial ASCII | Khái niệm |

"–" nghĩa là không tìm thấy trong phần đã đọc.

## 7. Khoảng trống so với mục tiêu của sách

Các mục này **không có code gốc** để trích. Nếu viết, phải ghi nhãn `[Đề xuất mới - chưa có trong repo gốc]`:

1. EKF / UKF và mô hình nhiễu cho AMR (repo A không có IMU).
2. SLAM tự cài đặt (scan matching, pose graph), MPC, MPPI, DWB.
3. Mô hình MuJoCo cho AMR của repo A và cho tay máy của repo C.
4. Động lực học tay máy, IK giải tích cho tay 5 khớp.
5. Định vị bằng mã QR cho AGV của repo B, và cầu nối điều phối WHCA\* sang ROS 2.
6. De-skew LiDAR và chống windup có tính feedforward cho repo A (khắc phục A-02, A-05).

## 8. Điểm cần bạn xác nhận

1. Repo C: có commit bộ hiệu chỉnh servo và camera mới nhất không? Nếu không, sách sẽ dùng số trong code và chú thích số trong nhật ký.
2. Repo A: các số `WHEEL_SEPARATION_M = 0.223`, `ENCODER_PPR = 200` trong code có phải số đo cuối cùng không? Tài liệu của repo ghi số khác.
3. Ba repo không có file LICENSE ở gốc. Repo B thuộc `hungnq676`: cần sự đồng ý của tác giả trước khi trích đoạn code dài và công khai sách.
