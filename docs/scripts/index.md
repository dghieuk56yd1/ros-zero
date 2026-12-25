# Code chạy kèm sách

Code chạy được dùng trong sách và công cụ kiểm tra. Chạy từ thư mục gốc của repo.

| Script | Việc |
|---|---|
| [`check_references.py`](check_references.py) | Kiểm tra mọi đường dẫn `_references/...` đã trích có tồn tại, số dòng nằm trong file |
| [`check_path.py`](check_path.py) | Kiểm tra thứ tự 22 bước khớp nhau giữa `mkdocs.yml`, khung đầu trang và [lộ trình](../roadmap.md) |
| [`public_links.py`](public_links.py) | Hook của MkDocs cho bản công khai (`mkdocs.public.yml`): link tới file code mở trên GitHub thay vì tải về |
| [`gen_yaml_appendix.py`](gen_yaml_appendix.py) | Sinh [phụ lục tham số YAML](../repos/yaml_parameters.md) (cần PyYAML) |
| [`ros_env.sh`](ros_env.sh) | Nạp ROS 2 và workspace an toàn trong script, dùng ở [Linux từ số 0](../01_linux_ubuntu_from_zero.md) (`source`, không chạy trực tiếp) |
| [`run_robot.sh`](run_robot.sh) | Chạy nhiều node, một node chết thì dừng hết, không để lại node mồ côi |
| [`amr-bringup.service`](amr-bringup.service) | Dịch vụ `systemd` chạy bringup của repo A khi khởi động máy |
| [`99-robot-serial.rules`](99-robot-serial.rules) | Luật `udev` cho `/dev/esp32_base`, `/dev/lidar` |
| [`two_robots.launch.py`](two_robots.launch.py) | Hai robot trong một launch file, dùng ở [Dòng lệnh ROS 2](../02_ros2_cli_from_zero.md) (cần package của repo A) |
| [`fake_esp32_base.py`](fake_esp32_base.py) | ESP32 giả của repo A: cùng topic, QoS, frame và gói LiDAR UDP, gây được 4 lỗi để tập chẩn đoán. `direct_scan:=true` thì tự phát `/scan` (cần ROS 2 Humble) |
| `my_robot_ws/src/my_robot` | Package Python của [Tự viết node](../03_write_ros2_nodes.md): [cổng an toàn](my_robot_ws/src/my_robot/my_robot/safety_gate.py), [action đi thẳng](my_robot_ws/src/my_robot/my_robot/drive_distance.py), [test logic](my_robot_ws/src/my_robot/test/test_gate_logic.py), [test node](my_robot_ws/src/my_robot/test/test_nodes.py) (node cần ROS 2 Humble) |
| `my_robot_ws/src/my_robot_interfaces`, `my_robot_ws/src/my_robot_cpp` | [Kiểu action](my_robot_ws/src/my_robot_interfaces/action/DriveDistance.action) và [bản C++](my_robot_ws/src/my_robot_cpp/src/safety_gate.cpp) của cổng an toàn |
| [`dds_probe.py`](dds_probe.py) | Đo tỉ lệ mất và độ trễ message giữa hai máy (cần ROS 2 Humble) |
| [`cyclonedds_wifi.xml`](cyclonedds_wifi.xml), [`fastdds_wifi.xml`](fastdds_wifi.xml) | Cấu hình DDS cho robot trên Wi-Fi |
| [`test_linux_ros2_tools.py`](test_linux_ros2_tools.py) | Test cho các file trên; phần cần ROS 2 thiếu thì bỏ qua |
| [`se3_quaternion_slerp.py`](se3_quaternion_slerp.py) | Code và số liệu của [01. Kiến trúc ROS 2, DDS và TF2](../book/01_architecture_dds_tf2.md): $SE(3)$, quaternion, SLERP, buffer TF2 thu nhỏ (cần numpy) |
| [`test_architecture_dds_tf2.py`](test_architecture_dds_tf2.py) | Test cho file 01: phần toán chỉ cần numpy, phần QoS, executor, lifecycle, tf2 cần ROS 2 Humble |
| [`manipulator_dls_ik.py`](manipulator_dls_ik.py) | Code và số liệu của [02. Động học và động lực học](../book/02_kinematics_dynamics.md): FK, Jacobian, IK, RNEA, nhận dạng khối lượng, động học các loại đế, slip factor (cần numpy, chạy khoảng 25 s) |
| [`test_manipulator_dls_ik.py`](test_manipulator_dls_ik.py) | Test cho file 02, gồm đối chiếu với động học của repo C (cần `_references/`, `xacro`) và MuJoCo (`pip install mujoco`) |
| [`ch01_diff_drive.py`](ch01_diff_drive.py) | Code và số liệu của [chương 1](../book/01_diff_drive_odometry.md) (cần numpy) |
| [`test_ch01_diff_drive.py`](test_ch01_diff_drive.py) | Test cho chương 1, gồm đối chiếu với C++ gốc của repo A (cần pytest, g++ và `_references/`) |
| [`ch02_wheel_pid.py`](ch02_wheel_pid.py) | Code và số liệu của [chương 2](../book/02_wheel_speed_pid.md) (cần numpy) |
| [`test_ch02_wheel_pid.py`](test_ch02_wheel_pid.py) | Test cho chương 2, gồm đối chiếu với PID gốc của repo A |
| [`ch03_lidar.py`](ch03_lidar.py) | Code và số liệu của [chương 3](../book/03_lidar_deskew.md) (cần numpy) |
| [`test_ch03_lidar.py`](test_ch03_lidar.py) | Test cho chương 3, gồm đối chiếu với parser C++ và bridge gốc của repo A |
| [`ch03_deskew_node.py`](ch03_deskew_node.py) | Node ROS 2 khử méo `/scan` bằng `/odom` (cần ROS 2 Humble) |
| [`ch03_laser_geometry.cpp`](ch03_laser_geometry.cpp) | Kiểm tra khi nào `laser_geometry` bù chuyển động (cần ROS 2 Humble) |
| [`estimation_ekf2d.py`](estimation_ekf2d.py) | Code và số liệu của [03. Ước lượng và định vị](../book/03_estimation_localization.md): EKF 2D encoder + IMU so với dead-reckoning, UKF, ESKF, ICP, NDT (cần numpy, chạy khoảng 40 s) |
| [`test_estimation_ekf2d.py`](test_estimation_ekf2d.py) | Test cho file 03; phần đối chiếu cần `ahrs`, `small_gicp` hoặc `robot_localization`, thiếu thì bỏ qua |
| [`particle_filter_mcl.py`](particle_filter_mcl.py) | Code và số liệu của [mục 03.9. Bộ lọc hạt và MCL](../book/03_estimation_localization.md#mcl): số hạt hiệu dụng, resample, beam model và EM, phục hồi khi bị bế đi (cần numpy, chạy khoảng 80 s) |
| [`test_particle_filter_mcl.py`](test_particle_filter_mcl.py) | Test cho mục 03.9, chỉ cần numpy |
| [`ch04_amcl.py`](ch04_amcl.py) | Code và số liệu của [chương 4](../book/04_amcl.md) (cần numpy, chạy khoảng 1 phút) |
| [`test_ch04_amcl.py`](test_ch04_amcl.py) | Test cho chương 4, gồm đối chiếu với thư viện và node `nav2_amcl` |
| [`test_tier2_examples.py`](test_tier2_examples.py) | Tính lại số trong các bước tính tay và phần tự kiểm tra của chương 1 đến 4 |
| [`ch04_nav2_amcl.cpp`](ch04_nav2_amcl.cpp) | Giao diện C tới thư viện `nav2_amcl`, test tự biên dịch (cần ROS 2 Humble) |
| [`ch04_fake_robot.py`](ch04_fake_robot.py) | Robot giả lập để chạy node `amcl` thật không cần phần cứng (cần ROS 2 Humble) |
| [`slam_occupancy_posegraph.py`](slam_occupancy_posegraph.py) | Code và số liệu của [04. SLAM và lập bản đồ](../book/04_slam_mapping.md): lưới log-odds, FastSLAM, pose graph, quên pose, đóng vòng và loại vòng sai, EKF lặp, dự đoán bằng IMU (cần numpy, chạy khoảng 60 s) |
| [`test_slam_occupancy_posegraph.py`](test_slam_occupancy_posegraph.py) | Test cho file 04 SLAM, gồm đối chiếu với GTSAM (`pip install gtsam`, thiếu thì bỏ qua) |
| [`planning_control.py`](planning_control.py) | Code và số liệu của [05. Lập kế hoạch và điều khiển](../book/05_planning_control.md): A\* so với Hybrid A\*, Pure Pursuit so với Regulated Pure Pursuit, costmap, RRT\*, DWB, TEB, MPPI, các cận lý thuyết (cần numpy, chạy khoảng 60 s) |
| [`test_planning_control.py`](test_planning_control.py) | Test cho `planning_control.py`; phần đối chiếu cần `ompl`, thiếu thì bỏ qua |
| [`trajectory_optimal_control.py`](trajectory_optimal_control.py) | Phần quỹ đạo và điều khiển của file 05: quintic, B-spline, minimum-snap, TOTG, jerk-limited, PID, LQR và dự trữ ổn định, MPC cứng và mềm, CTC và cận sai số (cần numpy, chạy khoảng 10 s) |
| [`test_trajectory_optimal_control.py`](test_trajectory_optimal_control.py) | Test cho `trajectory_optimal_control.py`; phần đối chiếu cần `scipy`, `toppra`, `ruckig`, `osqp`, thiếu thì bỏ qua |
| [`handeye_axxb.py`](handeye_axxb.py) | Kiểm chứng $AX=XB$ cho [06. Thị giác và micro-ROS](../book/06_perception_microros.md): dữ liệu giả có nhiễu, Tsai–Lenz, Park–Martin, tinh chỉnh, suy biến, hệ số nhiễu, loại trạm hỏng (cần numpy, chạy khoảng 25 s) |
| [`test_handeye_axxb.py`](test_handeye_axxb.py) | Test cho `handeye_axxb.py`; phần đối chiếu cần OpenCV, thiếu thì bỏ qua |
| [`perception_microros.py`](perception_microros.py) | Phần còn lại của file 06: hiệu chuẩn camera, EPnP, P3P, RANSAC, IBVS/PBVS/2½D, lọc pose, khung serial XRCE, lọc đồng hồ, ngắt encoder (cần numpy, chạy khoảng 1.5 phút) |
| [`test_perception_microros.py`](test_perception_microros.py) | Test cho `perception_microros.py`; phần đối chiếu cần OpenCV, thiếu thì bỏ qua |
| [`mujoco_urdf2mjcf.py`](mujoco_urdf2mjcf.py) | Code và số liệu của [MuJoCo 01](../mujoco/01_mjcf_modeling_urdf2mjcf.md): kiểm tra quán tính, chuyển URDF sang MJCF, vòng kín, bao lồi, actuator, sensor (cần numpy, mujoco) |
| [`test_mujoco_urdf2mjcf.py`](test_mujoco_urdf2mjcf.py) | Test cho file trên, gồm chuyển URDF thật của repo A và C (cần `_references/`, `xacro`, thiếu thì bỏ qua) |
| [`mujoco_robots.py`](mujoco_robots.py) | Dựng cảnh MJCF chạy được của repo A và repo C từ URDF của chúng |
| [`mujoco_contact_lab.py`](mujoco_contact_lab.py) | Code và số liệu của [MuJoCo 02](../mujoco/02_physics_contacts_solvers.md): tích phân, tiếp xúc mềm, Newton, PGS, nón ma sát, kẹp vật, skid-steer, Mecanum (cần numpy, mujoco) |
| [`test_mujoco_contact_lab.py`](test_mujoco_contact_lab.py) | Test cho file trên, gồm khay nghiêng của repo B (cần `_references/`, thiếu thì bỏ qua) |
| [`mujoco_api_lab.py`](mujoco_api_lab.py) | API Python của [MuJoCo 03](../mujoco/03_python_cpp_ros2_bridge.md): Jacobian, tia, ảnh, tốc độ, luồng (phần ảnh cần EGL hoặc OSMesa) |
| [`mujoco_min.cpp`](mujoco_min.cpp) | Vòng đời của C API, biên dịch với thư viện trong gói pip |
| [`mujoco_ros2_bridge_template.py`](mujoco_ros2_bridge_template.py) | Bridge MuJoCo với ROS 2: `/clock`, `/joint_states`, `/odom`, `/tf`, `/imu/data`, `/scan`, camera, `/cmd_vel` (cần ROS 2 Humble, `--check` thì không cần) |
| [`mujoco_ros2_control.launch.py`](mujoco_ros2_control.launch.py), [`mujoco_diff_drive.yaml`](mujoco_diff_drive.yaml) | Chạy repo A, repo C dưới `mujoco_ros2_control` (cần ROS 2 Humble) |
| [`test_mujoco_ros2_bridge.py`](test_mujoco_ros2_bridge.py) | Test cho bridge, API và `mujoco_robots.py`, không cần ROS |
| [`mujoco_sysid.py`](mujoco_sysid.py) | Code và số liệu của [MuJoCo 04](../mujoco/04_sim_to_real_sysid.md): khớp ma sát, quán tính, trễ; Allan variance; domain randomization (cần numpy, mujoco, chạy khoảng 10 s) |
| [`test_mujoco_sysid.py`](test_mujoco_sysid.py) | Test cho `mujoco_sysid.py` |
| [`bench_metrics.py`](bench_metrics.py) | Metric chuẩn dùng chung cho giao thức đo ở [Ba robot thật](../repos/index.md): ATE, RPE, vọt lố, thời gian ổn định, jitter, khoảng tin cậy tỉ lệ thành công (cần numpy) |
| [`test_bench_metrics.py`](test_bench_metrics.py) | Test cho `bench_metrics.py` |
| [`repo_a_drive_lab.py`](repo_a_drive_lab.py), [`amr_slew.h`](amr_slew.h) | Số liệu của [Repo 1](../repos/01_esp32_4wd_amr_deep_dive.md): giới hạn, tăng tốc, trễ, costmap, EKF; bộ giới hạn gia tốc cho firmware (cần numpy, g++, `_references/`) |
| [`test_repo_a_drive_lab.py`](test_repo_a_drive_lab.py) | Test cho file trên |
| [`repo_b_fleet_lab.py`](repo_b_fleet_lab.py) | Chạy đội AGV của [Repo 2](../repos/02_sorting_robot_sim_deep_dive.md) không cần màn hình, đo và so bản vá theo seed (cần mujoco, `_references/`; 10 phút mô phỏng tốn 6 đến 8 phút máy) |
| [`test_repo_b_fleet_lab.py`](test_repo_b_fleet_lab.py) | Test cho file trên |
| [`repo_c_ibvs_lab.py`](repo_c_ibvs_lab.py) | Số liệu của [Repo 3](../repos/03_esp32_eye_in_hand_arm_deep_dive.md): vòng IBVS, độ phân giải PWM, sai số từng khâu (cần numpy, `_references/`, khoảng 40 s) |
| [`test_repo_c_ibvs_lab.py`](test_repo_c_ibvs_lab.py) | Test cho file trên |
| [`amr_upgrades_lab.py`](amr_upgrades_lab.py) | Code và số liệu của [AMR 1](../amr_research/01_algorithm_upgrades.md): ICR, độ trễ encoder với IMU, EKF thích nghi, NMPC, vật cản động, bảng ablation (cần numpy; đọc bag thì thêm `rosbags`) |
| [`amr_lowlevel_lab.py`](amr_lowlevel_lab.py) | Tầng bánh xe của AMR 1: bù pin, feedforward gia tốc, ghép chéo, thời gian đáp ứng FreeRTOS (cần numpy) |
| [`test_amr_upgrades_lab.py`](test_amr_upgrades_lab.py) | Test cho hai file trên |
| [`mecanum_lab.py`](mecanum_lab.py) | Code và số liệu của [AMR 2](../amr_research/02_mecanum_wheel_branch.md): động học, null-space, co vận tốc, tải lệch, EKF, NMPC, ba mô hình MuJoCo (cần numpy, phần cuối cần mujoco; chạy hết khoảng 40 s) |
| [`mecanum_kinematics.h`](mecanum_kinematics.h) | Động học Mecanum cho firmware ESP32, không phụ thuộc Arduino |
| [`test_mecanum_lab.py`](test_mecanum_lab.py) | Test cho hai file trên (phần header cần g++) |

```bash
pip install numpy pytest
python3 -m pytest -q docs/scripts
```

Thêm `pip install mujoco` để chạy cả test MuJoCo. Máy không có màn hình thì đặt `MUJOCO_GL=egl` trước lệnh `pytest`.

File `pytest.ini` ở gốc repo tắt plugin `launch_testing` của ROS 2: plugin này import mọi file test khi thu thập, nên máy có ROS 2 mà thiếu `mujoco` thì cả lượt chạy dừng với lỗi `found no collectors`.

Không có Ubuntu 22.04 thì có thể chạy phần cần ROS 2 bằng gói Humble của RoboStack, cài qua [micromamba](https://mamba.readthedocs.io/). Đây là môi trường đã dùng để kiểm chứng file 01 và chương 3, 4:

```bash
micromamba create -n ros -c robostack-humble -c conda-forge ros-humble-rclpy ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-tf2-ros ros-humble-laser-geometry ros-humble-nav2-amcl ros-humble-rmw-fastrtps-cpp compilers pytest
```

```bash
micromamba run -n ros python -m pytest -q docs/scripts/test_architecture_dds_tf2.py docs/scripts/test_ch03_lidar.py docs/scripts/test_ch04_amcl.py
```
