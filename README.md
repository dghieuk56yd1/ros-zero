# ros2-algorithm-masterbook

Sách tự học thuật toán robotics và điều khiển trên **ROS 2 Humble (Ubuntu 22.04)**, viết bằng tiếng Việt. Đi từ dòng lệnh Linux đầu tiên đến lúc tự nâng cấp được một robot thật. Mỗi thuật toán có đủ: vì sao cần, dẫn xuất từng dòng, ví dụ tính tay, code chạy được, chỗ hay sai, câu tự kiểm tra.

Ví dụ lấy từ ba repo có thật: một xe AMR dùng ESP32, một đội 40 xe phân loại hàng trong MuJoCo, một tay máy có camera ở cổ tay.

## Bắt đầu từ đâu

| Bạn là | Mở trang |
|---|---|
| Người mới hoàn toàn | [Lộ trình 12 tuần](docs/roadmap.md), rồi [Bước 1](docs/01_linux_ubuntu_from_zero.md) |
| Đã biết ROS 2, chưa vững thuật toán | [Bước 5](docs/book/01_diff_drive_odometry.md) |
| Biết dùng `ros2 run` nhưng chưa tự viết node | [Bước 3](docs/03_write_ros2_nodes.md) |
| Chỉ quan tâm một robot | [Đường tắt theo mục tiêu](docs/roadmap.md#tracks) |
| Đang tìm đề tài đồ án | [Chọn đồ án tốt nghiệp](docs/roadmap.md#thesis) |

## Bản đồ sách: 6 tầng, 22 bước

| Tầng | Bước | Nội dung |
|---|---|---|
| **1. Công cụ và nền ROS 2** | 1 đến 4 | [Linux](docs/01_linux_ubuntu_from_zero.md), [dòng lệnh ROS 2](docs/02_ros2_cli_from_zero.md), [tự viết node](docs/03_write_ros2_nodes.md), [kiến trúc ROS 2, DDS, TF2](docs/book/01_architecture_dds_tf2.md) |
| **2. Chiếc xe đầu tiên** | 5 đến 8 | [Odometry](docs/book/01_diff_drive_odometry.md), [PID bánh xe](docs/book/02_wheel_speed_pid.md), [LiDAR](docs/book/03_lidar_deskew.md), [AMCL](docs/book/04_amcl.md) |
| **3. Thuật toán tổng quát** | 9 đến 13 | [Động học, động lực học](docs/book/02_kinematics_dynamics.md), [ước lượng](docs/book/03_estimation_localization.md), [SLAM](docs/book/04_slam_mapping.md), [lập kế hoạch, điều khiển](docs/book/05_planning_control.md), [thị giác, micro-ROS](docs/book/06_perception_microros.md) |
| **4. Mô phỏng** | 14 đến 17 | [URDF sang MJCF](docs/mujoco/01_mjcf_modeling_urdf2mjcf.md), [tiếp xúc](docs/mujoco/02_physics_contacts_solvers.md), [cầu nối ROS 2](docs/mujoco/03_python_cpp_ros2_bridge.md), [ra robot thật](docs/mujoco/04_sim_to_real_sysid.md) |
| **5. Ba robot thật** | 18 đến 20 | [Xe AMR ESP32](docs/repos/01_esp32_4wd_amr_deep_dive.md), [đội AGV](docs/repos/02_sorting_robot_sim_deep_dive.md), [tay máy](docs/repos/03_esp32_eye_in_hand_arm_deep_dive.md) |
| **6. Nâng cấp và nghiên cứu** | 21, 22 | [Thuật toán cho xe 4WD](docs/amr_research/01_algorithm_upgrades.md), [chuyển sang bánh Mecanum](docs/amr_research/02_mecanum_wheel_branch.md) |
| Tra cứu | | [Bản kiểm kê nguồn](docs/00_audit_inventory.md), [tham số YAML](docs/repos/yaml_parameters.md), [code chạy kèm](docs/scripts/index.md) |

Đầu mỗi trang có một khung cho biết **cần gì trước**, **học xong làm được gì** và **bước sau dùng nó vào việc gì**.

## Xem sách trên máy

Đọc trên GitHub cũng được, nhưng khung ghi chú và code chèn từ script chỉ hiện đúng ở bản web.

```bash
pip install -r requirements-docs.txt
```

```bash
mkdocs serve
```

Mở <http://127.0.0.1:8000>. Công thức và sơ đồ cần mạng để tải MathJax và Mermaid từ CDN.

## Chạy code trong sách

Phần lớn script chỉ cần numpy, không cần ROS 2 hay robot:

```bash
pip install numpy pytest mujoco
```

```bash
python3 docs/scripts/ch01_diff_drive.py
```

```bash
MUJOCO_GL=egl python3 -m pytest -q docs/scripts
```

Test nào thiếu ROS 2 hoặc thiếu thư mục `_references/` thì tự bỏ qua. Cách tạo `_references/` nằm ở mục 3 của [CLAUDE.md](CLAUDE.md).

## Điều nên biết trước khi tin một con số

- Mọi số đo trong sách là **mô phỏng** hoặc chạy lại code gốc trên máy tính. **Chưa có phép đo nào trên robot thật.** Đầu mỗi trang có mục "Mức kiểm chứng".
- Repo `esp32-4wd-amr-ros2-humble` **không phải xe 4WD**: code lái hai bánh vi sai và một bánh tự lựa. Phần 4WD và Mecanum trong sách là đề xuất mới.
- Hai khóa Udemy nhắc trong lộ trình chỉ ghi theo **chủ đề**, vì chưa truy cập được danh sách bài giảng.

## Đóng góp

Quy ước viết và các bước kiểm tra trước khi commit: [CLAUDE.md](CLAUDE.md).

Một phần ý dựa trên [*ROS 2: Zero to Robot*](https://github.com/pouya-mansournia/ros2-zero-to-robot) của Pouya Mansournia, giấy phép [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Nguồn đó viết cho ROS 2 Jazzy; phần dùng trong sách đã viết lại bằng tiếng Việt và đối chiếu với Humble.
