# ROS 2 Algorithm Masterbook

Sách tự học thuật toán robotics và điều khiển trên **ROS 2 Humble (Ubuntu 22.04 LTS)**, đi từ số 0. Sách có 22 bước, xếp thành sáu tầng, tầng dưới tạo ra thứ mà tầng trên dùng.

**Mới bắt đầu?** Đọc [Lộ trình 12 tuần](roadmap.md), rồi sang [Bước 1](01_linux_ubuntu_from_zero.md) và cứ bấm nút sang trang kế ở cuối mỗi bài.

| Tầng | Câu hỏi được trả lời | Các bước |
|---|---|---|
| **1. Công cụ và nền ROS 2** | Các chương trình của robot nói chuyện với nhau thế nào? | [1. Linux](01_linux_ubuntu_from_zero.md) · [2. Dòng lệnh ROS 2](02_ros2_cli_from_zero.md) · [3. Tự viết node](03_write_ros2_nodes.md) · [4. Kiến trúc, DDS, TF2](book/01_architecture_dds_tf2.md) |
| **2. Chiếc xe đầu tiên** | Một chiếc xe thật đi từ bánh xe tới bản đồ ra sao? | [5. Odometry](book/01_diff_drive_odometry.md) · [6. PID](book/02_wheel_speed_pid.md) · [7. LiDAR](book/03_lidar_deskew.md) · [8. AMCL](book/04_amcl.md) |
| **3. Thuật toán tổng quát** | Dạng tổng quát của những ý đó là gì? | [9. Động học](book/02_kinematics_dynamics.md) · [10. Ước lượng](book/03_estimation_localization.md) · [11. SLAM](book/04_slam_mapping.md) · [12. Lập kế hoạch, điều khiển](book/05_planning_control.md) · [13. Thị giác, micro-ROS](book/06_perception_microros.md) |
| **4. Mô phỏng** | Thử ở đâu khi chưa có robot? | [14. MJCF](mujoco/01_mjcf_modeling_urdf2mjcf.md) · [15. Tiếp xúc](mujoco/02_physics_contacts_solvers.md) · [16. Cầu nối ROS 2](mujoco/03_python_cpp_ros2_bridge.md) · [17. Ra robot thật](mujoco/04_sim_to_real_sysid.md) |
| **5. Ba robot thật** | Ba repo thật đang sai ở đâu? | [18. Xe AMR](repos/01_esp32_4wd_amr_deep_dive.md) · [19. Đội AGV](repos/02_sorting_robot_sim_deep_dive.md) · [20. Tay máy](repos/03_esp32_eye_in_hand_arm_deep_dive.md) |
| **6. Nâng cấp và nghiên cứu** | Sửa cái gì thì được bao nhiêu? | [21. Nâng cấp 4WD](amr_research/01_algorithm_upgrades.md) · [22. Bánh Mecanum](amr_research/02_mecanum_wheel_branch.md) |

**Tra cứu**: [bản kiểm kê nguồn](00_audit_inventory.md), [tham số YAML của ba repo](repos/yaml_parameters.md), [code chạy kèm sách](scripts/index.md).

!!! warning "Chưa có phép đo nào trên robot thật"
    Mọi con số lấy từ mô phỏng hoặc từ code gốc của ba repo chạy lại trên máy tính. Mục "Mức kiểm chứng" ở đầu mỗi trang ghi rõ phần nào đã chạy, phần nào chỉ đọc code, phần nào là giả định.
