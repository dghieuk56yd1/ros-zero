# Giáo trình

Các chương thuật toán, mỗi chương theo đủ sáu bước quy định trong `CLAUDE.md`.

| Chương | Nội dung | Trạng thái |
|---|---|---|
| [01. Kiến trúc ROS 2, DDS và TF2](01_architecture_dds_tf2.md) | Discovery, QoS, executor và callback group, lifecycle, $SO(3)$/$SE(3)$, quaternion, TF2, URDF | Xong |
| [1. Động học vi sai và odometry](01_diff_drive_odometry.md) | Động học nghịch và thuận, giới hạn tốc độ bánh, tích phân cung tròn, covariance, hiệu chỉnh $r$ và $L$ | Xong |
| [02b. Động học và động lực học tay máy](02b_manipulator_kinematics_dynamics.md) | DH, PoE, Jacobian, kỳ dị, IK giải tích và số, CLIK, Euler-Lagrange, RNEA, skid-steer, Ackermann, Mecanum | Xong |
| [2. PID tốc độ bánh](02_wheel_speed_pid.md) | Nhận dạng động cơ, đo tốc độ từ encoder, đặt cực PI, feedforward, chống windup | Xong |
| [3. LiDAR và khử méo do chuyển động](03_lidar_deskew.md) | Tách khung LDS-006, gom vòng quét, mốc thời gian, de-skew bằng odometry | Xong |
| [4. AMCL](04_amcl.md) | Bộ lọc hạt, mô hình odometry, likelihood field, KLD-sampling, khởi tạo và phục hồi, `map → odom` | Xong |
