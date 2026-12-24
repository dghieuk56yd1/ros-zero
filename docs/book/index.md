# Giáo trình

Mỗi thuật toán theo đủ sáu bước quy định trong `CLAUDE.md`. Đọc **sáu chương chính** theo thứ tự 01 đến 06. **Chuyên đề** đi sâu một bài toán trên robot thật của repo A; chương chính dẫn link tới chúng thay vì viết lại.

## Sáu chương chính

| Chương | Nội dung | Script |
|---|---|---|
| [01. Kiến trúc ROS 2, DDS và TF2](01_architecture_dds_tf2.md) | Discovery, QoS và giá của reliable, executor, điều kiện deadlock và cận đáp ứng, lifecycle, $SO(3)$/$SE(3)$, exp/log, adjoint, quaternion, TF2, URDF | `se3_quaternion_slerp.py` |
| [02. Động học và động lực học](02_kinematics_dynamics.md) | DH, PoE, Jacobian, kỳ dị, IK giải tích và số, CLIK, Euler-Lagrange, RNEA, nhận dạng khối lượng; vi sai, skid-steer (ICR, slip factor), Ackermann, omni, Mecanum | `manipulator_dls_ik.py` |
| [03. Ước lượng và định vị](03_estimation_localization.md) | Bayes, KF, EKF (Joseph), UKF, ESKF, Mahony/Madgwick, RK2/RK4, covariance cho `robot_localization`, ICP, GICP, NDT, Particle Filter và MCL (resample, beam model, KLD, kidnapped robot) | `estimation_ekf2d.py`, `particle_filter_mcl.py` |
| [04. SLAM và lập bản đồ](04_slam_mapping.md) | Occupancy grid log-odds, FastSLAM, pose graph trên $SE(3)$, đóng vòng và tập vòng hợp nhau, SLAM Toolbox, Cartographer, FAST-LIO | `slam_occupancy_posegraph.py` |
| [05. Lập kế hoạch và điều khiển](05_planning_control.md) | Costmap, A\*, D\* Lite, Theta\*, Hybrid A\*, State Lattice, RRT\*, BIT\*, minimum-snap, TOTG, Ruckig, RPP, DWB, TEB, MPPI, PID, LQR, MPC, CTC | `planning_control.py`, `trajectory_optimal_control.py` |
| [06. Thị giác và micro-ROS](06_perception_microros.md) | Camera pinhole, Zhang, EPnP, P3P, RANSAC, hand-eye $AX=XB$, IBVS, PBVS, 2½D, lọc pose 6D, XRCE-DDS, `rclc`, đồng bộ giờ, encoder và PWM | `handeye_axxb.py`, `perception_microros.py` |

## Chuyên đề trên robot thật

| Chuyên đề | Nội dung | Nên đọc cùng |
|---|---|---|
| [Chương 1. Động học vi sai và odometry](01_diff_drive_odometry.md) | Động học nghịch và thuận, giới hạn tốc độ bánh, tích phân cung tròn, covariance, hiệu chỉnh $r$ và $L$ | 02, 03 |
| [Chương 2. PID tốc độ bánh](02_wheel_speed_pid.md) | Nhận dạng động cơ, đo tốc độ từ encoder, đặt cực PI, feedforward, chống windup | 05 |
| [Chương 3. LiDAR và khử méo do chuyển động](03_lidar_deskew.md) | Tách khung LDS-006, gom vòng quét, mốc thời gian, de-skew bằng odometry | 03, 04 |
| [Chương 4. AMCL](04_amcl.md) | Bộ lọc hạt, mô hình odometry, likelihood field, KLD-sampling, khởi tạo và phục hồi, `map → odom` | 03 |
