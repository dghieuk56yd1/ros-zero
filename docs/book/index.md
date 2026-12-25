# Thuật toán tổng quát và chuyên đề trên xe thật

Trang mục lục cho tầng 2 và tầng 3. **Tầng 2** đi trọn một chiếc xe thật với số cụ thể (chương 1 đến 4). **Tầng 3** làm lại từng ý đó ở dạng tổng quát (chương 02 đến 06), nên đọc tầng 2 trước. Mỗi thuật toán theo đủ sáu bước: bài toán, dẫn xuất, mã giả, code chạy được, phân tích, ví dụ số.

## Tầng 2: chiếc xe đầu tiên (Bước 5 đến 8)

| Bài | Nội dung | Dạng tổng quát ở |
|---|---|---|
| [Bước 5. Động học vi sai và odometry](01_diff_drive_odometry.md) (chương 1) | Động học nghịch và thuận, giới hạn tốc độ bánh, tích phân cung tròn, covariance, hiệu chỉnh $r$ và $L$ | Bước 9, 10 |
| [Bước 6. PID tốc độ bánh](02_wheel_speed_pid.md) (chương 2) | Nhận dạng động cơ, đo tốc độ từ encoder, đặt cực PI, feedforward, chống windup | Bước 12 |
| [Bước 7. LiDAR và khử méo do chuyển động](03_lidar_deskew.md) (chương 3) | Tách khung LDS-006, gom vòng quét, mốc thời gian, khử méo bằng odometry | Bước 10, 11 |
| [Bước 8. AMCL](04_amcl.md) (chương 4) | Bộ lọc hạt, mô hình odometry, likelihood field, KLD-sampling, khởi tạo và phục hồi, `map → odom` | Bước 10 |

## Sáu chương chính (Bước 4 và Bước 9 đến 13)

| Bài | Nội dung | Script |
|---|---|---|
| [Bước 4. Kiến trúc ROS 2, DDS và TF2](01_architecture_dds_tf2.md) (chương 01) | Discovery, QoS và giá của reliable, executor, điều kiện deadlock và cận đáp ứng, lifecycle, $SO(3)$/$SE(3)$, exp/log, adjoint, quaternion, TF2, URDF | `se3_quaternion_slerp.py` |
| [Bước 9. Động học và động lực học](02_kinematics_dynamics.md) (chương 02) | DH, PoE, Jacobian, kỳ dị, IK giải tích và số, CLIK, Euler-Lagrange, RNEA, nhận dạng khối lượng; vi sai, skid-steer (ICR, slip factor), Ackermann, omni, Mecanum | `manipulator_dls_ik.py` |
| [Bước 10. Ước lượng và định vị](03_estimation_localization.md) (chương 03) | Bayes, KF, EKF (Joseph), UKF, ESKF, Mahony/Madgwick, RK2/RK4, covariance cho `robot_localization`, ICP, GICP, NDT, Particle Filter và MCL (resample, beam model, KLD, kidnapped robot) | `estimation_ekf2d.py`, `particle_filter_mcl.py` |
| [Bước 11. SLAM và lập bản đồ](04_slam_mapping.md) (chương 04) | Occupancy grid log-odds, FastSLAM, pose graph trên $SE(3)$, đóng vòng và tập vòng hợp nhau, SLAM Toolbox, Cartographer, FAST-LIO | `slam_occupancy_posegraph.py` |
| [Bước 12. Lập kế hoạch và điều khiển](05_planning_control.md) (chương 05) | Costmap, A\*, D\* Lite, Theta\*, Hybrid A\*, State Lattice, RRT\*, BIT\*, minimum-snap, TOTG, Ruckig, RPP, DWB, TEB, MPPI, PID, LQR, MPC, CTC | `planning_control.py`, `trajectory_optimal_control.py` |
| [Bước 13. Thị giác và micro-ROS](06_perception_microros.md) (chương 06) | Camera pinhole, Zhang, EPnP, P3P, RANSAC, hand-eye $AX=XB$, IBVS, PBVS, 2½D, lọc pose 6D, XRCE-DDS, `rclc`, đồng bộ giờ, encoder và PWM | `handeye_axxb.py`, `perception_microros.py` |
