# Lộ trình 12 tuần từ số 0

Sách có 22 bước, xếp thành sáu tầng. Tầng dưới tạo ra thứ mà tầng trên dùng: đi lần lượt từ Bước 1 đến Bước 22 thì mỗi ý chính đều dựa trên ý đã học. Thỉnh thoảng một trang có link chỉ tới bước **sau**; đó là chỗ đào sâu, chưa cần mở. Thanh bên trái xếp đúng thứ tự này, cuối mỗi trang có nút sang bước kế tiếp.

## 1. Sáu tầng, mỗi tầng trả lời một câu hỏi {#map}

```mermaid
flowchart TB
    T1["Tầng 1. Công cụ và nền ROS 2<br/>Bước 1 đến 4"]
    T2["Tầng 2. Chiếc xe đầu tiên<br/>Bước 5 đến 8"]
    T3["Tầng 3. Thuật toán tổng quát<br/>Bước 9 đến 13"]
    T4["Tầng 4. Mô phỏng<br/>Bước 14 đến 17"]
    T5["Tầng 5. Ba robot thật<br/>Bước 18 đến 20"]
    T6["Tầng 6. Nâng cấp và nghiên cứu<br/>Bước 21, 22"]
    T1 -->|"topic, node tự viết, khung tọa độ"| T2
    T2 -->|"một ví dụ cụ thể cho mỗi ý"| T3
    T3 -->|"công thức cần đem thử"| T4
    T4 -->|"chỗ thử không sợ hỏng"| T5
    T5 -->|"điểm yếu đã đo được"| T6
```

| Tầng | Câu hỏi | Vì sao phải đứng trước tầng sau |
|---|---|---|
| 1 | Chương trình của robot nói chuyện với nhau thế nào? | Không đọc được topic và TF thì không thấy thuật toán chạy đúng hay sai |
| 2 | Một chiếc xe thật đi từ bánh xe tới bản đồ ra sao? | Mỗi ý khó ở tầng 3 (covariance, Bayes, PID) đã gặp một lần ở dạng nhỏ, có số cụ thể |
| 3 | Dạng tổng quát của những ý đó là gì? | Có công thức chung thì mới áp được cho tay máy, xe bốn bánh, Mecanum |
| 4 | Thử ở đâu khi chưa có robot? | Phân tích ở tầng 5 chạy lại lỗi của repo trong mô phỏng |
| 5 | Ba repo thật đang sai ở đâu? | Phải biết điểm yếu nào đáng tiền nhất trước khi nâng cấp |
| 6 | Sửa cái gì thì được bao nhiêu? | Đích của lộ trình: từ đây chọn đề tài riêng |

## 2. Mười hai tuần {#weeks}

Ước lượng 12 đến 15 giờ mỗi tuần, gồm cả chạy code. Con số này là dự đoán của tôi, chưa có ai học thử. Tuần nào chưa đạt cột cuối thì ở lại thêm, đừng đi tiếp.

| Tuần | Bước trong sách | Video Udemy xem song song | Qua tuần khi làm được |
|---|---|---|---|
| **1** | [1. Linux](01_linux_ubuntu_from_zero.md), [2. Dòng lệnh ROS 2](02_ros2_cli_from_zero.md) | Chưa cần. Khóa ở tuần 2 đòi biết trước topic, node: Bước 2 dạy phần đó | Bật từng lỗi trong bốn lỗi của [`fake_esp32_base.py`](scripts/fake_esp32_base.py) và tìm ra bằng dòng lệnh |
| **2** | [3. Tự viết node ROS 2](03_write_ros2_nodes.md), [4. Kiến trúc ROS 2, DDS, TF2](book/01_architecture_dds_tf2.md) | **TF, URDF, RViz, Gazebo**: chủ đề TF, viết URDF, `robot_state_publisher` | Node [`stuck_detector`](03_write_ros2_nodes.md#exercise) bạn tự viết đỗ test; vẽ lại cây TF của repo A mà không nhìn; nói được vì sao publisher best effort không nối được với subscriber reliable |
| **3** | [5. Động học vi sai, odometry](book/01_diff_drive_odometry.md), [6. PID tốc độ bánh](book/02_wheel_speed_pid.md) | **TF, URDF, RViz, Gazebo**: chủ đề URDF cho robot di động, Xacro | Tính tay: bán kính bánh sai 2 % thì sau 10 m odometry sai bao nhiêu; giải thích vì sao bánh kẹt 0.8 s làm xe chạy lố |
| **4** | [7. LiDAR](book/03_lidar_deskew.md), [8. AMCL](book/04_amcl.md) | **TF, URDF, RViz, Gazebo**: chủ đề đưa robot vào Gazebo, mô phỏng cảm biến | Giải thích vì sao xe quay thì vòng quét méo; vì sao AMCL cần xe chạy một đoạn mới hội tụ |
| **5** | [9. Động học và động lực học](book/02_kinematics_dynamics.md) | **Nav2**: chủ đề cài đặt ROS 2 và Nav2 | Viết tay tốc độ bốn bánh Mecanum khi xe đi ngang sang trái; giải thích vì sao gần điểm kỳ dị khớp quay rất nhanh |
| **6** | [10. Ước lượng và định vị](book/03_estimation_localization.md) | Nghỉ video. Đây là tuần nặng toán nhất | Tự viết EKF ba trạng thái cho encoder và gyro, so với [`estimation_ekf2d.py`](scripts/estimation_ekf2d.py) |
| **7** | [11. SLAM](book/04_slam_mapping.md) | **Nav2**: chủ đề tạo và lưu bản đồ bằng SLAM | Dựng và lưu được một bản đồ trong Gazebo; giải thích vì sao một vòng đóng sai phá cả bản đồ |
| **8** | [12. Lập kế hoạch và điều khiển](book/05_planning_control.md) | **Nav2**: chủ đề dẫn đường trên bản đồ đã lưu, chạy trong Gazebo | **Mốc baseline**: Nav2 mặc định đi 10 đích trong Gazebo, có rosbag và số đo (xem [mục 3](#baseline)) |
| **9** | [13. Thị giác và micro-ROS](book/06_perception_microros.md), [14. MJCF từ URDF](mujoco/01_mjcf_modeling_urdf2mjcf.md) | Xem lại **TF, URDF**: chủ đề URDF cho Gazebo, để so với MJCF | Chuyển URDF của repo A sang MJCF; xe đứng yên trên sàn, không lún, không trôi |
| **10** | [15. Tiếp xúc](mujoco/02_physics_contacts_solvers.md), [16. Cầu nối ROS 2](mujoco/03_python_cpp_ros2_bridge.md), [17. Ra robot thật](mujoco/04_sim_to_real_sysid.md) | Không cần | Thấy `/scan`, `/odom` từ MuJoCo trong RViz; nói được trễ bao nhiêu thì vòng điều khiển bắt đầu lắc |
| **11** | [18. Xe AMR](repos/01_esp32_4wd_amr_deep_dive.md), [19. Đội AGV](repos/02_sorting_robot_sim_deep_dive.md), [20. Tay máy](repos/03_esp32_eye_in_hand_arm_deep_dive.md) | Không cần | Đọc cả ba, chọn **một**: sửa lỗi xếp đầu bảng của nó trong mô phỏng, đo trước và sau |
| **12** | [21. Nâng cấp 4WD](amr_research/01_algorithm_upgrades.md), [22. Mecanum](amr_research/02_mecanum_wheel_branch.md) | Mở lại cấu hình Nav2 ở tuần 8 để so | Chạy lại bảng ablation; viết một trang đề cương theo [mục 7](#thesis) |

Hai ràng buộc về thứ tự: khóa **TF, URDF** xong trước khi chạm vào MuJoCo và URDF của ba repo. Khóa **Nav2** xong, có số đo baseline, rồi mới sang phần nâng cấp AMR và Mecanum.

## 3. Mốc baseline ở tuần 8 {#baseline}

Mọi câu "tốt hơn" ở tầng 6 đều cần một con số để so. Tuần 8 tạo ra con số đó.

1. Chạy Nav2 với tham số mặc định, trên bản đồ đã lưu ở tuần 7.
2. Gửi 10 đích giống nhau, cùng thứ tự, lặp lại 3 lần. Ghi rosbag.
3. Đổi vị trí thật (từ Gazebo) và vị trí ước lượng sang file TUM, rồi chạy:

    ```bash
    python3 docs/scripts/bench_metrics.py ate truth.tum estimate.tum
    ```

4. Ghi lại: số đích tới được, ATE (m), thời gian tới đích (s), khoảng cách nhỏ nhất tới vật cản (m).

Từ đây **không sửa** cấu hình baseline nữa. Mỗi thử nghiệm sau này là một bản sao, chỉ đổi một thứ.

## 4. Một ý đi xuyên qua các tầng {#threads}

Khi thấy một khái niệm khó, tra bảng này để quay về chỗ nó xuất hiện lần đầu ở dạng đơn giản.

| Ý | Gặp lần đầu | Dạng tổng quát | Trên robot thật | Đẩy tới cùng |
|---|---|---|---|---|
| Bánh xe → chuyển động của thân | [1.2](book/01_diff_drive_odometry.md) hai bánh | [02.8](book/02_kinematics_dynamics.md#bases) mọi loại bánh | [R1.2.1](repos/01_esp32_4wd_amr_deep_dive.md#limits) | [N1.2](amr_research/01_algorithm_upgrades.md#icr) trượt, [N2.3](amr_research/02_mecanum_wheel_branch.md#kinematics) Mecanum |
| Sai số cộng dồn | [1.4](book/01_diff_drive_odometry.md) covariance | [03.3](book/03_estimation_localization.md#ekf) EKF | [R1.5](repos/01_esp32_4wd_amr_deep_dive.md#roadmap) thêm IMU | [N1.4](amr_research/01_algorithm_upgrades.md#adaptive) thích nghi, [N2.7](amr_research/02_mecanum_wheel_branch.md#fusion) |
| Vòng phản hồi | [2.4](book/02_wheel_speed_pid.md) PID | [05.6](book/05_planning_control.md#control) LQR, MPC | [R1.2.3](repos/01_esp32_4wd_amr_deep_dive.md#ramp) | [N1.5](amr_research/01_algorithm_upgrades.md#lowlevel), [N1.8](amr_research/01_algorithm_upgrades.md#controllers) NMPC |
| Dữ liệu này đo **lúc nào** | [3.4](book/03_lidar_deskew.md#stamps) mốc giờ vòng quét | [06.7](book/06_perception_microros.md#timing) đồng bộ giờ | [R1.2.5](repos/01_esp32_4wd_amr_deep_dive.md#lidar-time), [R3.3](repos/03_esp32_eye_in_hand_arm_deep_dive.md#frames-time) | [N1.3](amr_research/01_algorithm_upgrades.md#delay) trễ encoder và IMU |
| Đoán, đo, sửa | [4.3](book/04_amcl.md) bộ lọc hạt | [03.1](book/03_estimation_localization.md#bayes) Bayes | [R1.2.6](repos/01_esp32_4wd_amr_deep_dive.md#fusion) | [N2.8](amr_research/02_mecanum_wheel_branch.md#nav2) AMCL đi mọi hướng |
| Tìm tham số khớp số liệu nhất | [2.2](book/02_wheel_speed_pid.md#identify) đo động cơ | [02.5](book/02_kinematics_dynamics.md#ik-numeric) IK, [04.3](book/04_slam_mapping.md#pose-graph) đồ thị | [R3.2.3](repos/03_esp32_eye_in_hand_arm_deep_dive.md#ibvs) IBVS | [N1.2](amr_research/01_algorithm_upgrades.md#icr) tìm ICR từ rosbag |
| Tìm đường | [05.2](book/05_planning_control.md#graph-search) A\* | [05.3](book/05_planning_control.md#sampling) lấy mẫu | [R2.2](repos/02_sorting_robot_sim_deep_dive.md#modules) A\* cho 40 xe | [R2.5](repos/02_sorting_robot_sim_deep_dive.md#roadmap) |

## 5. Cách học một bước {#how}

1. **Đọc khung đầu trang**: cần gì trước, học xong làm được gì. Thiếu phần "cần có trước" thì quay lại.
2. **Đọc lý do và hình dung** của từng mục. Lần đầu có thể lướt phần chứng minh.
3. **Làm lại ví dụ số bằng tay**, che kết quả. Đây là bước không nên bỏ.
4. **Chạy script** ghi ở đầu trang. Đổi một tham số, **đoán trước** kết quả, rồi chạy lại.
5. **Trả lời câu tự kiểm tra** trước khi mở đáp án. Sai quá nửa thì đọc lại mục đó.

## 6. Đường tắt theo mục tiêu {#tracks}

| Mục tiêu | Đi các bước | Bỏ qua được |
|---|---|---|
| Làm xe tự hành | 1 đến 8, mục 02.8 của Bước 9, 10, 11, 12, mục 06.6 và 06.7 của Bước 13, 18, 21 | Phần tay máy của Bước 9, thị giác, 19, 20 |
| Làm xe Mecanum | Như trên, thêm 14, 15, 22 | 19, 20 |
| Làm tay máy | 1 đến 4, 6, 9, mục 03.1 đến 03.3, mục 05.3, 05.4, 05.6, 13 đến 17, 20 | 5, 7, 8, 11, 18, 19, 21, 22 |
| Điều phối nhiều robot | 1 đến 5, mục 05.1 và 05.2, 19 | Phần còn lại; repo B có sẵn mô hình MuJoCo nên không cần tự dựng |

## 7. Chọn đồ án tốt nghiệp {#thesis}

`[Đề xuất mới - chưa có trong repo gốc]` Năm hướng dưới đây lấy từ điểm yếu **đã đo được** ở tầng 5 và 6. Mọi con số là mô phỏng.

| Đề tài | Nền trong sách | Cần phần cứng | Số đo chính | Rủi ro lớn nhất |
|---|---|---|---|---|
| **A. Odometry chịu trượt cho xe ESP32**: giới hạn gia tốc, EKF encoder và IMU có cổng chống trượt | [R1.5](repos/01_esp32_4wd_amr_deep_dive.md#roadmap), [N1.4](amr_research/01_algorithm_upgrades.md#adaptive) | Xe repo A, IMU 6 trục | ATE; sai số một lần đảo chiều | Cần cách đo vị trí thật độc lập với xe |
| **B. Tăng năng suất đội AGV** | [R2.5](repos/02_sorting_robot_sim_deep_dive.md#roadmap) | Không | Kiện/giờ, số lần chạm, trên nhiều seed | Năng suất dao động lớn giữa các seed, phải chạy đủ nhiều |
| **C. Gắp bằng camera cổ tay có hiệu chuẩn** | [R3.5](repos/03_esp32_eye_in_hand_arm_deep_dive.md#roadmap), [06.3](book/06_perception_microros.md#hand-eye) | Tay repo C | Tỉ lệ gắp kèm khoảng tin cậy | Servo hobby không báo vị trí thật |
| **D. Xe Mecanum phát hiện bánh hỏng** | [N2.4](amr_research/02_mecanum_wheel_branch.md#null), [N2.7](amr_research/02_mecanum_wheel_branch.md#fusion) | Mô phỏng trước; khung mới, 4 động cơ có encoder, IMU | ATE khi có sự cố, sai số bám đường | Cơ khí: hệ treo giữ bốn bánh chạm sàn |
| **E. Mô phỏng sát robot thật** cho một trong ba robot | [MuJoCo 04](mujoco/04_sim_to_real_sysid.md) | Robot để lấy log | Sai số giữa mô phỏng và log trên bài chưa dùng để khớp | Dễ khớp đẹp một bài rồi sai ở bài khác |

```mermaid
flowchart TB
    Q1{"Có robot thật trong tay?"}
    Q1 -->|"không"| Q2{"Thích điều phối<br/>hay động học?"}
    Q2 -->|"điều phối"| B["Đề tài B"]
    Q2 -->|"động học"| D["Đề tài D, bản mô phỏng"]
    Q1 -->|"có xe"| Q3{"Có cách đo vị trí thật?"}
    Q3 -->|"có"| A["Đề tài A"]
    Q3 -->|"chưa"| E["Đề tài E"]
    Q1 -->|"có tay máy"| C["Đề tài C"]
```

**Đề cương một trang** cần đủ năm dòng: câu hỏi có thể trả lời bằng số; baseline là gì; số đo và cách lấy; một thay đổi duy nhất cho mỗi thử nghiệm; kết quả nào thì coi là **thất bại**.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Đề cương này thiếu gì? "Áp dụng MPPI cho xe Mecanum để điều hướng mượt hơn trong kho."</summary>

Thiếu cả năm dòng. "Mượt hơn" không đo được, không nói mượt hơn **cái gì**, và đổi hai thứ cùng lúc: bánh xe và bộ bám đường.

Viết lại: "Trên cùng một xe Mecanum mô phỏng, cùng đường hình số 8 ở 0.45 m/s, MPPI có giảm sai lệch RMS so với DWB không? Thất bại nếu chênh lệch nhỏ hơn dao động giữa 10 seed."

</details>

## 8. Mã mục nghĩa là gì {#codes}

**Số bước** cho biết thứ tự học. **Mã mục** chỉ là địa chỉ để các trang dẫn tới nhau, giữ nguyên dù thứ tự học thay đổi.

| Mã | Ở đâu |
|---|---|
| L1 đến L7, C1 đến C11, V1 đến V11 | Linux (Bước 1), dòng lệnh ROS 2 (Bước 2), tự viết node (Bước 3) |
| 01.1 đến 06.8, có số 0 ở đầu | Sáu chương chính: Bước 4 và Bước 9 đến 13 |
| 1.1 đến 4.8, không có số 0 | Chương 1 đến 4 về chiếc xe thật: Bước 5 đến 8 |
| "MuJoCo 02.7" | Trang MuJoCo 02, mục 02.7: Bước 14 đến 17 |
| R1, R2, R3 | Ba repo: Bước 18 đến 20 |
| N1, N2 | Nâng cấp 4WD, Mecanum: Bước 21, 22 |

## 9. Hai khóa Udemy {#udemy}

Cả hai của Edouard Renard:

- [ROS 2 for Beginners Level 2 - TF | URDF | RViz | Gazebo](https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/): tuần 2 đến 4.
- [ROS 2 Nav2 (Navigation 2 Stack), with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/): tuần 5 đến 8.

Bảng ở mục 2 chỉ ghi **chủ đề**, lấy từ phần giới thiệu công khai. Tôi chưa truy cập được danh sách bài giảng nên không ghi số bài. Sách không dùng nội dung của khóa, và học sách không bắt buộc phải mua khóa: tài liệu Nav2 chính thức thay được, chỉ tốn công tự tìm hơn.
