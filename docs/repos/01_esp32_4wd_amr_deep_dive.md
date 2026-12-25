# Repo 1. Xe AMR dùng ESP32 (`esp32-4wd-amr-ros2-humble`)

!!! abstract "Bước 17/21 · Tầng 5: Ba robot thật"
    - **Cần có trước**: trọn tầng 2, thêm costmap ([mục 05.1](../book/05_planning_control.md#costmap)) và micro-ROS ([mục 06.6](../book/06_perception_microros.md#micro-ros)).
    - **Học xong làm được**: chỉ ra lỗi thật trong firmware và cấu hình Nav2, biết sửa cái nào trước.
    - **Nối sang bước sau**: một xe đã rõ. Bước 18 hỏi: bốn mươi xe thì sao?

Tên repo có chữ "4wd", nhưng code mô tả một xe **2 bánh chủ động và 1 bánh mắt trâu**. Mọi kết luận dưới đây lấy theo code. Lỗi đáng sửa trước nhất cũng không nằm ở PID hay Nav2: firmware đổi vận tốc đặt tức thì, bánh trượt, và encoder không thể biết điều đó.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: số liệu truyền động, đảo chiều, độ trễ, trượt bánh lấy từ [`repo_a_drive_lab.py`](../scripts/repo_a_drive_lab.py), 8 test, trong đó có test đối chiếu với C++ gốc và test trên twin MuJoCo dựng từ URDF gốc.
    - **Chỉ đọc code**: firmware FreeRTOS và micro-ROS, launch, YAML, `launch` của `nav2_bringup` nhánh `humble`.
    - **Lời tác giả repo**: xe chạy thật, bản đồ thật. Tôi không có xe để kiểm lại.
    - **Giả định**: hằng số thời gian động cơ 80 ms, ma sát lốp 0.9, mô-men hãm 0.6 N·m. Chưa đo trên xe thật, nên các con số phụ thuộc chúng cho biết **xu hướng và bậc độ lớn**.

```bash
python3 docs/scripts/repo_a_drive_lab.py        # khoảng 25 giây; từng mục: limits reverse latency stamps slip lowspeed mujoco
python3 -m pytest -q docs/scripts/test_repo_a_drive_lab.py docs/scripts/test_bench_metrics.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [Bản kiểm kê, mục 2](../00_audit_inventory.md#a-weak) | Danh sách A-01 đến A-11 | Hệ quả định lượng, cách sửa, thứ tự ưu tiên |
| [Chương 1](../book/01_diff_drive_odometry.md) | Động học vi sai, odometry cung tròn, covariance, hiệu chuẩn | Khi nào giả thiết "không trượt" sai |
| [Chương 2](../book/02_wheel_speed_pid.md) | Ước lượng tốc độ, PID, feedforward, windup | Hành vi khi đảo chiều và khi bão hòa |
| [Chương 3](../book/03_lidar_deskew.md), [Chương 4](../book/04_amcl.md) | Khung LDS-006, khử méo, AMCL với cấu hình repo này | Độ trễ cả chuỗi từ tia laser tới bánh |
| [MuJoCo 01](../mujoco/01_mjcf_modeling_urdf2mjcf.md#robots), [02](../mujoco/02_physics_contacts_solvers.md#presets) | Dựng MJCF từ URDF, chọn tiếp xúc | Chạy chính thuật toán firmware trên twin |

**Ký hiệu chung**: $r=0.055$ m bán kính bánh, $L=0.223$ m khoảng cách hai bánh, $v$ (m/s) và $\omega$ (rad/s) vận tốc thân xe trong `base_footprint`, $\omega_L,\omega_R$ (rad/s) tốc độ bánh, $u\in[-1,1]$ duty, $T=0.02$ s chu kỳ điều khiển, $a=v/L_d$ với $L_d$ (m) là khoảng nhìn trước của pure pursuit.

## R1.1. Kiến trúc hệ thống thực tế {#architecture}

**Tại sao cần.** Muốn biết một lệnh dừng mất bao lâu tới bánh xe, phải biết nó đi qua bao nhiêu tiến trình. Sơ đồ dưới dựng từ launch và firmware, không lấy từ README.

**Hình dung.** Có hai máy tính nối nhau bằng Wi-Fi. ESP32 giữ mọi việc **không được phép chờ mạng**: PID, đếm encoder, failsafe. Laptop giữ mọi việc **nặng**: SLAM, AMCL, Nav2.

```mermaid
flowchart TB
    subgraph LAP["Laptop, ROS 2 Humble"]
      direction TB
      N2["Nav2: controller_server 10 Hz<br/>planner, behavior, BT"] -->|cmd_vel_nav| VS["velocity_smoother<br/>20 Hz"]
      LB["lidar_bridge"] -->|/scan 5 Hz| LOC["slam_toolbox<br/>hoặc AMCL"]
      LB -->|/scan| N2
      LOC -->|"TF map → odom"| N2
      AG["micro_ros_agent<br/>UDP 8888"]
      VS -->|/cmd_vel| AG
      N2 -.->|"behavior_server:<br/>/cmd_vel, không qua smoother"| AG
      AG -->|"/odom, TF odom → base_footprint 30 Hz"| N2
    end
    subgraph ESP["ESP32, FreeRTOS"]
      direction TB
      MT["microros_task<br/>core 1, ưu tiên 5"] <-->|shared_state| CT["control_task 50 Hz<br/>core 1, ưu tiên 10"]
      LT["lidar_task<br/>core 0, ưu tiên 4"]
    end
    AG <-->|"Wi-Fi, XRCE-DDS"| MT
    LT -->|"UDP 8889, 1124 byte/vòng"| LB
    CT -->|PWM 20 kHz| DRV["L298N → 2 động cơ"]
    ENC["2 encoder, chỉ dùng 1 kênh"] -->|ngắt GPIO| CT
    LDS["LDS-006"] -->|UART 115200| LT
```

Ba nhánh khởi động dùng chung phần phần cứng `bringup.launch.py`:

| Launch | Thêm gì | Ai phát `map → odom` |
|---|---|---|
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam.launch.py:71` | `async_slam_toolbox_node` | slam_toolbox |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam.launch.py:86` | `localization_slam_toolbox_node` | slam_toolbox |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/navigation.launch.py` | `nav2_bringup` với `use_composition False` | AMCL |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/explore.launch.py:53` | node `auto_explore` | tùy nhánh đã chạy |
| `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/slam_handheld.launch.py:88` | TF tĩnh `odom → base_footprint`, không cần xe | slam_toolbox |

Cây TF, lấy từ URDF và firmware:

```mermaid
flowchart LR
    map -->|"slam_toolbox / AMCL"| odom
    odom -->|"ESP32, 30 Hz"| bf["base_footprint"]
    bf -->|"tĩnh, z = 0.055"| bl["base_link"]
    bl -->|"/joint_states"| wh["left_wheel_link<br/>right_wheel_link"]
    bl -->|tĩnh| ls["laser_frame"]
    bl -->|"tĩnh, khớp fixed"| cw["caster_wheel_link"]
```

**Chỗ README lệch code.** README ghi khoảng cách bánh 200 mm (`_references/esp32-4wd-amr-ros2-humble/README.md:77`), firmware dùng 0.223 m (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:4`). Sai 10 % ở $L$ là sai 10 % ở mọi góc quay odometry, tức 36° mỗi vòng. Firmware tự gọi mình là "ESP32 2WD AMR" (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/main.cpp:111`), URDF tên `amr_3wd` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:2`).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao PID nằm ở ESP32 chứ không ở laptop?</summary>

Vòng tốc độ có hằng số thời gian 80 ms. Wi-Fi có thể trễ hàng chục ms và đổi liên tục, đủ làm vòng kín mất ổn định.
</details>

<details markdown="1">
<summary markdown="span">Rút dây mạng giữa chừng, thành phần nào dừng xe, sau bao lâu?</summary>

`control_task`: `FAILSAFE_TIMEOUT_MS` 500 ms (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:37`) tính từ lần cuối có dữ liệu micro-ROS, và `CMD_VEL_TIMEOUT_MS` 500 ms (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:38`) tính từ lệnh cuối. Cả hai đều chạy trong ESP32 nên không cần mạng.
</details>

## R1.2. Giải phẫu thuật toán từng module {#modules}

Bảng tổng hợp trước, chi tiết sau. Cột "sai số" so code với lý thuyết chuẩn đã chứng minh ở các chương.

| Module | File | Code làm gì | Sai số so với lý thuyết |
|---|---|---|---|
| IK, FK vi sai | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:7-20` | công thức đúng của [mục 1.2](../book/01_diff_drive_odometry.md) | 0, với giả thiết bánh không trượt |
| Odometry | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:49-64` | cung tròn chính xác, điểm giữa khi $\lvert\Delta\theta\rvert<10^{-6}$, kiểu `double` | bậc $10^{-15}$ m mỗi bước |
| Tốc độ bánh | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:102-109` | $\Delta n/\Delta t$ rồi EMA 0.5 | gợn 0.14 rad/s, trễ 30 ms |
| Chiều quay | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:236-238` | lấy theo dấu của lệnh | sai 9 mm mỗi lần đảo chiều 0.4 m/s |
| Giới hạn tốc độ | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:22-33` | thu nhỏ cùng hệ số | đúng, nhưng ngưỡng đặt sai nên không bao giờ chạy |
| PID và feedforward | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_pid.cpp:32-64`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_open_loop.h:14-29` | chống windup trước khi cộng feedforward | xem [mục 2.5](../book/02_wheel_speed_pid.md#windup) |
| Gia tốc | không có | lệnh vào thẳng vòng PID | bánh trượt khi tăng tốc và đảo chiều |
| Trượt, IMU, EKF | không có | chân GPIO 21, 22 để dành cho IMU | không phát hiện được trượt |

### R1.2.1. Động học và giới hạn tốc độ {#limits}

**Tại sao cần.** Khi yêu cầu vượt khả năng động cơ, xe vẫn phải đi đúng **cung đường** đã định, chỉ chậm hơn. Muốn vậy hai bánh phải được giảm cùng một tỉ lệ.

**Giải phẫu.** Code đổi $(v,\omega)$ ra tốc độ bánh rồi thu nhỏ:

$$
\omega_{L,R}=\frac{v\mp\omega L/2}{r},\qquad k=\min\Bigl(1,\frac{\omega_{\max}}{\max(\lvert\omega_L\rvert,\lvert\omega_R\rvert)}\Bigr),\qquad (\omega_L,\omega_R)\leftarrow k\,(\omega_L,\omega_R)
$$

FK là tuyến tính nên $(v,\omega)\to(kv,k\omega)$, bán kính cong $R=v/\omega$ giữ nguyên. Thuật toán đúng. Lỗi nằm ở hằng số: $\omega_{\max}=15$ rad/s (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:22`), trong khi mô hình feedforward của chính repo nói duty 1 chỉ cho 10 rad/s (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:18`). Yêu cầu lớn nhất mà code cho phép, $v=0.40$ và $\omega=3.0$, cần

$$
\omega_R=\frac{0.40+3.0\cdot0.1115}{0.055}=13.35\ \text{rad/s}<15
$$

Nên $k$ luôn bằng 1. Động cơ tự bão hòa, mỗi bánh một kiểu, và cung đường đổi.

**Ví dụ số** (đã chạy):

| Lệnh $(v,\omega)$ | $\omega_L,\omega_R$ cần | Xe thật đi (mỗi bánh kẹt ở 10) | Nếu đặt $\omega_{\max}=10$ |
|---|---|---|---|
| (0.40, 1.0) | 5.25, 9.30 | $R=0.400$ m | $R=0.400$ m |
| (0.40, 2.0) | 3.22, 11.33 | $v=0.363$, $R=$ **0.217 m** | $v=0.353$, $R=0.200$ m |
| (0.40, 3.0) | 1.19, 13.35 | $v=0.308$, $R=$ **0.142 m** | $v=0.300$, $R=0.133$ m |

Ở $v=0.40$, không bão hòa khi $\lvert\omega\rvert\le(10r-0.40)/(L/2)=1.345$ rad/s. Nav2 của repo chỉ dùng 0.20 đến 0.30 m/s và 0.4 rad/s nên không chạm ngưỡng. Lỗi chỉ lộ khi lái tay.

```python title="docs/scripts/repo_a_drive_lab.py"
--8<-- "docs/scripts/repo_a_drive_lab.py:limits"
```

!!! warning "Bẫy"
    Con số 10 rad/s cũng là giả định của file cấu hình, chưa đo. Pin yếu thì động cơ còn chậm hơn. Đo bằng cách cho duty 1 khi kê bánh lên, đọc `/joint_states`, rồi đặt $\omega_{\max}$ bằng khoảng 85 % giá trị đo được khi xe chạm sàn.

### R1.2.2. Encoder một kênh và lỗi đảo chiều {#single-channel}

**Tại sao cần.** Cả hai encoder chạy một kênh (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:14-15`). Một kênh chỉ cho biết **bao nhiêu** cạnh, không cho biết **chiều nào**. Code phải đoán chiều.

**Hình dung.** Bạn nhắm mắt đếm bước chân của người khác và tin rằng họ đi theo hướng bạn vừa bảo. Khi bạn đổi lệnh, họ còn trượt thêm vài bước theo hướng cũ, và bạn đếm nhầm dấu mấy bước đó.

**Giải phẫu.** Với $n_k$ là số cạnh trong chu kỳ $k$ và $s_k=\operatorname{sign}$ của lệnh, code tính $\Delta\hat\varphi_k=s_{k-1}\,n_k\,q$, $q=2\pi/400$ rad. Quãng đường thật là $\Delta\varphi_k=\operatorname{sign}(\dot\varphi)\,n_k\,q$. Khi lệnh đổi dấu lúc bánh còn quay, sai lệch tích lũy là **hai lần** quãng trượt tới:

$$
e=2r\int_0^{t_0}\lvert\dot\varphi(t)\rvert\,dt
$$

với $t_0$ là lúc bánh dừng. Ở đây quãng trượt tới là khoảng 4.6 mm nên $e\approx9$ mm.

**Ví dụ số** (đã chạy, động cơ mô phỏng 80 ms):

| Tình huống | Sai số odometry |
|---|---|
| 0.40 → −0.40 m/s, code hiện tại | **−9.2 mm** |
| 0.20 → −0.20 m/s, code hiện tại | −1.7 mm |
| 0.40 → dừng 1 s → −0.40 | −0.6 mm (cỡ một cạnh encoder, 0.86 mm) |
| 0.40 → −0.40, đọc đủ 2 kênh | −0.5 mm |

Chín mm mỗi lần đảo chiều là nhỏ. Hậu quả nặng hơn là hai chuyện encoder một kênh **không thể thấy**:

1. **Đấu ngược dây động cơ.** Lệnh dương, bánh quay lùi, encoder vẫn đếm dương. PID hài lòng, odometry báo đang tiến, xe thật đang lùi. Bộ phát hiện "quay ngược" ở `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:207` cần `duty * vel < 0`, mà dấu của `vel` chính là dấu của lệnh, nên nhánh này không bao giờ giữ được 300 ms.
2. **Xe bị đẩy tay hoặc trôi dốc.** Cạnh vẫn đếm, dấu theo lệnh cuối.

```python title="docs/scripts/repo_a_drive_lab.py"
--8<-- "docs/scripts/repo_a_drive_lab.py:encoder"
```

### R1.2.3. Vòng tốc độ, và thứ còn thiếu: giới hạn gia tốc {#ramp}

**Tại sao cần.** PID, feedforward và windup đã mổ xẻ ở [chương 2](../book/02_wheel_speed_pid.md#windup): bánh kẹt 0.8 s gây chạy lố 73 mm, sửa xong còn 27 mm. Phần chưa ai nói tới là **không có bước giới hạn gia tốc** giữa `/cmd_vel` và PID (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:154-162`).

**Hình dung.** Bánh xe truyền lực xuống sàn qua ma sát. Đạp ga quá mạnh trên sàn trơn, bánh quay nhưng xe không theo kịp. Encoder gắn ở bánh nên nó tin là xe đã đi.

**Giải phẫu.** Lực kéo tối đa là $\mu N_d$, với $N_d$ là tải đè lên hai bánh chủ động. Trọng tâm cách trục bánh $x_c$, bánh mắt trâu cách trục $x_k=0.18$ m, cân bằng mô-men quanh bánh mắt trâu cho

$$
N_d=mg\Bigl(1-\frac{x_c}{x_k}\Bigr),\qquad a_{\text{slip}}=\frac{\mu N_d}{m}=\mu g\Bigl(1-\frac{x_c}{x_k}\Bigr)
$$

Từ URDF: $m=1.23$ kg, $x_c=91$ mm. Hai bánh chủ động chỉ mang **6.0 N trên tổng 12.1 N**. Với $\mu=0.9$, $a_{\text{slip}}=0.9\cdot9.81\cdot(1-91/180)\approx4.3$ m/s². Động cơ giả định đẩy được 14 N, tức 11 m/s². Bánh trượt trước khi xe kịp tăng tốc.

**Ví dụ số** (đã chạy: chính thuật toán `control_task` trên twin MuJoCo dựng từ URDF gốc):

| Lệnh | Xe thật đi | Odometry báo | Sai số |
|---|---|---|---|
| 0 → 0.40 m/s trong 2 s | 0.831 m | 0.815 m | 16 mm |
| 0.40 → −0.40 m/s | +0.051 m | −0.017 m | **68 mm** |
| như trên, đọc đủ 2 kênh | +0.046 m | −0.017 m | 63 mm |
| như trên, thêm giới hạn 0.8 m/s² | 0.200 m | 0.200 m | **dưới 1 mm** |

Hàng thứ ba cho thấy thay encoder tốt hơn gần như không giúp gì: lỗi nằm ở mặt tiếp xúc, không ở cảm biến. Hàng cuối cho thấy một dòng code giới hạn gia tốc xóa được gần hết. `velocity_smoother` của Nav2 đã có giới hạn 0.8 m/s² (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:317`), nhưng nó chỉ che luồng `controller_server`. Lái tay và `behavior_server` đi thẳng vào `/cmd_vel`.

!!! warning "Vì sao có luồng đi tắt"
    Trong `navigation_launch.py` của `nav2_bringup` nhánh `humble`, `controller_server` được đổi tên `cmd_vel → cmd_vel_nav` để qua smoother, còn `behavior_server` chỉ nhận remap của TF. Hành vi Spin và BackUp vì vậy phát thẳng `/cmd_vel`. Với `min_rotational_vel` bằng `max_rotational_vel` bằng 0.4 rad/s (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:294-295`), Spin luôn là một bước nhảy 0 → 0.4 rad/s.

### R1.2.4. Trạng thái an toàn {#failsafe}

Máy trạng thái ở `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:128-152`:

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Failsafe
    Failsafe --> Idle: link còn sống và có cmd_vel MỚI
    Idle --> Running: lệnh khác 0
    Running --> Idle: lệnh 0 và cả hai bánh dưới 0.3 rad/s
    Idle --> Failsafe: mất link quá 500 ms
    Running --> Failsafe: mất link quá 500 ms
    Running --> Fault: duty từ 0.9 và bánh dưới 0.5 rad/s trong 1 s
    Fault --> Idle: nhận lệnh 0 mới
```

Hai chi tiết làm tốt, nên giữ khi viết lại:

- Rời `Failsafe` cần **lệnh mới** (`cmd.seq != failsafe_cmd_seq`), nên lệnh cũ còn trong bộ nhớ không làm xe tự lao đi khi mạng có lại.
- Rời `Fault` cần người vận hành gửi lệnh 0, không tự thử lại.

**Ví dụ số: bánh kẹt bao lâu thì ngắt?** Bộ phát hiện chỉ đếm khi duty đã tới 0.9. Ở 0.20 m/s ($\omega=3.64$ rad/s), feedforward 0.586 cộng P 0.182 cho 0.768, tích phân cần thêm 0.132 với tốc độ $0.6\cdot3.64=2.18$ mỗi giây, tức 60 ms. Ngắt sau khoảng 1.06 s. Ở 0.05 m/s, tích phân cần 0.445 với tốc độ 0.545 mỗi giây, tức 0.82 s. Ngắt sau khoảng 1.8 s. Chạy càng chậm, phát hiện kẹt càng muộn, và trong thời gian đó L298N chịu dòng hãm.

### R1.2.5. LiDAR, gói UDP và đồng hồ {#lidar-time}

Giải mã khung 22 byte của LDS-006 đã có ở [mục 3.2](../book/03_lidar_deskew.md#framing). Ở đây chỉ nói đường đi của **dấu thời gian**.

- `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/lidar_task.cpp:64-100`: khi sang vòng mới, gói vòng cũ kèm thời điểm **bắt đầu** vòng đó, đổi sang giờ ROS nếu đã đồng bộ. Một vòng là một gói 1124 byte, dưới giới hạn 1472 byte của một khung Ethernet, nên không bị chia mảnh.
- `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:27-47`: nếu ESP32 đã đồng bộ và lệch dưới 1 s thì dùng giờ của ESP32, ngược lại dùng giờ nhận gói. Hai cách này lệch nhau **một vòng quét**, xem A-11.
- `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:64`: `time_increment = 0.0`. Người nhận bị báo sai rằng cả vòng quét chụp cùng lúc. Hệ quả và cách khử méo ở [mục 3.5](../book/03_lidar_deskew.md#deskew).
- `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:221-229`: mỗi 10 s đồng bộ lại và **gán thẳng** độ lệch mới.

Đồng bộ kiểu NTP cho độ lệch $\hat o=o+\tfrac12(d_1-d_2)$ với $d_1,d_2$ (s) là trễ chiều đi và chiều về (dẫn ở [mục 06.7](../book/06_perception_microros.md#timing)). Trôi thạch anh trong 10 s chỉ khoảng 0.4 ms ở 40 ppm, còn bất đối xứng Wi-Fi có thể vài ms. Nên nguồn nhảy chủ yếu là **bản thân phép đồng bộ**, và nếu độ lệch mới nhỏ hơn cũ thì dấu thời gian có thể lùi lại.

### R1.2.6. Hợp nhất cảm biến: thực tế chỉ có LiDAR và encoder {#fusion}

Đề bài hỏi về hợp nhất IMU và LiDAR. Code trả lời: **không có IMU, không có `robot_localization`, không có EKF**. Phép hợp nhất duy nhất là:

$$
{}^{map}\mathbf T_{base}={}^{map}\mathbf T_{odom}\cdot{}^{odom}\mathbf T_{base}
$$

Vế phải thứ hai là encoder thuần. Vế thứ nhất do AMCL ([mục 4.6](../book/04_amcl.md)) hoặc slam_toolbox sửa bằng so khớp scan. Covariance trong `/odom` là hằng số (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:57-61`), và không node nào trong repo đọc nó.

Hệ quả quan trọng: khi bánh trượt làm góc lệch, thứ duy nhất cứu được là so khớp scan. slam_toolbox tìm trong cửa sổ ±0.25 m và ±0.349 rad quanh dự đoán của odometry (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:46`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:58`). Trượt làm góc lệch **quá 20° giữa hai lần so khớp** là ra khỏi cửa sổ. Một bánh quay trơn 0.3 m/s trong 0.5 s tạo góc sai $0.15/0.223=0.67$ rad $=38.5°$, gần gấp đôi cửa sổ.

### R1.2.7. Nav2 và khám phá {#nav2}

- **NavFn, Dijkstra** (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:252-261`): coi xe là một điểm, chỉ cấm ô có tâm cách vật cản dưới bán kính nội tiếp. Footprint chữ nhật lệch về trước, từ $x=-0.065$ đến $0.245$ m, nên bán kính nội tiếp chỉ $0.065+0.01=0.075$ m trong khi nửa bề rộng xe là 0.12 m.
- **Regulated Pure Pursuit** (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:138-164`): dẫn xuất ở [mục 05.5](../book/05_planning_control.md#tracking). $L_d=\operatorname{clamp}(1.5v,\,0.25,\,0.7)$ m.
- **`auto_explore`** (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:112-131`): chọn cụm biên có điểm số nhỏ nhất

$$
J=d_{\text{euclid}}-0.02\,n_{\text{cell}}
$$

$d_{\text{euclid}}$ (m) là đường chim bay, không phải đường đi được, $n_{\text{cell}}$ là số ô của cụm. Cụm ngay sau tường mỏng luôn thắng, dù phải vòng cả căn phòng để tới.

**Ví dụ số: khe hẹp.** Xe rộng 0.26 m kể cả lề. NavFn chấp nhận mọi khe rộng hơn $2\cdot0.075=0.15$ m. Quay tại chỗ quanh trục bánh cần đường kính $2\cdot0.286=0.57$ m. Khe từ 0.15 đến 0.26 m: planner bảo đi, controller phát hiện va chạm rồi dừng, BT gọi phục hồi, lặp lại. Đây là cơ chế của A-06.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Trong thí nghiệm đảo chiều trên twin, vì sao đọc đủ 2 kênh chỉ giảm sai số từ 68 xuống 63 mm?</summary>

Phần lớn sai số do bánh **trượt trên sàn** khi mô-men đảo chiều vượt ma sát. Encoder hai kênh đo đúng góc bánh, nhưng góc bánh không còn bằng quãng đường.
</details>

<details markdown="1">
<summary markdown="span">`velocity_smoother` có bảo vệ xe khi hành vi Spin chạy không?</summary>

Không. `behavior_server` phát thẳng `/cmd_vel`.
</details>

<details markdown="1">
<summary markdown="span">Chuyển trọng tâm lại gần trục bánh thì $a_{\text{slip}}$ tăng hay giảm?</summary>

Tăng: $x_c$ nhỏ đi thì $1-x_c/x_k$ lớn lên, tải dồn về bánh chủ động. Đặt pin ngay trên trục bánh là cách miễn phí để giảm trượt.
</details>

## R1.3. Hệ tọa độ, QoS, tần số và đồng bộ thời gian {#frames-time}

**Tại sao cần.** Xe chạy 0.2 m/s thì 0.5 s trễ là 10 cm. Phải biết trễ nằm ở đâu trước khi chỉnh bất cứ hệ số nào.

### R1.3.1. REP-103 và REP-105

| Quy ước | Kiểm tra | Kết quả |
|---|---|---|
| REP-103: $x$ tới, $y$ trái, $z$ lên | bánh trái ở $y=+L/2$ (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:259`) | đúng |
| $\omega>0$ là quay trái | $\omega_R-\omega_L=\omega L/r$ | đúng |
| REP-105: `map → odom → base` | hai nguồn khác nhau, không trùng cha | đúng |
| `odom` liên tục | reset về 0 khi ESP32 khởi động lại | **vi phạm** |
| Đơn vị SI, góc rad | mọi topic | đúng |
| REP-117: không có tiếng vọng là `+inf` | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:50-71` | đúng |

ESP32 khởi động lại thì `Odometry2D` bắt đầu từ 0, còn AMCL và slam_toolbox vẫn giữ `map → odom` cũ. Xe trong bản đồ nhảy về đúng nơi `odom` có gốc. Nếu xe đã đi 5 m thì cú nhảy là 5 m, vượt mọi cửa sổ so khớp.

### R1.3.2. QoS thực tế

| Topic | Bên phát | Bên nhận | Tương thích |
|---|---|---|---|
| `/cmd_vel` | rclcpp, reliable | ESP32 best effort (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:198`) | có; mất gói thì chờ lệnh kế tiếp, đúng cho lệnh vận tốc |
| `/odom` | ESP32 reliable (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:180`) | Nav2 | có |
| `/tf` | ESP32 reliable (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:192`) | `TransformListener` reliable | có; best effort ở đây sẽ làm TF im lặng |
| `/joint_states` | ESP32 best effort (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:185`) | robot_state_publisher | có |
| `/scan` | bridge reliable, depth 5 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:91-96`) | slam_toolbox, AMCL, costmap | có |

Giá của `reliable` trên micro-ROS: lệnh publish **chờ xác nhận**, tối đa 30 ms mỗi lần (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:36`). Hai topic reliable là tối đa 60 ms, dài hơn chu kỳ phát 33 ms. Khi Wi-Fi nghẽn, `microros_task` đứng ở đó và `cmd_vel` chỉ được xử lý ở lần `spin_some` kế tiếp. `control_task` có ưu tiên cao hơn nên PID không bị ảnh hưởng.

### R1.3.3. Nhịp phát 30 Hz lấy mẫu từ 50 Hz

`publishState` gửi mẫu mới nhất của vòng 50 Hz theo nhịp 30 Hz. Đếm trong 10 s: khoảng cách giữa hai dấu thời gian là **20 ms (100 lần) hoặc 40 ms (199 lần)**, không bao giờ là 33 ms. Dấu thời gian đúng. Ai lấy hiệu vị trí chia cho 1/30 s sẽ thấy vận tốc sai từ −40 % đến +20 %. Hãy chia cho hiệu của `header.stamp`, hoặc dùng `twist`.

### R1.3.4. Chuỗi trễ

Mỗi tác vụ chạy tự do với chu kỳ $T_i$ chỉ thấy dữ liệu mới ở lần chạy kế, nên thêm trung bình $T_i/2$, tệ nhất $T_i$.

| Khâu | Chu kỳ | Trễ trung bình |
|---|---|---|
| RPP trong `controller_server` | 100 ms (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:118`) | 50 ms |
| `velocity_smoother` | 50 ms (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:312`) | 25 ms |
| Wi-Fi và agent | giả định 6 ms | 6 ms |
| `microros_task`, `spin_some` tối đa 20 ms | 20 ms | 10 ms |
| `control_task` | 20 ms | 10 ms |
| **Tổng tới PWM** (mô phỏng 4000 lần) | | **100 ms, 95 % dưới 155 ms** |
| EMA tốc độ | | 20 ms |
| Động cơ | $\tau$ giả định 80 ms | 80 ms |

Từ **vật cản mới xuất hiện** tới bánh xe còn thêm hai khâu: chờ tia quét tới và chờ hết vòng (LiDAR 5 Hz), rồi local costmap 5 Hz (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:170`). Tổng trung bình **405 ms, 95 % dưới 577 ms**, tức xe đi thêm 115 mm ở 0.20 m/s trước khi bắt đầu phanh.

**Trễ này có làm bám đường mất ổn định không?** Tuyến tính hóa pure pursuit quanh đường thẳng: $\kappa=2y/L_d^2$, nên

$$
\ddot y=-\frac{2v}{L_d}\dot y-\frac{2v^2}{L_d^2}y,\qquad G(s)=\frac{2as+2a^2}{s^2},\quad a=\frac{v}{L_d}
$$

Đặt $\lvert G(j\omega_c)\rvert=1$: $4a^2\omega_c^2+4a^4=\omega_c^4$, suy ra $\omega_c=a\sqrt{2+\sqrt8}=2.197a$. Dự trữ pha $\phi_m=\arctan(\omega_c/a)=65.5°$, dự trữ trễ $\phi_m/\omega_c$. Khi $L_d=1.5v$ thì $a=0.667$ s⁻¹ với mọi $v$, $\omega_c=1.46$ rad/s và dự trữ trễ DM (delay margin) là

$$
\text{DM}=\frac{\phi_m}{\omega_c}=\frac{1.143}{1.465}=0.78\ \text{s}
$$

Trễ 0.2 s chỉ ăn 17° pha. **Kết luận**: tăng `controller_frequency` không cải thiện bám đường ở cấu hình này. Trễ chỉ đáng ngại ở phần tránh vật cản.

```python title="docs/scripts/repo_a_drive_lab.py"
--8<-- "docs/scripts/repo_a_drive_lab.py:pursuit"
```

!!! warning "Bẫy"
    Hai chu kỳ trễ trung bình không cộng thành "một chu kỳ". Mỗi tác vụ có pha riêng, phân bố tổng trải từ gần 0 tới tổng các chu kỳ. Báo cáo trễ phải nêu trung bình **và** phân vị 95 %.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao `/tf` từ ESP32 phải là reliable?</summary>

`tf2_ros::TransformListener` đăng ký reliable. Bên phát best effort không khớp, kết nối không thành, và TF không tới mà chỉ có một cảnh báo QoS.
</details>

<details markdown="1">
<summary markdown="span">Giảm `lookahead_time` từ 1.5 xuống 0.5 s thì dự trữ trễ còn bao nhiêu?</summary>

$a=2$ s⁻¹, $\omega_c=4.39$ rad/s, dự trữ $1.143/4.39=0.26$ s. Trễ 0.2 s cộng động cơ 0.08 s là vượt.
</details>

## R1.4. Lỗi tiềm ẩn, nút thắt và trường hợp biên {#faults}

Xếp theo mức ưu tiên sửa. "Đo" ghi cách biết lỗi đang xảy ra trên xe thật.

| # | Lỗi | Vị trí | Hậu quả | Đo |
|---|---|---|---|---|
| 1 | Không giới hạn gia tốc trong firmware | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:154-162` | trượt bánh, odometry sai tới 68 mm một lần đảo chiều [đã chạy trên twin] | đảo chiều 10 lần trên sàn, đo thước |
| 2 | Encoder một kênh, dấu theo lệnh | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:14-15` | đấu ngược dây không bị phát hiện, xe bị đẩy tính sai dấu | xoay bánh bằng tay, xem `/joint_states` |
| 3 | `behavior_server` đi vòng qua smoother | launch của `nav2_bringup` | bước nhảy 0.4 rad/s | `ros2 topic info -v /cmd_vel` thấy 2 publisher |
| 4 | Ngưỡng bánh 15 rad/s cao hơn khả năng động cơ | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:22` | cung đường phình 6 đến 9 % khi lái tay | [mục R1.2.1](#limits) |
| 5 | Windup trước feedforward | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:189,191` | chạy lố 73 mm sau khi kẹt | [mục 2.5](../book/02_wheel_speed_pid.md#windup) |
| 6 | Reset odometry khi ESP32 khởi động lại | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:43-47` | TF nhảy, mất định vị | so `/odom` với 0 khi `seq` về đầu |
| 7 | Lạm phát costmap 0.13 m, bán kính ngoại tiếp 0.286 m | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:199`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:236` | đường đi quá sát, kẹt ở khe 0.15 đến 0.26 m | đếm lần gọi recovery |
| 8 | Độ lệch giờ gán thẳng, có thể lùi | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/shared_state.cpp:118-123` | cảnh báo `TF_OLD_DATA`, mất một transform | đếm `backwards` bằng `bench_metrics.py jitter` |
| 9 | Hai publish reliable, chờ tối đa 60 ms | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:36` | nhịp `/odom` tụt, lệnh trễ thêm | jitter của `/odom` khi Wi-Fi bận |
| 10 | Bridge không bỏ gói UDP tới muộn hoặc lặp | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:152-183` | scan cũ phát sau scan mới | stamp `/scan` lùi |
| 11 | `finish()` gọi `subprocess` chặn trong callback | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:309` | node đứng trong lúc lưu bản đồ | nhịp timer |
| 12 | UDP không xác thực | A-09 | máy lạ trong mạng gửi scan giả hoặc lái xe | đặt `allowed_source_ip`, tách mạng |

**Những thứ đã kiểm tra và không phải lỗi:**

- **Trôi số**: odometry dùng `double`. Bộ đếm `int32` tràn sau $2^{31}/926\approx27$ ngày ở 0.40 m/s, và `tickDelta` trừ kiểu không dấu nên vẫn đúng khi tràn.
- **Race condition**: mọi biến chung nằm trong `portENTER_CRITICAL` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/shared_state.cpp`), sao chép cả struct một lần, không đọc nửa vời.
- **Bộ nhớ**: các entity micro-ROS cấp phát một lần mỗi phiên và hủy đủ khi mất agent (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:146-160`).
- **Tổng `z_*` của AMCL bằng 1.10**: mô hình `likelihood_field` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:19`) chỉ dùng `z_hit` và `z_rand`. Bộ lọc chuẩn hóa trọng số nên không có tác dụng phụ.
- **Singularity**: vi sai không có cấu hình kỳ dị. RPP cũng không vì $L_d\ge0.25$ m.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Xe chạy thẳng 1 m rồi quay về, lặp 10 lần. Bản đồ cuối bị nhòe theo phương chạy. Ba nghi phạm ở bảng trên là gì, và một thí nghiệm tách chúng ra?</summary>

Trượt khi đảo chiều (1), dấu encoder (2), windup (5). Chạy lại với giới hạn gia tốc 0.2 m/s²: nếu hết nhòe là (1) hoặc (2). Thêm dừng 1 s trước khi đảo chiều: (2) biến mất hoàn toàn còn (1) giảm một phần. Nếu cả hai không đổi, xem duty có chạm 1 không để kết luận (5).
</details>

## R1.5. Lộ trình nâng cấp 3 cấp độ {#roadmap}

**Tại sao chia cấp.** V1 là những sửa đổi trong một buổi, không thêm phần cứng. V2 cần cảm biến hoặc thuật toán mới. Mọi mục dưới đây là `[Đề xuất mới - chưa có trong repo gốc]`.

| Mảng | Baseline hiện tại | V1, sửa nhanh | V2, chuyên sâu |
|---|---|---|---|
| Lệnh | nhảy bậc | giới hạn gia tốc 0.8 m/s², 2.0 rad/s² | S-curve và giới hạn theo tải bánh |
| Chiều quay | theo lệnh | bật lại kênh B: `ENCODER_*_SINGLE_CHANNEL 0` | thêm ước lượng tốc độ theo thời gian cạnh |
| Bão hòa | 15 rad/s | 85 % tốc độ đo được | bù theo điện áp pin |
| PID | windup trước feedforward | cách sửa ở [mục 2.5](../book/02_wheel_speed_pid.md#windup) | điều khiển chéo hai bánh |
| Odometry | encoder | hiệu chuẩn UMBmark ([mục 1.5](../book/01_diff_drive_odometry.md#calibration)) | EKF encoder và gyro, cổng Mahalanobis |
| LiDAR | `time_increment = 0` | điền `scan_time / 360` | khử méo theo odometry trước khi phát |
| Costmap | lạm phát 0.13 m | 0.30 m, `cost_scaling_factor` 4 | planner SE(2) kiểm tra footprint |
| Đồng hồ | gán thẳng | trượt dần, không bao giờ lùi | mô hình lệch và trôi ([`ClockModel`](../book/06_perception_microros.md#timing)) |

### R1.5.1. V1, giới hạn gia tốc

**Toán thay đổi.** Thêm một bước giữa lệnh và IK:

$$
v_k=v_{k-1}+\operatorname{clamp}(v^{cmd}-v_{k-1},\,-a_{\max}T,\,a_{\max}T)
$$

và tương tự cho $\omega$. Chọn $a_{\max}$ dưới $a_{\text{slip}}$ với biên rộng: $0.8\ll4.3$ m/s².

```cpp title="docs/scripts/amr_slew.h, đặt vào lib/amr_core/src/"
--8<-- "docs/scripts/amr_slew.h:slew"
```

```diff title="firmware_esp32/src/control_task.cpp"
       const float v = clampf(cmd.linear, -MAX_LINEAR_VEL_MPS, MAX_LINEAR_VEL_MPS);
       const float w = clampf(cmd.angular, -MAX_ANGULAR_VEL_RAD_S, MAX_ANGULAR_VEL_RAD_S);
-      target = amr::limitWheelSpeeds(kin.toWheelSpeeds(v, w), MAX_WHEEL_SPEED_RAD_S);
+      ramp_v = amr::slew(ramp_v, v, MAX_LINEAR_ACC, dt);
+      ramp_w = amr::slew(ramp_w, w, MAX_ANGULAR_ACC, dt);
+      target = amr::limitWheelSpeeds(kin.toWheelSpeeds(ramp_v, ramp_w), MAX_WHEEL_SPEED_RAD_S);
```

Hàm `slew` đã biên dịch và test bằng g++. Phần diff **chưa** nạp vào ESP32. Nhớ đặt `ramp_v = ramp_w = 0` khi vào `Failsafe` hoặc `Fault`, và dùng giới hạn giảm tốc lớn hơn cho lệnh dừng khẩn.

**Lợi ích kỳ vọng**: 68 → dưới 1 mm cho đảo chiều 0.4 m/s trên twin. **Cái giá**: quãng phanh $v^2/(2a)=0.1$ m từ 0.4 m/s. **Chi phí**: 4 phép tính mỗi chu kỳ.

### R1.5.2. V1, lạm phát costmap

Chi phí ở khoảng cách $d$ là $252\,e^{-\beta(d-r_{in})}$ với $r_{in}=0.075$ m. Cấu hình hiện tại, $\beta=10$ và cắt ở 0.13 m, cho chi phí 145 ngay trước khi rơi về 0: planner thấy một vách đứng rồi mặt phẳng, nên đi sát vách. Với bán kính 0.30 m và $\beta=4$, chi phí ở 0.30 m là 102 và dốc đều, planner tự tìm giữa hành lang.

```yaml title="ros2_ws/src/amr_bringup/config/nav2_params.yaml"
# [Đề xuất mới - chưa có trong repo gốc] cả local_costmap và global_costmap
inflation_layer:
  plugin: "nav2_costmap_2d::InflationLayer"
  inflation_radius: 0.30        # >= bán kính ngoại tiếp 0.286 m, để kiểm tra footprint bắt đúng chỗ
  cost_scaling_factor: 4.0
```

Đổi `inflation_cost_scaling_factor` của RPP theo cùng giá trị. Khe hẹp dưới 0.57 m vẫn đi được nhưng đắt hơn.

### R1.5.3. V2, EKF encoder và gyro có cổng chống trượt

**Toán thay đổi.** Trạng thái $\mathbf x=[x,y,\theta,v,\omega,b,s]$, với $b$ là bias gyro và $s$ là sai số tỉ lệ của $L$. Dẫn xuất và code có ở [mục 03.3](../book/03_estimation_localization.md#ekf), không viết lại. Điểm mới ở đây là bước quyết định tin encoder hay không:

$$
\text{NIS}=\boldsymbol\nu^\top\mathbf S^{-1}\boldsymbol\nu\ \gtrless\ \chi^2_{2,\,0.999}=13.8
$$

**Ví dụ số** (đã chạy, 3 vòng vuông 1.2 m, một bánh quay trơn 0.5 s, $L$ sai 2.7 %, trung bình 6 seed):

| Cấu hình | ATE RMSE | Sai số cuối | Góc cuối |
|---|---|---|---|
| Encoder thuần (baseline) | 693 mm | 1101 mm | 64.5° |
| EKF, không cổng | 57 mm | 55 mm | 3.5° |
| EKF, có cổng | **20 mm** | 36 mm | 1.9° |

**Phần cứng**: một IMU 6 trục trên GPIO 21, 22, chân mà repo đã để dành (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/README.md:62`). **File cần sửa**: thêm driver và publisher `/imu/data` ở firmware, đặt `PUBLISH_ODOM_TF 0` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:55`) để nhường TF cho EKF. **Chi phí**: ma trận 7×7, cỡ vài nghìn phép nhân mỗi bước, 50 Hz. Không đáng kể trên laptop. Chạy trên ESP32 thì dùng `float` và tránh dùng chung core với Wi-Fi.

!!! warning "Bẫy khi lên V2 trước V1"
    EKF không sửa được trượt **thẳng**: gyro chỉ thấy quay. Trong thí nghiệm 0.40 → −0.40 m/s, hai bánh trượt như nhau, gyro đọc 0, encoder và gyro đồng thuận với nhau và cùng sai 68 mm. Làm giới hạn gia tốc trước.

### R1.5.4. Nếu thật sự muốn 4 bánh chủ động

Đổi sang 4WD skid-steer là **một robot khác**: hệ số trượt $\chi$ thay cho $L$, dòng động cơ khi quay tại chỗ tăng nhiều lần. Mô hình ở [mục 02.8](../book/02_kinematics_dynamics.md#bases) và [mô phỏng ở MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels). So sánh định lượng ba phương án ở [AMR 2](../amr_research/02_mecanum_wheel_branch.md#decision), ước lượng $\chi$ từ rosbag ở [AMR 1](../amr_research/01_algorithm_upgrades.md#icr).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Bạn chỉ có một buổi chiều và một chiếc xe thật. Chọn ba việc nào trong bảng trên, theo thứ tự nào?</summary>

(1) Giới hạn gia tốc, vì nó loại nguồn sai số mà không cảm biến nào hiện có phát hiện được. (2) Bật kênh B của encoder: chân đã khai sẵn trong `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/pinout.h:16,18`, chỉ cần dây đã nối và đổi hai hằng số, từ đó phát hiện được đấu ngược dây. (3) Hiệu chuẩn $r$ và $L$: làm **sau** hai việc kia, vì hiệu chuẩn khi bánh còn trượt sẽ nhét lỗi trượt vào $L$.
</details>

## R1.6. Giao thức đo và so sánh {#benchmark}

**Tại sao cần.** "Chạy mượt hơn" không so sánh được. Mỗi lần nâng cấp phải có một con số, cùng một bài chạy, đủ số lần lặp.

| Metric | Định nghĩa | Bài chạy | Baseline trong mô phỏng |
|---|---|---|---|
| Overshoot, settling 5 % | `step_metrics` | bước 0 → 0.20 m/s, 10 lần | 36 % ([mục 2.5](../book/02_wheel_speed_pid.md)) |
| Sai số đảo chiều | thước dây trừ `/odom` | 0.4 → −0.4 m/s, 10 lần | 68 mm |
| ATE RMSE | $\sqrt{\frac1N\sum\lVert\mathbf p_i-\hat{\mathbf p}_i\rVert^2}$ | 3 vòng vuông 1.2 m | 693 mm khi có trượt |
| RPE trên 1 m | sai số tương đối giữa hai mốc cách 1 m | như trên | |
| Hz, độ lệch chuẩn, p99, số lần lùi | `jitter` trên `header.stamp` | 5 phút, có và không tải Wi-Fi | 30 Hz, nhịp 20/40 ms |
| Trễ lệnh | quay camera 240 fps LED và bánh xe | 20 lần | 100 ms tới PWM |
| Tỉ lệ tới đích | khoảng Wilson 95 % | 20 đích cố định | chưa đo |
| CPU, RAM | `pidstat -r -u 1` cho từng node | trong lúc Nav2 chạy | chưa đo |

```python title="docs/scripts/bench_metrics.py"
--8<-- "docs/scripts/bench_metrics.py:trajectory"
```

**Cách chạy lặp lại được:**

1. Dán băng keo vuông 1.2 m, đánh dấu vị trí và hướng xuất phát. Sạc pin đầy, ghi điện áp.
2. Ghi bag với các topic thô, để chấm lại được khi đổi thuật toán.

    ```bash
    ros2 bag record -o run01 /odom /tf /tf_static /scan /joint_states /cmd_vel
    ```

3. Ground truth: nếu không có mocap, dùng `map → base_footprint` của slam_toolbox chạy lại offline với bản đồ tốt, và ghi rõ sai số của nó (cỡ độ phân giải 0.05 m). Không dùng nó để chấm sai số nhỏ hơn mức đó.
4. Xuất hai quỹ đạo ra định dạng TUM rồi chấm:

    ```bash
    python3 docs/scripts/bench_metrics.py ate truth.tum odom.tum
    ```

    ```bash
    python3 docs/scripts/bench_metrics.py rpe truth.tum odom.tum
    ```

5. Lặp ít nhất 10 lần mỗi cấu hình, chạy xen kẽ A, B, A, B để pin yếu dần không thiên vị một bên. Báo cáo trung vị và khoảng tứ phân vị.

!!! warning "Bẫy"
    9 trên 10 lần tới đích **không** phải "90 %". Khoảng tin cậy 95 % là 60 đến 98 %. Muốn phân biệt 90 % với 80 % cần khoảng 200 lần mỗi bên.

## R1.7. Kiểm chứng chéo trên MuJoCo {#mujoco}

**Tại sao cần.** Mô hình động cơ bậc nhất ở chương 2 không có mặt sàn, nên nó báo sai số đảo chiều 9 mm. Twin có tiếp xúc báo 68 mm. Lỗi lớn nhất của robot này **chỉ hiện ra khi có ma sát**.

Cách dựng MJCF từ URDF có ở [MuJoCo 01](../mujoco/01_mjcf_modeling_urdf2mjcf.md#robots). Dưới đây là phần riêng của robot này.

```python title="docs/scripts/repo_a_drive_lab.py"
--8<-- "docs/scripts/repo_a_drive_lab.py:mujoco"
```

| Chi tiết của robot thật | Cách mô phỏng | Sai nếu bỏ qua |
|---|---|---|
| L298N ra duty, không ra tốc độ | mô-men $\tau=\tau_s(u-\omega/\omega_0)$ qua `qfrc_applied`, không dùng `velocity` actuator | actuator vận tốc che mất trượt và bão hòa |
| Vùng chết duty 0.35 | `frictionloss` bằng $0.35\,\tau_s=0.21$ N·m | xe bò được ở duty nhỏ, xe thật thì không |
| Bánh mắt trâu, URDF để khớp `fixed` | `condim=1`, ma sát 0 | quả cầu đứng yên kéo lê, xe quay ì |
| Trọng tâm lệch trước 91 mm | giữ nguyên khối lượng từ URDF, rồi **cân thật** | tải bánh chủ động sai, ngưỡng trượt sai theo |
| Encoder một kênh | lớp `SingleChannel`, không đọc `qvel` | lỗi đảo chiều biến mất |
| Vòng 50 Hz, trễ một chu kỳ | giữ duty 20 ms, `timestep` 2 ms | dự trữ pha lạc quan |
| LiDAR quét 0.2 s | bắn 4 tia mỗi 2.2 ms khi xe di chuyển ([mục 3](../mujoco/03_python_cpp_ros2_bridge.md#jac-ray)) | không thấy méo scan |

**Quy trình kiểm chứng hai chiều:**

1. Cân xe trên hai cân nhà bếp: một dưới bánh mắt trâu, một dưới hai bánh chủ động. So với 6.1 N và 6.0 N của mô hình. Sửa `mass` và `x_c` trước tiên.
2. Kê bánh lên, bước duty, khớp $\tau$, $\omega_0$ bằng [`fit_step`](../book/02_wheel_speed_pid.md#identify). Đưa vào `stall`, `no_load`.
3. Đặt xe xuống sàn, kéo bằng lực kế tới khi hai bánh khóa bắt đầu trượt: $\mu=F/N_d$.
4. Chạy cùng một chuỗi lệnh trên xe và trên twin. Chỉ tin twin cho bài mới khi sai số đảo chiều của hai bên lệch nhau dưới 30 %.

Quy trình nhận dạng đầy đủ và danh sách kiểm tra trước khi nạp firmware: [MuJoCo 04](../mujoco/04_sim_to_real_sysid.md#checklist).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Twin báo sai số đảo chiều 68 mm, xe thật đo được 20 mm. Tham số nào nghi trước?</summary>

Ba tham số giả định theo thứ tự ảnh hưởng: mô-men hãm (L298N sụt khoảng 2 V nên lực thật nhỏ hơn), $\mu$ của lốp, và vị trí pin, vì pin quyết định $x_c$ và tải lên bánh chủ động. Đo cả ba theo bước 1 đến 3 rồi mới sửa code.
</details>

## Nguồn

- Mã nguồn repo ở commit ghi trong [`CLAUDE.md`](https://github.com/duonghieuk56yd1-ai/ros-zero/blob/main/CLAUDE.md), đọc trực tiếp.
- `nav2_bringup/launch/navigation_launch.py`, nhánh `humble`: <https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/navigation_launch.py>
- REP-103: <https://www.ros.org/reps/rep-0103.html>, REP-105: <https://www.ros.org/reps/rep-0105.html>, REP-117: <https://www.ros.org/reps/rep-0117.html>
- R. C. Coulter, *Implementation of the Pure Pursuit Path Tracking Algorithm*, CMU-RI-TR-92-01, 1992.
