# AMR 1. Nâng cấp thuật toán cho cấu hình 4WD

!!! abstract "Bước 20/21 · Tầng 6: Nâng cấp và nghiên cứu"
    - **Cần có trước**: [Bước 17](../repos/01_esp32_4wd_amr_deep_dive.md), EKF ([mục 03.3](../book/03_estimation_localization.md#ekf)), bộ bám đường ([mục 05.5](../book/05_planning_control.md#tracking)). Nên chạy xong baseline Nav2 của [khóa Udemy](../roadmap.md#udemy).
    - **Học xong làm được**: biết mỗi nâng cấp mang lại bao nhiêu milimét, và cái nào không đáng làm.
    - **Nối sang bước sau**: ở đây giữ bánh, đổi thuật toán. Bước 21 đổi luôn loại bánh.

Trang này trả lời một câu: từ một cấu hình Nav2 chuẩn, sửa cái gì thì được bao nhiêu? Mỗi nâng cấp được đo riêng, trên cùng một bài chạy, rồi cộng dồn thành bảng ablation ở [N1.9](#ablation).

!!! danger "Tiền đề phải nói trước: repo gốc không phải 4WD"
    Tên repo có chữ "4wd" nhưng code chỉ lái **hai** bánh vi sai, bánh thứ ba là bánh tự lựa (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:3-4`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:52-53`; xem [Repo 1](../repos/01_esp32_4wd_amr_deep_dive.md#architecture)). Vì vậy toàn bộ phần "4WD skid-steer" dưới đây là `[Đề xuất mới - chưa có trong repo gốc]`: giữ nguyên $r=0.055$ m, $L=0.223$ m của repo, **giả định** thêm cầu bánh thứ hai cách 0.16 m, khối lượng 3.0 kg, $\mu=0.6$.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi con số trong các bảng, từ [`amr_upgrades_lab.py`](../scripts/amr_upgrades_lab.py) và [`amr_lowlevel_lab.py`](../scripts/amr_lowlevel_lab.py), có 17 test.
    - **Là mô phỏng**: vật rắn phẳng, ma sát Coulomb dưới 4 bánh. Chưa đo trên xe thật, chưa nạp firmware.
    - **Chỉ đọc**: tham số Nav2 nhánh `humble`. Các đoạn YAML đề xuất chưa chạy với ROS 2 thật.

```bash
python3 docs/scripts/amr_upgrades_lab.py icr delay late tune   # nhận diện: khoảng 25 giây
python3 docs/scripts/amr_upgrades_lab.py adaptive vo           # bộ lọc và vật cản động: khoảng 30 giây
python3 docs/scripts/amr_upgrades_lab.py ablation              # bảng tổng: khoảng 1 phút
python3 docs/scripts/amr_lowlevel_lab.py                       # động cơ, pin, FreeRTOS: 3 giây
```

## N1.1. Hai mốc: cấu hình chuẩn kiểu khóa học (baseline) và phần vượt ra ngoài {#baseline}

**Tại sao cần.** Không tách hai phần thì không biết mình đang học cách **dùng** Nav2 hay cách **sửa** nó. Khóa [ROS 2 Nav2 (Navigation 2 Stack)](https://www.udemy.com/course/ros2-nav2-stack/) của Edouard Renard dạy phần thứ nhất: cài đặt, lập bản đồ bằng SLAM, dẫn đường trên bản đồ đó, chạy trong Gazebo. Đây là bước phải làm trước.

```mermaid
flowchart TB
    subgraph K["Mốc baseline: chạy được Nav2"]
        A["odometry vi sai<br/>L hình học"] --> B["SLAM Toolbox"] --> C["AMCL"] --> D["Nav2<br/>tham số mặc định"]
    end
    subgraph V["Vượt ra ngoài: sửa thuật toán"]
        E["mô hình trượt ICR"] --> F["EKF thích nghi"] --> G["MPPI, NMPC<br/>có ràng buộc bánh"]
        H["điều khiển bánh<br/>pin, đồng bộ, thời gian thực"] --> E
    end
    K -->|"đo trước, sửa sau"| V
```

| Hạng mục | Baseline (mặc định `nav2_bringup`, nhánh `humble`) | Repo A đang đặt | Trang này thêm |
|---|---|---|---|
| Odometry | vi sai, tin encoder | vi sai, cung tròn chính xác (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:49-65`) | ICR ba tham số, trượt ngang |
| Hợp nhất | không có, hoặc `robot_localization` tham số cố định | không có IMU | EKF dùng IMU để dự đoán, cổng và mức trượt |
| AMCL | `DifferentialMotionModel` | như mặc định (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:29`) | giữ nguyên |
| Costmap | inflation 0.55 m, hệ số 3.0 | 0.13 m, hệ số 10 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:198-199`) | vật cản có vận tốc |
| Controller | DWB, 0.26 m/s | Regulated Pure Pursuit, 0.20 m/s (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:139-140`) | MPPI, NMPC trên tốc độ bánh |
| Bánh xe | ngoài phạm vi | PID + feedforward tĩnh (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:189-191`) | gia tốc, pin, ghép chéo |

Cột đầu lấy từ file `nav2_params.yaml` của nhánh `humble`, không phải từ nội dung bài giảng: danh sách bài của khóa học chưa truy cập được nên trang này chỉ nhắc tới **chủ đề**.

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung |
|---|---|
| [Mục 02.8](../book/02_kinematics_dynamics.md#bases) | Mô hình skid-steer, chứng minh $\chi=1+(\frac{\mu_y}{\mu_x}\frac BL)^2$, mô-men khi quay tại chỗ |
| [Mục 03.7](../book/03_estimation_localization.md#integration) | Euler, RK2, RK4 và sai số từng loại |
| [Mục 03.2](../book/03_estimation_localization.md#kf), [03.3](../book/03_estimation_localization.md#ekf) | Kalman, EKF, NIS và cổng $\chi^2$ |
| [Chương PID](../book/02_wheel_speed_pid.md#windup), [mục 05.6](../book/05_planning_control.md#control) | Anti-windup, lọc đạo hàm, back-calculation |
| [Mục 05.5](../book/05_planning_control.md#tracking) | RPP, DWB, TEB, dẫn xuất MPPI |
| [MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels) | Mô phỏng 4 bánh, $\chi$ theo độ mềm lốp |

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Khi so sánh một nâng cấp với "baseline", vì sao phải ghi rõ baseline dùng $L$ hình học hay $L$ đã hiệu chuẩn?</summary>

Vì với xe trượt, chỉ riêng việc thay $L$ bằng $\chi L$ đã giảm sai số từ 2764 xuống 62 mm (bảng N1.9). Giấu việc này đi thì mọi thuật toán phức tạp phía sau đều có vẻ thần kỳ, trong khi phần lớn lợi ích đến từ một hằng số đo trong 10 giây.
</details>

## N1.2. Trượt ngang và tâm quay tức thời: ba tham số thay cho một {#icr}

**Mốc**: vượt khóa học.

**Tại sao cần.** Xe 4 bánh cố định không thể quay mà không trượt. Encoder đo mặt lốp, không đo thân xe. Dùng công thức vi sai với $L$ hình học, xe báo quay 90° trong khi thật chỉ quay 62°.

**Hình dung.** Mỗi dải bánh trái, phải là một bánh ảo **không trượt**, nằm **ra ngoài** bánh thật. Xe quay quanh một điểm, và ba con số nói bánh ảo và điểm đó ở đâu.

```mermaid
flowchart LR
    U["tốc độ mặt lốp<br/>u trái, u phải (m/s)"] --> M["ma trận ICR<br/>y trái, y phải, x"]
    M --> T["vận tốc thân xe<br/>tiến, ngang, quay"]
    P["pose từ mocap<br/>hoặc SLAM"] --> F["bình phương tối thiểu"]
    U --> F --> M
```

### Mô hình và dẫn xuất

Hệ `base_link` theo REP-103: $x$ tiến, $y$ trái, gốc ở tâm bốn bánh. $(v_x,v_y,\omega)$ (m/s, m/s, rad/s) là vận tốc thân. $u_l=r\omega_l$, $u_r=r\omega_r$ (m/s) là tốc độ mặt lốp mỗi bên. Điểm $(x,y)$ gắn với thân có vận tốc $(v_x-\omega y,\ v_y+\omega x)$.

- **ICR của thân** là điểm đứng yên: $y_0=v_x/\omega$, $x_{\text{ICR}}=-v_y/\omega$.
- **ICR của dải trái** là điểm của thân có vận tốc đúng bằng mặt lốp trái: $v_x-\omega y_l=u_l$. Tương tự $v_x-\omega y_r=u_r$.

Ba phương trình tuyến tính, ba ẩn $(v_x,v_y,\omega)$. Trừ hai phương trình cho $\omega=\frac{u_r-u_l}{y_l-y_r}$, thế lại:

$$
\boxed{\
\begin{bmatrix}v_x\\v_y\\\omega\end{bmatrix}
=\frac{1}{y_l-y_r}\begin{bmatrix}-y_r&y_l\\x_{\text{ICR}}&-x_{\text{ICR}}\\-1&1\end{bmatrix}
\begin{bmatrix}u_l\\u_r\end{bmatrix}\ }
$$

Bề rộng hiệu dụng là $\alpha_w=y_l-y_r=\chi L$ (m). Xe vi sai không trượt là trường hợp $y_l=-y_r=L/2$, $x_{\text{ICR}}=0$.

**Định lý: ba tham số là hằng số.** Với ma sát Coulomb và chuyển động đều (bỏ lực quán tính), $(y_l,y_r,x_{\text{ICR}})$ chỉ phụ thuộc hình học và phân bố tải, **không** phụ thuộc $v$ và $\omega$.

*Chứng minh.* Vận tốc trượt của bánh $i$ ở $(x_i,y_i)$ thuộc dải $s(i)$:

$$
\mathbf s_i=\begin{bmatrix}v_x-\omega y_i-u_{s(i)}\\v_y+\omega x_i\end{bmatrix}
=\omega\begin{bmatrix}y_{s(i)}-y_i\\x_i-x_{\text{ICR}}\end{bmatrix}
$$

Lực ma sát $\mathbf F_i=-\mu N_i\,\mathbf s_i/|\mathbf s_i|$ chỉ dùng **hướng** của $\mathbf s_i$, nên $|\omega|$ triệt tiêu. Đổi dấu $\omega$ thì mọi lực đổi dấu. Ba phương trình cân bằng $\sum F_x=0$, $\sum F_y=0$, $\sum M_z=0$ vì vậy chỉ chứa ba ẩn $(y_l,y_r,x_{\text{ICR}})$. ∎

Thử bằng số với bốn cặp $(v,\omega)$ rất khác nhau, tối ưu lồi cho đúng một nghiệm $(160.6,\,-160.6,\,30.4)$ mm.

**Khi nào hằng số thôi là hằng số.** Quay khi đang chạy cần lực hướng tâm $m v\omega$. Tỉ số với lực bám là $\frac{v\omega}{\mu g}$:

| $v$, $\omega$ | $v\omega/(\mu g)$ | $y_l$, $y_r$ (mm) | $x_{\text{ICR}}$ (mm) |
|---|---|---|---|
| 0, 1.0 | 0 % | 161.7, −162.5 | 27.5 |
| 0.3, 1.0 | 5.1 % | 155.1, −156.6 | 40.8 |
| 0.4, 2.0 | 13.6 % | 128.5, −139.8 | 66.9 |

Nên nhận diện **ở đúng dải vận tốc sẽ dùng**, và giữ $v\omega$ dưới khoảng 5 % của $\mu g$, tức 0.3 m/s².

**Tải lệch kéo tâm quay về phía nặng.** Dịch trọng tâm ra trước một đoạn nhỏ:

| Trọng tâm lệch | 0 | 5 mm | 10 mm | 20 mm | 30 mm |
|---|---|---|---|---|---|
| $x_{\text{ICR}}$ | 0 | 14.8 | 30.4 | 69.7 | 80.0 mm |
| $\chi$ | 1.515 | 1.497 | 1.440 | 1.124 | 1.000 |

Cột đầu trùng công thức $1+(0.16/0.223)^2=1.515$. Cột cuối là giới hạn: hai bánh trước đủ nặng để ghim xe, xe quay quanh cầu trước như xe hai bánh. **Đặt viên pin lệch 2 cm thay đổi odometry nhiều hơn mọi thuật toán.**

### Nhận diện bằng bình phương tối thiểu

**Bài toán.** Cho encoder và một nguồn pose độc lập (mocap, hoặc SLAM chạy offline), tìm $\mathbf p=(y_l,y_r,x_{\text{ICR}})$.

*Cách một: tuyến tính theo vận tốc.* Từ $\omega y_l=v_x-u_l$:

$$
\hat y_l=\frac{\sum_k\omega_k(v_{x,k}-u_{l,k})}{\sum_k\omega_k^2},\qquad
\hat x_{\text{ICR}}=-\frac{\sum_k\omega_kv_{y,k}}{\sum_k\omega_k^2}
$$

Gọn, nhưng $v_x,v_y,\omega$ phải lấy bằng cách **vi phân** pose: nhiễu 3 mm mỗi 20 ms thành 210 mm/s.

*Cách hai: tích phân mô hình, so pose.* Chia dữ liệu thành cửa sổ $T=1$ s. Với cửa sổ $j$, tích phân mô hình từ $\mathbf 0$ được $\hat{\mathbf d}_j(\mathbf p)$, so với dịch chuyển tương đối đo được $\mathbf d_j$:

$$
\mathbf p^\star=\arg\min_{\mathbf p}\sum_j\bigl\|\Sigma^{-1/2}\bigl(\mathbf d_j-\hat{\mathbf d}_j(\mathbf p)\bigr)\bigr\|^2,\qquad
\Delta\mathbf p=(J^\top J)^{-1}J^\top\mathbf r,\qquad
\operatorname{Cov}(\mathbf p^\star)\approx(J^\top J)^{-1}
$$

$\mathbf r$ là vector sai lệch đã chia cho độ lệch chuẩn, $J$ là đạo hàm của dự đoán theo $\mathbf p$. Không vi phân tín hiệu nào.

*Chỉ có gyro thì sao?* Gyro cho $\omega$, nên chỉ quan sát được **hiệu** $y_l-y_r$: cộng cùng một số vào $y_l$ và $y_r$ không đổi $\omega$. Muốn tách riêng hai số và $x_{\text{ICR}}$ thì bắt buộc có nguồn vị trí.

```text
fit_icr(tread, poses):
    chia pose thành cửa sổ 1 s, lấy dịch chuyển tương đối trong hệ đầu cửa sổ
    p = (L/2, -L/2, 0)                          # bắt đầu từ "không trượt"
    lặp 8 lần:
        d = tích phân icr_matrix(p) @ tread trên mọi cửa sổ, song song
        r = (đo - d) / sigma
        J = sai phân trung tâm của d theo 3 tham số
        p += nghiệm bình phương tối thiểu của J dp = r
    trả p và căn đường chéo của (J^T J)^-1
```

```python title="docs/scripts/amr_upgrades_lab.py"
--8<-- "docs/scripts/amr_upgrades_lab.py:icr"
```

**Kết quả** (đã chạy, 6 seed, nhiễu pose 3 mm và 0.2°):

| Dữ liệu | $\hat y_l,\ \hat y_r$ (mm) | $\hat x_{\text{ICR}}$ | Tản mát giữa các seed |
|---|---|---|---|
| 20 s | 160.6, −160.6 | 32.2 mm | 0.7 đến 1.4 mm |
| 60 s | 160.1, −160.5 | 32.7 mm | 0.5 đến 1.2 mm |
| 120 s | 160.1, −160.5 | 32.6 mm | 0.5 đến 0.8 mm |

Lấy dữ liệu 20 giây là đủ. Dài hơn không giúp nhiều vì phần sai còn lại là do $v\omega/(\mu g)$ thay đổi, không phải do nhiễu.

**Từ rosbag thật.** Cần hai topic: `/joint_states` (repo A đã phát, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:187-188`) và một `nav_msgs/Odometry` từ mocap hoặc SLAM.

```bash
pip install rosbags
python3 docs/scripts/amr_upgrades_lab.py bag my_run/
```

Hàm đọc bag đã test bằng một bag tổng hợp ghi rồi đọc lại. Chưa có bag của xe thật.

### Ví dụ số

$u_l=0.20$, $u_r=0.40$ m/s, tham số $(160.4,\,-160.3,\,32.2)$ mm:

1. $y_l-y_r=0.3207$ m, $\omega=0.20/0.3207=0.624$ rad/s.
2. $v_x=(0.1603\cdot0.20+0.1604\cdot0.40)/0.3207=0.300$ m/s.
3. $v_y=-0.0322\cdot0.624=-0.020$ m/s: xe **trôi sang phải** 2 cm mỗi giây khi rẽ trái.
4. Công thức vi sai: $\omega=0.20/0.223=0.897$ rad/s, sai +44 %.

**Độ phức tạp**: $O(n)$ mỗi vòng lặp, 7 lần tích phân. 60 s dữ liệu tốn dưới 0.1 s. **Tham số**: cửa sổ $T$ phải đủ dài để dịch chuyển vượt xa nhiễu pose, đủ ngắn để ít tích lũy trượt bất thường. **Thất bại khi**: chỉ chạy thẳng ($J$ suy biến vì $\omega=0$), hoặc nguồn pose chính là odometry đang hiệu chuẩn.

!!! warning "Bẫy"
    - **Đo ở phòng thí nghiệm, chạy trên thảm.** $\chi$ phụ thuộc $\mu_y/\mu_x$ và độ mềm lốp ([MuJoCo 02.7](../mujoco/02_physics_contacts_solvers.md#wheels)): đổi nền phải đo lại.
    - **Nhét cả lỗi bán kính vào ICR.** Hiệu chuẩn $r$ bằng đoạn chạy thẳng trước ([mục 1.5](../book/01_diff_drive_odometry.md#calibration)).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao $v_y\ne0$ khi $x_{\text{ICR}}\ne0$ không mâu thuẫn với "bánh không lăn ngang được"?</summary>

Bánh không **lăn** ngang được, nhưng nó **trượt** ngang. $v_y$ là vận tốc của điểm gốc `base_link`. Nếu dời gốc về đúng $x_{\text{ICR}}$ thì $v_y=0$.
</details>

<details markdown="1">
<summary markdown="span">Có gyro tốt nhưng không có nguồn vị trí. Nhận diện được gì?</summary>

Chỉ hiệu $y_l-y_r=\chi L$, bằng hồi quy $u_r-u_l$ theo $\omega$. Đủ để sửa hướng, không đủ để biết xe trôi ngang bao nhiêu.
</details>

## N1.3. Tích phân và độ trễ giữa encoder với IMU {#delay}

**Mốc**: tích phân thuộc khóa cơ bản. Đo độ trễ là phần vượt.

**Tại sao cần.** Hai cảm biến cùng nói về $\omega$ nhưng của hai thời điểm khác nhau thì trừ nhau ra "trượt giả" mỗi lần xe bắt đầu rẽ.

**Euler, RK2 hay RK4?** Đã so ở [mục 03.7](../book/03_estimation_localization.md#integration). Với $v_y\ne0$ dùng nghiệm chính xác trên $SE(2)$ (hàm `move` ở trên), chi phí như RK2. Ở 50 Hz, sai số hướng của Euler là $\omega\,\Delta t/2=0.57°$ khi quay 1 rad/s và **tự hết khi ngừng quay**. RK4 không đáng làm: khác biệt với RK2 nhỏ hơn một xung encoder.

### Dẫn xuất: một hồi quy cho cả ba ẩn

Encoder cho $\omega_e(t)=\frac{u_r-u_l}{L}$. Nó lớn hơn thật $\chi$ lần và trễ $\tau$. Gyro cho $\omega_g=\omega+b$:

$$
\omega_e(t)=\chi\,\omega(t-\tau)=\chi\,\bigl(\omega_g(t-\tau)-b\bigr)
\approx\chi\,\omega_g(t)-\chi\tau\,\dot\omega_g(t)-\chi b
$$

Tuyến tính theo ba hệ số $(\chi,\ \chi\tau,\ -\chi b)$, một lần bình phương tối thiểu là xong. Khai triển bậc nhất chỉ đúng khi $\tau$ nhỏ, nên dịch $\omega_g$ đi $\hat\tau$ rồi hồi quy lại, 6 vòng.

```python title="docs/scripts/amr_upgrades_lab.py"
--8<-- "docs/scripts/amr_upgrades_lab.py:delay"
```

**Kết quả** (60 s, 6 seed; bias thật 0.80°/s):

| Trễ encoder thật | $\hat\tau$ | $\hat\chi$ | $\hat b$ |
|---|---|---|---|
| 0 | −3.6 ± 0.3 ms | 1.439 ± 0.003 | 0.78 ± 0.07 °/s |
| 15 ms | 11.4 ± 0.2 ms | 1.439 | 0.79 |
| 40 ms | 36.3 ± 0.3 ms | 1.439 | 0.79 |

Độ lệch cố định −3.6 ms **không phải lỗi**: mặt lốp mềm nên thân xe đi sau bánh 3.6 ms. Hiệu giữa các hàng đúng tới 0.1 ms.

**Bù trễ có đáng không?** Đưa vào EKF ở mục sau:

| | ATE | Mẫu encoder bị cổng loại |
|---|---|---|
| Không trễ | 20 mm | 0 % |
| Trễ 40 ms, không bù | 23 mm | 2.2 % |
| Trễ 40 ms, giữ IMU lại 40 ms | 20 mm | 0 % |

Lợi ích nhỏ, vì bộ lọc này lấy hướng từ gyro. Nó lớn hơn nhiều nếu dùng encoder để quay. Cái quan trọng là cột thứ ba: trễ chưa bù làm cổng báo trượt **giả** đúng lúc xe vào cua.

**Độ phức tạp** $O(n)$. **Thất bại khi** $\omega$ gần như hằng số: $\dot\omega_g\approx0$ thì cột thứ hai của ma trận bằng 0.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Repo A đóng dấu thời gian `/odom` ngay ở task điều khiển. Vậy trễ encoder ↔ IMU còn đến từ đâu?</summary>

Từ bộ lọc. EMA với $\alpha=0.5$ ở 50 Hz (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:32`) trễ thêm $\frac{1-\alpha}{\alpha}\cdot20=20$ ms, và phép đếm cạnh cho vận tốc **trung bình** của chu kỳ trước, trễ thêm 10 ms. IMU cũng có bộ lọc số riêng. Dấu thời gian đúng không xóa được trễ nhóm của bộ lọc.
</details>

## N1.4. EKF thích nghi theo trượt {#adaptive}

**Mốc**: vượt khóa học. `robot_localization` hợp nhất được encoder và IMU nhưng dùng $R$ cố định và không có mức trượt.

**Tại sao cần.** Mô hình ICR chỉ mô tả trượt **bình thường**. Vướng gờ thảm, bánh trái lên vệt nước thì encoder vẫn đếm đều đặn những mét không có thật.

**Hình dung.** IMU là người kể chuyện nhanh nhưng hay trôi. Encoder là nhân chứng chính xác nhưng đôi khi nói dối. Bộ lọc nghe IMU để **dự đoán**, rồi hỏi: lời khai của encoder có nằm trong khoảng tin được không?

```mermaid
flowchart TB
    IMU["gyro + gia tốc kế, 50 Hz"] --> P["dự đoán<br/>hướng, vận tốc, vị trí"]
    P --> N["innovation của u trái, u phải"]
    ENC["encoder"] --> N
    N --> G{"NIS dưới 13.8?"}
    G -->|"không"| D["bỏ mẫu, P tự lớn dần"]
    G -->|"có"| L["mức trượt = trung bình trượt của NIS/2"]
    L --> R["R nhân với (mức/2)² nếu mức trên 2"]
    R --> C["hiệu chỉnh"]
    LID["LiDAR odometry, 10 Hz<br/>(tùy chọn)"] --> C
    C --> P
```

### Giải phẫu

**Trạng thái** $\mathbf x=[x,\ y,\ \theta,\ v,\ b_g,\ s,\ b_a]$: pose trong `odom` (m, m, rad), tốc độ tiến (m/s), bias gyro (rad/s), sai số tương đối của $y_l-y_r$, bias gia tốc kế (m/s², gồm cả độ nghiêng cố định).

**Dự đoán bằng IMU.** $\omega=\omega_g-b_g$, $v_y=-x_{\text{ICR}}\omega$, và

$$
\dot\theta=\omega,\qquad
\dot v=a_x-b_a+\omega v_y,\qquad
\dot{\mathbf p}=R(\theta)\,[v,\ v_y]^\top
$$

Khác với EKF ở [mục 03.3](../book/03_estimation_localization.md#ekf), nơi gyro là **phép đo** của trạng thái $\omega$. Đưa gyro vào dự đoán bỏ được trễ một chu kỳ ở $\theta$, và gia tốc kế cho bộ lọc một ý kiến về $v$ **độc lập với bánh xe**. Không có nó thì trượt thẳng (hai bên trượt như nhau) là vô hình.

**Phép đo.** $\mathbf z=(u_l,u_r)$ với

$$
h(\mathbf x)=v-(1+s)\,\omega\begin{bmatrix}y_l\\y_r\end{bmatrix},\qquad
\frac{\partial h}{\partial v}=\begin{bmatrix}1\\1\end{bmatrix},\quad
\frac{\partial h}{\partial b_g}=(1+s)\begin{bmatrix}y_l\\y_r\end{bmatrix},\quad
\frac{\partial h}{\partial s}=-\omega\begin{bmatrix}y_l\\y_r\end{bmatrix}
$$

**Chọn $R$: từ vật lý, ba phần cộng lại.**

$$
R=\underbrace{\operatorname{diag}\Bigl(\tfrac{k|u_i|\Delta t+q^2/6}{\Delta t^2}\Bigr)}_{(1)}
+\underbrace{(\varepsilon_vv)^2\,\mathbf 1\mathbf 1^\top}_{(2)}
+\underbrace{(\varepsilon_\omega\omega)^2\,\mathbf y\mathbf y^\top}_{(3)}
$$

(1) nhiễu lăn và lượng tử xung, (2) sai bán kính, (3) ICR không thật sự là hằng số.

$q=0.43$ mm là một xung, $k=10^{-5}$ m, $\varepsilon_v=0.01$, $\varepsilon_\omega=0.10$, $\mathbf y=(y_l,y_r)$. Số hạng cuối quan trọng nhất: bỏ nó thì bộ lọc tin rằng $\chi$ chính xác tuyệt đối, và đổ sai số của $\chi$ lên bias gyro.

**Chọn $Q$: bằng dữ liệu.** Nhiễu gyro và gia tốc kế lấy từ đo đứng yên. Số khó đoán là $q_v$ (m/s/√s), nhiễu của vận tốc. Chọn giá trị làm dữ liệu **có khả năng xảy ra nhất**:

$$
-2\ln\mathcal L(q_v)=\sum_k\Bigl(\boldsymbol\nu_k^\top S_k^{-1}\boldsymbol\nu_k+\ln\det2\pi S_k\Bigr)
$$

| $q_v$ | 0.01 | 0.02 | **0.04** | 0.08 | 0.16 | 0.80 |
|---|---|---|---|---|---|---|
| NIS trung bình | 1.84 | 1.33 | 0.97 | 0.68 | 0.43 | 0.24 |
| $-2\ln\mathcal L$ mỗi mẫu | −10.76 | −11.13 | **−11.20** | −10.93 | −10.28 | −7.52 |

Nhìn NIS thì $q_v=0.01$ (NIS gần 2 nhất) có vẻ tốt hơn. Likelihood thì phạt cả hai phía: NIS nhỏ vì $R$ đang khai **an toàn** ở phần $\varepsilon_\omega$, không phải vì $q_v$ lớn. Đặt $q_v=0.80$ thì $P$ nở quá nhanh, bộ lọc coi mọi cú trượt là gia tốc thật.

**Mức trượt.** Cổng 13.8 chỉ bắt cú trượt lớn. Để bắt trượt nhỏ kéo dài, lấy trung bình trượt $\lambda\leftarrow\lambda+0.2\,(\text{NIS}/2-\lambda)$. Bộ lọc khỏe cho $\lambda\approx1$. Khi $\lambda>2$, nhân $R$ với $(\lambda/2)^2$.

```text
mỗi 20 ms:
    dự đoán bằng gyro, gia tốc kế
    nu = u_encoder - h(x);  S = H P H^T + R;  NIS = nu^T S^-1 nu
    mức += 0.2 (min(NIS, 100)/2 - mức)
    nếu NIS > 13.8: bỏ mẫu
    ngược lại: hiệu chỉnh với R * max(1, mức/2)^2
```

```python title="docs/scripts/amr_upgrades_lab.py"
--8<-- "docs/scripts/amr_upgrades_lab.py:adaptive"
```

### Ví dụ số: ngưỡng phát hiện trượt

Xe chạy 0.3 m/s, $\sigma_v=5$ mm/s sau dự đoán.

1. $R$ mỗi bên: lăn $10^{-5}\cdot0.006/0.02^2=1.5\cdot10^{-4}$, lượng tử $0.78\cdot10^{-4}$, tổng $2.28\cdot10^{-4}$ (m/s)².
2. Theo hướng $(1,1)/\sqrt2$: $S=2.28\cdot10^{-4}+2\cdot(0.003^2+0.005^2)=2.96\cdot10^{-4}$.
3. Hai bánh cùng nhanh hơn thân $\Delta$: NIS $=2\Delta^2/S$. Đạt 13.8 khi $\Delta=45$ mm/s, tức **15 %** tốc độ.
4. Mức trượt vượt 2 khi NIS trung bình vượt 4: $\Delta=24$ mm/s, tức **8 %**.

### Kết quả

60 s, 6 seed, 4 sự kiện: vướng gờ thảm 1 s, vệt nước dưới bánh trái 3 s, vướng 1 s, vướng 4 s.

| Bộ ước lượng | Chạy thường, ATE | Có trượt, ATE | RPE mỗi mét | Góc cuối |
|---|---|---|---|---|
| Euler, $L$ hình học | 2059 mm | 2155 mm | 540 mm | 145° |
| + RK2, gyro | 51 | 209 | 131 | 0.7° |
| + ICR | **25** | 195 | 120 | 0.7° |
| EKF không cổng | 25 | 242 | 150 | 18.7° |
| EKF chỉ thổi phồng $R$, không bỏ mẫu | 25 | 154 | 88 | 1.3° |
| EKF có cổng | 25 | 92 | 56 | 1.3° |
| **EKF cổng + mức trượt** | 25 | **87** | 49 | 1.4° |
| như trên, thêm LiDAR odometry 5 mm mỗi 0.1 s | 25 | **70** | 33 | 1.4° |

Ba điều đáng nhớ:

- Khi không trượt bất thường, EKF **không hơn** odometry ICR. Giá trị của nó là lúc có sự cố.
- EKF không cổng tệ hơn không có EKF: cú trượt làm hỏng cả bias gyro, sai số ở lại mãi.
- Chỉ thổi phồng $R$ mà không bỏ mẫu thì kém cổng cứng. Mỗi mẫu sai vẫn kéo một chút, hàng trăm mẫu cộng lại.

**Độ phức tạp**: ma trận 7 × 7, khoảng 2500 phép nhân mỗi bước. **Thất bại khi** trượt thẳng kéo dài: đã đo, sau **1.8 s** cổng tự mở lại vì $P_v$ lớn dần, và bộ lọc tin rằng IMU mới là bên trôi. Hành vi này đúng về mặt thống kê. Muốn chịu được lâu hơn phải có thêm nguồn vận tốc, đó là việc của LiDAR.

!!! warning "Bẫy"
    - **Bỏ mẫu mà quên cho $P$ lớn lên.** Bộ lọc sẽ khóa ngoài vĩnh viễn.
    - **Học bias gyro khi đang trượt.** Đo bias lúc đứng yên 2 s đầu, đặt $\sigma_{b}$ ban đầu nhỏ ($3\cdot10^{-4}$ rad/s).
    - **IMU chưa có trong repo.** Phải thêm phần cứng, chân I2C đã để dành ([R1.5](../repos/01_esp32_4wd_amr_deep_dive.md#roadmap)).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao so tốc độ bánh trước với bánh sau cùng bên **không** phát hiện được trượt trong hệ này?</summary>

Mỗi bánh có PID tốc độ riêng, nên bốn bánh đều giữ đúng tốc độ đặt dù thân xe đứng im. Chỉ cảm biến đo **thân xe** mới thấy. Với bánh Mecanum thì khác: bốn bánh có một ràng buộc thừa, xem [AMR 2](02_mecanum_wheel_branch.md#null).
</details>

<details markdown="1">
<summary markdown="span">Xe bị nhấc bánh lên quay tự do lúc đang đứng yên. Bộ lọc phản ứng ra sao?</summary>

Gia tốc kế báo 0, encoder nhảy lên 0.3 m/s: NIS khoảng 500, bị loại ngay. Có test cho tình huống này.
</details>

## N1.5. Tầng bánh xe: pin, gia tốc, đồng bộ {#lowlevel}

**Mốc**: vượt khóa học, vì Nav2 coi `/cmd_vel` là được thực hiện hoàn hảo.

**Tại sao cần.** Mọi mô hình ở trên giả định $u_l,u_r$ thật bằng $u_l,u_r$ đặt. PID với anti-windup và lọc đạo hàm đã có ở [chương PID](../book/02_wheel_speed_pid.md#windup). Ở đây thêm ba thứ chưa có.

```mermaid
flowchart LR
    REF["tốc độ đặt<br/>cuối chu kỳ"] --> FF["feedforward<br/>tĩnh + gia tốc"]
    REF --> CC["ghép chéo<br/>sai lệch vị trí 4 bánh"]
    CC --> PI["PI"]
    FF --> SUM(("+"))
    PI --> SUM --> BAT["chia cho tỉ số điện áp pin"] --> PWM["PWM"]
    ADC["ADC đo pin"] --> BAT
```

### N1.5.1. Bù sụt áp pin

Động cơ DC: tốc độ xác lập tỉ lệ với điện áp trung bình. Mô hình tĩnh ở [chương PID](../book/02_wheel_speed_pid.md#identify) là $\omega_{ss}=K(u-u_0)$, nhận diện ở điện áp $V_{ref}$. Ở điện áp $V$, với $V_d$ là sụt áp của cầu H:

$$
\rho=\frac{V-V_d}{V_{ref}-V_d},\qquad \omega_{ss}=K(\rho u-u_0),\qquad \boxed{u'=\frac{u}{\rho}}
$$

Chia cho $\rho$ trả lại đúng mô hình cũ, tới khi bão hòa $u'=1$. Repo dùng pin 3S, đầy 12.6 V, cạn 9.9 V (`_references/esp32-4wd-amr-ros2-humble/README.md:80`). Giả định $V_d=2$ V cho L298N:

| Pin | $\rho$ | Tốc độ bánh tối đa | Tốc độ xe tối đa | Duty để nhúc nhích |
|---|---|---|---|---|
| 12.6 V | 1.000 | 10.0 rad/s | 0.55 m/s | 0.35 |
| 11.1 V | 0.858 | 7.8 | 0.43 m/s | 0.41 |
| 9.9 V | 0.745 | 6.1 | **0.33 m/s** | 0.47 |

Hàng cuối: pin cạn thì xe **không tới nổi** `MAX_LINEAR_VEL_MPS` 0.40 m/s (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:23`). Không thuật toán nào bù được, phải hạ giới hạn vận tốc theo pin.

Đo trên mô hình động cơ, bước 0 → 5 rad/s và một cú sụt 1.5 V:

| | Thời gian tăng | Ổn định sau | Quãng đường mất khi sụt 1.5 V |
|---|---|---|---|
| Pin đầy | 220 ms | 300 ms | |
| Pin cạn, không bù | 360 ms | 460 ms | 10.2 mm |
| Pin cạn, có bù | 220 ms | 300 ms | 0.0 mm |

Quên trừ $V_d$ thì $\rho=0.786$ thay vì 0.745: bù thiếu 5 %.

### N1.5.2. Feedforward gia tốc

Động cơ bậc nhất: $\tau\dot\omega+\omega=K(u-u_0)$. Giải ngược theo $u$:

$$
u=u_0\operatorname{sgn}\omega+\frac{\omega+\tau\,\dot\omega_{ref}}{K}
$$

Số hạng $\tau\dot\omega_{ref}/K$ là phần repo A chưa có. PI chỉ so đo được với **điều đáng lẽ đo được**: tốc độ trung bình của chu kỳ trước theo kế hoạch.

| Dốc 0.8 m/s², 0 → 5 → 0 rad/s | RMS | Đỉnh | Lệch vị trí lớn nhất |
|---|---|---|---|
| PID + feedforward tĩnh của repo A | 0.20 rad/s | 0.63 | 10.8 mm |
| **Feedforward gia tốc** | **0.05** | 0.22 | **1.7 mm** |

### N1.5.3. Ghép chéo bốn bánh

**Bài toán.** Bốn vòng PID độc lập đều đưa **tốc độ** về đúng, nhưng quãng đường đã mất thì mất luôn. Bánh trái cán dây điện, chậm 0.5 s rồi hồi phục: xe đã lệch hướng vĩnh viễn.

**Dẫn xuất.** Gọi $\boldsymbol\delta=\int(\boldsymbol\omega^\star-\boldsymbol\omega)\,dt\in\mathbb R^4$ (rad) là sai lệch góc quay. Tách theo hướng lệnh $\hat{\boldsymbol\omega}^\star$:

$$
\boldsymbol\delta=\underbrace{\hat{\boldsymbol\omega}^\star(\hat{\boldsymbol\omega}^{\star\top}\boldsymbol\delta)}_{\boldsymbol\delta_\parallel}+\boldsymbol\delta_\perp,\qquad
\boldsymbol\omega_{sp}=\boldsymbol\omega^\star+k_c\,\boldsymbol\delta_\perp
$$

Phần song song $\boldsymbol\delta_\parallel$: cả bốn bánh cùng chậm theo tỉ lệ, xe vẫn đi đúng cung nhưng trễ. Chỉ phần vuông góc mới cần sửa gấp, nên chỉ nó được cộng vào điểm đặt.

*Chọn $k_c$.* Vòng ngoài là $k_c/s$ nối với vòng tốc độ, xấp xỉ $1/(1+\tau_cs)$. Tắt dần tới hạn khi $k_c=1/(4\tau_c)$: $\tau_c=80$ ms cho $k_c\approx3$ s⁻¹.

```python title="docs/scripts/amr_lowlevel_lab.py"
--8<-- "docs/scripts/amr_lowlevel_lab.py:coupling"
```

Bốn động cơ lệch nhau −8 đến +8 %, hai bánh trái cán vật cản 0.5 s:

| $k_c$ (1/s) | Chạy thẳng: lệch lớn nhất | còn lại | Chạy cung: lệch lớn nhất | còn lại |
|---|---|---|---|---|
| 0 | 5.45° | 0.74° | 6.55° | 0.51° |
| 1.5 | 3.30° | 0.17° | 4.18° | 0.28° |
| **4** | 2.39° | **0.01°** | 3.02° | **0.05°** |
| 30 | 0.71° | 0.02° | 0.95° | 0.05° |

$k_c=30$ vẫn ổn định trong mô phỏng vì feedforward đảo đúng mô hình. Trên xe thật có trễ và độ rơ hộp số, bắt đầu từ 3 đến 4.

!!! warning "Bẫy"
    Ghép chéo sửa **góc quay của bánh**, không sửa góc của xe. Bánh trượt thì $\boldsymbol\delta=0$ mà xe vẫn lệch. Thứ tự đúng: ghép chéo ở ESP32, EKF ở N1.4 lo phần trượt.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao không cộng cả phần song song vào điểm đặt?</summary>

Khi pin yếu, cả bốn bánh cùng không đạt tốc độ. Phần song song tăng mãi, đẩy điểm đặt lên cao hơn mức động cơ làm được. Khi tải nhẹ đi, xe lao nhanh hơn lệnh để "đuổi kịp" một lịch trình không ai yêu cầu. Đó là windup ở tầng vị trí.
</details>

## N1.6. Thời gian thực trên FreeRTOS {#rtos}

**Mốc**: vượt khóa học.

**Tại sao cần.** Thêm 2 encoder, một IMU, tăng vòng điều khiển lên 200 Hz. Còn kịp không? "Tải CPU 40 %" không trả lời được câu hỏi này, phải tính **thời gian đáp ứng xấu nhất**.

Repo A chạy `control` ưu tiên 10 và `microros` ưu tiên 5 cùng ở core 1, `lidar` ở core 0 (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:74-79`). Kiến trúc task đã phân tích ở [mục 06.6](../book/06_perception_microros.md#micro-ros).

**Dẫn xuất** (Joseph và Pandya). Task $i$ có thời gian chạy $C_i$, chu kỳ $T_i$. Trong lúc nó chờ $R_i$ giây, mỗi task $j$ ưu tiên cao hơn chen vào nhiều nhất $\lceil R_i/T_j\rceil$ lần. $B$ là đoạn critical section dài nhất của task ưu tiên thấp hơn:

$$
R_i=C_i+B+\sum_{j\in hp(i)}\Bigl\lceil\frac{R_i}{T_j}\Bigr\rceil C_j
$$

$R_i$ ở cả hai vế: lặp từ $R_i=C_i$ cho tới khi không đổi. Dãy lặp không giảm, nên hoặc hội tụ, hoặc vượt $T_i$ (trễ hạn).

```python title="docs/scripts/amr_lowlevel_lab.py"
--8<-- "docs/scripts/amr_lowlevel_lab.py:rta"
```

**Ví dụ số.** Các $C$ dưới đây là **giả định** để minh họa cách tính, phải thay bằng số đo `esp_timer_get_time()`: ISR 3 µs, `control` 0.4 ms, đọc IMU 0.6 ms, `microros` 6 ms, critical section 50 µs.

| Cấu hình | Tổng tải $U$ | $R$ của `control` | $R$ của IMU | $R$ của `microros` |
|---|---|---|---|---|
| 4 encoder bằng ngắt, 50 Hz | 0.34 | 0.46 ms | 1.07 ms | 7.77 ms |
| 4 encoder bằng ngắt, 200 Hz | 0.40 | 0.46 ms | 1.07 ms | 8.18 ms |
| 4 encoder bằng PCNT, 200 Hz | 0.38 | 0.45 ms | 1.05 ms | 8.05 ms |

Bốn encoder ở 10 rad/s cho 5093 cạnh/s, chỉ 1.5 % một core. Vậy lên 200 Hz là dư sức, và PCNT chưa bắt buộc **vì tải CPU**. Lý do thật để dùng PCNT là khử nhiễu và không mất cạnh khi ngắt bị khóa ([mục 06.7](../book/06_perception_microros.md#timing)).

**Có nên tăng lên 200 Hz?** Ở 5 ms, một bánh quay 5 rad/s chỉ cho 3 xung mỗi chu kỳ: sai số lượng tử vận tốc 31 %. Phải đo theo **thời gian giữa hai cạnh** ([chương PID](../book/02_wheel_speed_pid.md#speed)) trước, tăng tần số sau.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Task `control` gọi `rcl_publish` với stream reliable. Công thức trên hỏng ở đâu?</summary>

$C$ không còn là thời gian tính toán: hàm chặn tới 30 ms chờ agent xác nhận (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:36`), lớn hơn cả $T=20$ ms. Task có ưu tiên cao nhất mà tự ngủ thì ưu tiên vô nghĩa. Repo A đúng khi không bao giờ gọi micro-ROS trong `control`.
</details>

## N1.7. SLAM và costmap {#slam}

### N1.7.1. Đóng vòng: odometry tốt lên thì cửa sổ tìm phải nhỏ lại

**Mốc**: chỉnh tham số SLAM thuộc khóa học. Chọn chúng **từ sai số odometry đo được** là phần vượt.

Nguyên lý pose graph và thí nghiệm đóng vòng trên `slam_toolbox` thật đã có ở [mục 04.4](../book/04_slam_mapping.md#loop-closure): với tham số repo A, node không đóng vòng lần nào trong phòng 6 × 4 m, hạ `loop_search_maximum_distance` từ 3.0 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:39`) xuống 1.0 thì đóng được và sai số còn 6 mm.

Phần mới: cửa sổ khớp scan phải chứa được sai số odometry giữa hai scan, không cần hơn. Scan cách nhau 0.2 m (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:33`) hoặc ít nhất 0.5 s (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:25`).

- Chạy thường, RPE 7.5 mm mỗi mét: sai số giữa hai scan khoảng 1.5 mm.
- Trượt hoàn toàn trong 0.5 s ở 0.3 m/s: 150 mm. **Đây** mới là số quyết định.

Cửa sổ rộng $W$ quét tới $\pm W/2$, vậy $W\ge0.30$ m, thay cho 0.5 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:46`). Số ô quét thô giảm $(0.5/0.3)^2=2.8$ lần. Chưa chạy.

```yaml title="ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml"
# [Đề xuất mới - chưa có trong repo gốc]
correlation_search_space_dimension: 0.3   # >= 2 x quãng trượt lớn nhất giữa hai scan
loop_search_maximum_distance: 1.0         # phòng nhỏ: nếu không, mọi ứng viên đều bị coi là "gần"
```

### N1.7.2. Costmap: từ vị trí sang vận tốc

**Mốc**: inflation thuộc khóa học ([mục 05.1](../book/05_planning_control.md#costmap), sửa cho repo A ở [R1.5.2](../repos/01_esp32_4wd_amr_deep_dive.md#roadmap)). Velocity obstacle là phần vượt.

**Tại sao cần.** Costmap là ảnh chụp. Người đi ngang 0.8 m/s, nhanh gấp gần ba lần xe, sẽ ở chỗ khác khi xe tới nơi.

**Dẫn xuất.** Vật ở vị trí tương đối $\mathbf p$ (m), vận tốc tương đối $\mathbf v_{rel}=\mathbf v_{robot}-\mathbf v_{obs}$, tổng bán kính $\rho$. Khoảng cách sau $t$ giây là $|\mathbf p-t\,\mathbf v_{rel}|$. Đặt bằng $\rho$ và bình phương:

$$
|\mathbf v_{rel}|^2t^2-2(\mathbf p\cdot\mathbf v_{rel})\,t+|\mathbf p|^2-\rho^2=0
$$

Có nghiệm $t\ge0$ khi và chỉ khi $\mathbf p\cdot\mathbf v_{rel}>0$ và biệt thức không âm. Tập $\mathbf v_{rel}$ như vậy là một **nón** quanh hướng $\mathbf p$, nửa góc $\arcsin(\rho/|\mathbf p|)$: đó là velocity obstacle. Chọn vận tốc ngoài nón là chắc chắn không va, nếu vật giữ nguyên vận tốc.

Với MPPI không cần dựng nón. Mỗi quỹ đạo mẫu đã có thời gian, chỉ cần tính khoảng cách tới **chỗ vật sẽ ở lúc đó**:

```python title="docs/scripts/amr_upgrades_lab.py"
--8<-- "docs/scripts/amr_upgrades_lab.py:vo"
```

**Kết quả** (người 0.20 m, 0.8 m/s, cắt ngang đường xe 0.30 m/s, 9 thời điểm × 2 seed):

| MPPI thấy | Va chạm | Khoảng hở nhỏ nhất | Thời gian |
|---|---|---|---|
| vị trí hiện tại (costmap) | **17/18** | | 14.2 s |
| vị trí ngoại suy | **0/18** | 55 mm | 15.2 s |

Thời điểm được chọn để va chạm chắc xảy ra nếu xe không phản ứng, và người không né. Ngoài đời tỉ lệ thấp hơn nhiều, nhưng hiệu số là thật.

**Chi phí**: một phép trừ cho mỗi điểm mẫu. **Phần khó** là có được vận tốc vật: phải nhóm điểm LiDAR và theo dõi (Kalman mỗi vật). LiDAR của repo quay cỡ 5 đến 6 Hz, người đi 0.15 m giữa hai vòng.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Đo vận tốc người sai 0.2 m/s. Ngoại suy 2 s thì vị trí sai bao nhiêu, và nên làm gì?</summary>

0.4 m, bằng đúng tổng bán kính 0.38 m: dự đoán ở cuối tầm nhìn gần như vô nghĩa. Nới bán kính theo thời gian, $\rho(t)=\rho_0+k\sigma_vt$, và cắt ngoại suy ở khoảng 1 đến 1.5 s.
</details>

## N1.8. Bộ bám đường: RPP, MPPI, NMPC trên tốc độ bánh {#controllers}

**Mốc**: chọn và chỉnh plugin thuộc khóa học. NMPC đặt ẩn là tốc độ bánh là phần vượt.

**Tại sao cần.** Nav2 giới hạn $v$ và $\omega$ **riêng rẽ**: một hình chữ nhật. Giới hạn thật là của từng bánh:

$$
\Bigl|v\pm\tfrac{\alpha_w}{2}\omega\Bigr|\le r\,\omega_{\max}
$$

một hình **thoi** trong mặt phẳng $(v,\omega)$. Với xe trượt, $\alpha_w=\chi L$ lớn hơn nên hình thoi hẹp hơn. Góc của hình chữ nhật nằm ngoài hình thoi: controller xin một cung, bánh bão hòa, xe đi cung khác.

**Hình dung.** Đổi ẩn. Nếu controller chọn thẳng $\mathbf u=(u_l,u_r)$ thì giới hạn bánh lại là **hình hộp**, còn mô hình trượt chui vào động học qua ma trận ICR.

**Bài toán** với $N=15$ bước, $T=0.1$ s:

$$
\min_{\mathbf u_0\dots\mathbf u_{N-1}}\sum_{k=1}^{N}\|\mathbf x_k-\mathbf x^{ref}_k\|^2_{Q}+\sum_k r\|\mathbf u_k\|^2+r_d\|\mathbf u_k-\mathbf u_{k-1}\|^2
$$

với các ràng buộc

$$
\mathbf x_{k+1}=\mathbf x_k+T\,R\bigl(\theta_k+\tfrac T2\omega_k\bigr)M\mathbf u_k,\qquad|\mathbf u_k|\le u_{\max},\qquad|\mathbf u_k-\mathbf u_{k-1}|\le a_{\max}T
$$

$M$ là ma trận ICR 3 × 2 ở N1.2. $\mathbf x^{ref}_k$ lấy trên đường đi, cách nhau $v_{ref}T$. Giải bằng SQP: tuyến tính hóa quanh nghiệm trước, giải QP bằng ADMM ([mục 05.6](../book/05_planning_control.md#control)), lặp 2 lần, giữ nghiệm cho lần gọi sau.

*Đạo hàm* tính truy hồi, không cần sai phân. Gọi $S_k=\partial\mathbf x_k/\partial\mathbf u$, $\mathbf d_k$ là bước dịch chuyển, $\mathbf d_k^\perp=(-d_y,d_x,0)$:

$$
S_{k+1}=S_k+\mathbf d_k^\perp\,\frac{\partial\theta_k}{\partial\mathbf u},\qquad
S_{k+1}[\mathbf u_k]\mathrel{+}=T\,R\,M+\tfrac T2\,\mathbf d_k^\perp M_{\omega}
$$

$M_\omega$ là hàng cuối của $M$. Vế đầu: đổi hướng ở bước trước làm xoay cả bước này.

```python title="docs/scripts/amr_upgrades_lab.py"
--8<-- "docs/scripts/amr_upgrades_lab.py:nmpc"
```

Cùng lớp `TreadMpc` này chạy cho Mecanum: đầu vào là twist, $M=I$, và $E$ là ma trận 4 × 3 biến twist thành tốc độ mặt bánh ([AMR 2](02_mecanum_wheel_branch.md#nav2)). Ở skid-steer $E=I$.

**So sánh** trên cùng EKF, đường 13.8 m có 6 góc cua bán kính 0.3 m, không trượt bất thường:

| Controller | Lệch đường RMS | Lớn nhất | Thời gian | Mỗi lần gọi (Python, 1 nhân) |
|---|---|---|---|---|
| RPP | 24 mm | 57 mm | 46.8 s | 0.2 ms |
| MPPI, 600 mẫu × 20 bước | 14 | 42 | 48.1 s | 8 ms |
| NMPC | **12** | **31** | 49.6 s | 1.6 ms |

Khi có 3 cú trượt, thứ tự đảo lại: RPP 40 mm, MPPI 41, NMPC 65 (lớn nhất 359 mm). NMPC bám **lịch trình** theo thời gian, nên sau khi bị giữ lại nó cắt góc để đuổi kịp. Muốn dùng thật phải cho tiến độ thành một ẩn tối ưu (MPCC).

**Chọn gì trong Nav2 Humble.** Có sẵn: DWB, RPP, MPPI, Rotation Shim. NMPC phải tự viết plugin. Hành lang trống, máy yếu: giữ RPP. Có người đi lại: MPPI.

```yaml title="ros2_ws/src/amr_bringup/config/nav2_params.yaml"
# [Đề xuất mới - chưa có trong repo gốc] chưa chạy với ROS 2 thật
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      motion_model: "DiffDrive"      # Humble không có mô hình skid-steer: trượt phải xử lý ở odometry và firmware
      time_steps: 40
      model_dt: 0.05                 # không lớn hơn chu kỳ điều khiển
      batch_size: 1000
      vx_max: 0.30
      vx_min: -0.15
      wz_max: 1.0                    # thỏa 0.30 + 0.160 * 1.0 = 0.46 <= 0.55 m/s (pin đầy)
      vx_std: 0.1
      wz_std: 0.4
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"]
```

`wz_max` chọn bằng hình thoi: $v+\frac{\alpha_w}2\omega=0.46$ m/s nằm trong 0.55 m/s lúc pin đầy, nhưng **vượt** 0.33 m/s lúc pin cạn. Hạ `vx_max` xuống 0.20 và `wz_max` xuống 0.8 thì đúng cho cả hai.

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Vì sao cost của MPPI phạt khoảng cách tới đường mạnh hơn (trọng số 60 thay vì 4) trong thí nghiệm này so với mục 05.5?</summary>

Với trọng số nhỏ, tiến độ dọc đường thắng: xe cắt góc cua, lệch 406 mm RMS. Ở mục 05.5 cần dễ dãi để né cột chắn. Trọng số không có giá trị "đúng" chung, nó là câu trả lời cho "được phép rời đường bao xa".
</details>

## N1.9. Thêm từng phần một thì được bao nhiêu (ablation) {#ablation}

**Tại sao cần.** Bật tất cả cùng lúc rồi thấy tốt hơn thì không biết cái nào có ích. Ablation cộng từng thứ một.

**Cách đo.** Vòng kín: controller chỉ thấy pose ước lượng, sai odometry thì xe thật đi sai. Không có LiDAR sửa `map → odom`, để lộ đúng phần odometry. Đường 13.8 m, 6 seed nhiễu cảm biến. Metric theo [`bench_metrics.py`](../scripts/bench_metrics.py): ATE, RPE mỗi mét (ước lượng so với thật), RMS lệch đường (thật so với đường đặt), sai số tại đích.

**Nền bình thường:**

| Cấu hình | ATE (mm) | RPE 1 m (mm) | Lệch đường RMS (mm) | Lớn nhất (mm) | Tại đích (mm) | Thời gian (s) |
|---|---|---|---|---|---|---|
| Baseline: Euler, $L$ hình học, RPP | 2764 | 164 | 1958 | 3764 | 3767 | 46.0 |
| Baseline + một hằng số $\chi$ | 62 | 26 | 51 | 111 | 94 | 46.0 |
| + RK2, gyro | 37 ± 5 | 22 | 32 ± 2 | 86 | 90 | 50.7 |
| + Slip ICR | **12 ± 9** | 2 | 24 ± 3 | 58 | 89 | 46.8 |
| + EKF thích nghi | 11 ± 8 | 2 | 24 ± 3 | 57 | 85 | 46.8 |
| + MPPI | 14 ± 8 | 3 | 14 ± 4 | 42 | 83 | 48.1 |
| + NMPC (thay MPPI) | 13 ± 8 | 1 | **12 ± 5** | 31 | 83 | 49.6 |

**Ba sự cố trượt** (vướng thảm 1 s, vệt nước 3 s, vướng 2 s):

| Cấu hình | ATE (mm) | RPE 1 m (mm) | Lệch đường RMS (mm) | Lớn nhất (mm) | Tại đích (mm) |
|---|---|---|---|---|---|
| Baseline | 3152 | 379 | 1800 | 4909 | 9120 |
| Baseline + một hằng số $\chi$ | 3991 | 350 | 2123 | 5021 | 9245 |
| + RK2, gyro | 228 ± 3 | 73 | 184 ± 4 | 309 | 287 |
| + Slip ICR | 190 ± 8 | 89 | 121 ± 5 | 248 | 233 |
| + EKF thích nghi | **62 ± 16** | 22 | **40 ± 20** | 97 | 52 |
| + MPPI | 55 ± 10 | 20 | 41 ± 6 | 118 | 48 |
| + NMPC (thay MPPI) | 58 ± 14 | 25 | 65 ± 8 | 359 | 96 |

± là độ lệch chuẩn giữa 6 seed. Hai hàng đầu không đổi theo seed vì chỉ dùng encoder. Khoảng 80 mm "tại đích" ở bảng đầu là dung sai dừng 80 mm của bài chạy, không phải sai số.

```bash
python3 docs/scripts/amr_upgrades_lab.py ablation
```

**Đọc bảng thế nào:**

1. **Một hằng số đo trong 10 giây** ăn 98 % sai số nền bình thường. Nhưng gặp trượt thì vô dụng: 3991 mm.
2. **IMU** là khoản đầu tư quan trọng nhất cho nền xấu: 3991 → 228 mm.
3. **ICR** thắng trên nền tốt (37 → 12), **EKF** thắng khi có sự cố (190 → 62). Chúng không thay thế nhau.
4. **MPPI, NMPC** giảm lệch đường, không giảm sai số ước lượng. Làm **sau cùng**.

!!! warning "Đừng suy rộng quá mức"
    Mô phỏng dùng cùng họ mô hình với bộ lọc (Coulomb, phẳng). Xe thật có rung, độ rơ, lốp mòn. Hãy tin **thứ tự** của các hàng hơn là con số tuyệt đối, rồi đo lại bằng [giao thức R1.6](../repos/01_esp32_4wd_amr_deep_dive.md#benchmark).

**Tự kiểm tra**

<details markdown="1">
<summary markdown="span">Ở bảng trượt, "+ một hằng số $\chi$" tệ hơn cả baseline (3991 so với 3152 mm). Có phải $\chi$ gây hại?</summary>

Không. Cả hai đều đã lạc hoàn toàn: chỉ dùng encoder thì một cú trượt xoay xe sai vài chục độ, sau đó sai số do hình dạng đường quyết định. So hai số cỡ mét như vậy không có ý nghĩa. Đây là lý do phải nhìn cả RPE (379 và 350).
</details>

## N1.10. Thứ tự làm trên xe thật {#plan}

| Bước | Việc | File phải sửa trong repo A | Mua thêm | Điều kiện qua bước |
|---|---|---|---|---|
| 0 | Chạy baseline Nav2, ghi rosbag | không | không | đi hết đường, có số ATE |
| 1 | Giới hạn gia tốc, bù pin | `firmware_esp32/src/control_task.cpp`, thêm một chân ADC và cầu chia áp | 2 điện trở | dốc 0.8 m/s² bám dưới 0.1 rad/s |
| 2 | IMU 6 trục, publisher `/imu/data` | `firmware_esp32/src/microros_task.cpp` | IMU | bias đứng yên ổn định 0.05°/s |
| 3 | Hai động cơ, hai driver nữa; ghép chéo | `firmware_esp32/include/pinout.h`, `control_task.cpp` | 2 động cơ, 1 driver | $\chi$ đo lặp lại trong 2 % |
| 4 | Nhận diện ICR từ bag, EKF | node mới trên máy chủ, `PUBLISH_ODOM_TF 0` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:55`) | không | RPE dưới 20 mm/m |
| 5 | MPPI | `ros2_ws/src/amr_bringup/config/nav2_params.yaml` | không | CPU controller dưới 50 % chu kỳ |

Bước 0 là chỗ dừng của khóa học. Từ bước 3 trở đi là một robot khác: cân nhắc [nhánh Mecanum](02_mecanum_wheel_branch.md) **trước khi** mua thêm hai động cơ.

## Nguồn

- Edouard Renard, [ROS 2 Nav2 (Navigation 2 Stack), with SLAM and Navigation](https://www.udemy.com/course/ros2-nav2-stack/), Udemy. Chỉ dùng tên và chủ đề công khai của khóa.
- J. L. Martínez, A. Mandow, J. Morales, S. Pedraza, A. García-Cerezo, *Approximating Kinematics for Tracked Mobile Robots*, IJRR 24(10), 2005: mô hình ICR cho xe trượt.
- A. Mandow và cộng sự, *Experimental Kinematics for Wheeled Skid-Steer Mobile Robots*, IROS 2007.
- P. Fiorini, Z. Shiller, *Motion Planning in Dynamic Environments Using Velocity Obstacles*, IJRR 17(7), 1998.
- J. Borenstein, L. Feng, *Measurement and Correction of Systematic Odometry Errors in Mobile Robots*, 1996; Y. Koren, *Cross-Coupled Biaxial Computer Control*, 1980.
- M. Joseph, P. Pandya, *Finding Response Times in a Real-Time System*, The Computer Journal 29(5), 1986.
- [`nav2_params.yaml`](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml) và [README của MPPI](https://github.com/ros-navigation/navigation2/blob/humble/nav2_mppi_controller/README.md), nhánh `humble`.
