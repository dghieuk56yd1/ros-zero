# Chương 1. Động học vi sai và odometry

!!! abstract "Bước 4/21 · Tầng 2: Chiếc xe đầu tiên"
    - **Cần có trước**: khung tọa độ ở [mục 01.6](01_architecture_dds_tf2.md#tf2), sin, cos, đạo hàm.
    - **Học xong làm được**: từ `/cmd_vel` ra tốc độ hai bánh, từ xung encoder ra vị trí xe, và biết vị trí đó sai cỡ bao nhiêu.
    - **Nối sang bước sau**: ở đây tính được tốc độ bánh **cần có**. Bước 5 làm cho bánh quay đúng tốc độ đó.

Chương này đi từ lệnh vận tốc `/cmd_vel` xuống tốc độ hai bánh, rồi từ xung encoder ngược lên pose trong `/odom`. Sau đó tính độ bất định của pose và hiệu chỉnh hai tham số hình học $r$, $L$. Code gốc để đối chiếu là firmware của repo A (AMR ESP32).

!!! info "Mức kiểm chứng"
    - **Đã chạy**: toàn bộ code và số liệu trong chương ([`ch01_diff_drive.py`](../scripts/ch01_diff_drive.py), 13 test trong [`test_ch01_diff_drive.py`](../scripts/test_ch01_diff_drive.py)). Có một test biên dịch `amr_diff_drive.cpp` gốc bằng g++ trên máy tính và so từng kết quả với code của sách.
    - **Chỉ đọc code**: vòng điều khiển FreeRTOS, phần publish micro-ROS và node Nav2.
    - **Chưa chạy**: ROS 2 và robot thật. Số đo thực địa trong các ví dụ là số giả định, có ghi rõ.

```bash
pip install numpy pytest
python3 docs/scripts/ch01_diff_drive.py
python3 -m pytest -q docs/scripts
```

## 1.1. Ký hiệu, frame và tham số

Robot có hai bánh chủ động đồng trục và các bánh phụ tự do. Hệ tọa độ thuận tay phải, $x$ hướng về trước, $y$ sang trái, $z$ lên trên (REP 103); góc dương là ngược chiều kim đồng hồ.

| Ký hiệu | Ý nghĩa | Đơn vị | Frame |
|---|---|---|---|
| $\{O\}$ | Frame `odom`: cố định với mặt sàn, gốc tại chỗ robot khởi động | | |
| $\{B\}$ | Frame `base_footprint`: gốc tại trung điểm trục bánh | | |
| $x, y, \theta$ | Pose của $\{B\}$, $\theta\in(-\pi,\pi]$ | m, m, rad | $\{O\}$ |
| $v, \omega$ | Vận tốc tiến và vận tốc góc của thân | m/s, rad/s | $\{B\}$ |
| $\omega_l, \omega_r$ | Tốc độ góc bánh trái, phải (dương khi robot tiến) | rad/s | trục bánh |
| $r$ | Bán kính bánh | m | |
| $L$ | Khoảng cách hai điểm tiếp xúc bánh trái và phải | m | |
| $N$ | Số tick encoder mỗi vòng bánh | tick/vòng | |
| $\Delta s_l, \Delta s_r$ | Quãng đường mỗi bánh trong một chu kỳ | m | dọc $x_B$ |
| $\Delta s, \Delta\theta$ | Quãng đường và góc quay của thân trong một chu kỳ | m, rad | $\{B\}$ |
| $\kappa=\omega/v$ | Độ cong quỹ đạo | 1/m | |

Tham số thật của hai robot di động:

| Tham số | Repo A | Repo B |
|---|---|---|
| $r$ | 0.055 m, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:3` | 0.085 m, `_references/sorting-robot-sim/config/robot.yaml:15` |
| $L$ | 0.223 m, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:4` | 0.511 m, `_references/sorting-robot-sim/config/robot.yaml:19` |
| $N$ | 800, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:7` | Không dùng encoder: đọc pose thật từ MuJoCo, `_references/sorting-robot-sim/controller/agv.py:49-52` |

Luồng dữ liệu trong repo A:

```mermaid
flowchart LR
    CMD["/cmd_vel<br/>(v, ω)"] --> KIN["Kẹp v, ω<br/>Động học nghịch<br/>Giới hạn bánh"]
    KIN --> PID["PID<br/>từng bánh<br/>50 Hz"]
    PID --> M["Động cơ"]
    M --> ENC["Encoder"]
    ENC -->|"tốc độ bánh"| PID
    ENC --> OD["Odometry2D<br/>::update"]
    OD --> PUB["/odom, TF<br/>30 Hz"]
```

## 1.2. Động học vi sai và giới hạn tốc độ bánh

### 1.2.1. Bài toán

- **Vào**: $(v,\omega)$ mong muốn trong $\{B\}$ và giới hạn $\omega_{max}$ của mỗi bánh.
- **Ra**: $(\omega_l,\omega_r)$ sao cho $|\omega_l|,|\omega_r|\le\omega_{max}$ và robot vẫn đi đúng cung tròn được yêu cầu.

### 1.2.2. Mô hình toán và dẫn xuất

Giả thiết: thân cứng, bánh **lăn không trượt** và không trượt ngang.

Điểm tiếp xúc bánh trái và phải nằm tại $\mathbf p_l=(0,\,L/2)$ và $\mathbf p_r=(0,\,-L/2)$ trong $\{B\}$. Vận tốc của điểm $\mathbf p=(p_x,p_y)$ gắn với thân là

$$
\mathbf v_p=\begin{bmatrix}v-\omega p_y\\ \omega p_x\end{bmatrix}
$$

nên hai tâm bánh có vận tốc tiến $v_l=v-\omega L/2$ và $v_r=v+\omega L/2$. Lăn không trượt cho $v_l=r\omega_l$, $v_r=r\omega_r$. Suy ra động học nghịch

$$
\begin{bmatrix}\omega_l\\ \omega_r\end{bmatrix}
=\frac1r\begin{bmatrix}1&-L/2\\ 1&L/2\end{bmatrix}
\begin{bmatrix}v\\ \omega\end{bmatrix}
$$

Ma trận này có định thức $L/r^2\ne0$ (đã gồm hệ số $1/r$), nên nghịch đảo được và cho động học thuận

$$
v=\frac r2(\omega_r+\omega_l),\qquad \omega=\frac rL(\omega_r-\omega_l)
$$

**Mệnh đề (giữ độ cong).** Nhân cả hai tốc độ bánh với cùng $\lambda>0$ thì $\kappa$ không đổi.

*Chứng minh.* Động học thuận tuyến tính và thuần nhất, nên $(\lambda\omega_l,\lambda\omega_r)\mapsto(\lambda v,\lambda\omega)$ và $\frac{\lambda\omega}{\lambda v}=\kappa$. $\blacksquare$

Hệ số lớn nhất thỏa giới hạn là

$$
\lambda=\min\!\left(1,\ \frac{\omega_{max}}{\max(|\omega_l|,|\omega_r|)}\right)
$$

Robot đi chậm hơn nhưng vẫn trên cung tròn cũ. Nếu cắt riêng từng bánh, $\kappa$ thay đổi và robot rời khỏi đường đã lập.

### 1.2.3. Mã giả

```text
function WHEEL_COMMAND(v, w):
    wl <- (v - w*L/2) / r
    wr <- (v + w*L/2) / r
    peak <- max(|wl|, |wr|)
    if peak > w_max:
        wl <- wl * w_max / peak
        wr <- wr * w_max / peak
    return wl, wr
```

### 1.2.4. Code chạy được

```python title="docs/scripts/ch01_diff_drive.py"
--8<-- "docs/scripts/ch01_diff_drive.py:kinematics"
```

Bản gốc C++: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:7-33`. Repo B dùng cùng công thức nhưng không giới hạn tốc độ bánh ở bước này: `_references/sorting-robot-sim/controller/agv.py:86-88`.

### 1.2.5. Phân tích

- **Độ phức tạp**: $O(1)$ thời gian và bộ nhớ.
- **Tham số**: $\omega_{max}$ phải thấp hơn tốc độ bánh đạt được khi **có tải và pin yếu**, nếu không PID bão hòa và bánh chậm hơn lệnh. Repo A đặt 15 rad/s (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:22`).
- **Điều kiện thất bại**:
    - **Bộ giới hạn không bao giờ chạy với cấu hình hiện tại của repo A.** Lệnh lớn nhất $(0.40,\ 3.0)$ chỉ cần $\omega_r=13.355<15$ rad/s.
    - **Kẹp $v$ và $\omega$ độc lập** (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:157,158`) xảy ra trước đó và làm đổi độ cong: lệnh $(0.6,\ 1.5)$ thành $(0.4,\ 1.5)$, $\kappa$ từ 2.50 lên 3.75 1/m. Cách sửa: nhân cả $v$ và $\omega$ với $\min(1,\ 0.40/|v|,\ 3.0/|\omega|)$, tức cùng một hệ số cho hai giới hạn thân, `[Đề xuất mới - chưa có trong repo gốc]`.
    - **Vùng chết**: tốc độ đặt dưới 0.1 rad/s bị đưa về 0 (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:160,161`). Khi $v\approx\omega L/2$, bánh phía trong đứng yên và độ cong thực lệch nhẹ so với lệnh.
    - **Trượt bánh** phá vỡ giả thiết lăn không trượt; công thức không tự phát hiện được.

### 1.2.6. Ví dụ tính số

Repo A, lệnh $v=0.2$ m/s, $\omega=0.5$ rad/s:

$$
\begin{aligned}
\omega_l&=\frac{0.2-0.5\cdot0.1115}{0.055}=2.6227\ \text{rad/s}\\
\omega_r&=\frac{0.2+0.5\cdot0.1115}{0.055}=4.6500\ \text{rad/s}
\end{aligned}
$$

Kiểm tra ngược: $v=\frac{0.055}{2}(4.6500+2.6227)=0.2$ m/s, $\omega=\frac{0.055}{0.223}(4.6500-2.6227)=0.5$ rad/s.

Giả sử bánh chỉ đạt 10 rad/s, lệnh $(0.4,\ 3.0)$ cần $(1.191,\ 13.355)$ rad/s:

| Cách xử lý | $\omega_l$ | $\omega_r$ | $v$ (m/s) | $\omega$ (rad/s) | $\kappa$ (1/m) |
|---|---|---|---|---|---|
| Lệnh gốc | 1.191 | 13.355 | 0.4000 | 3.0000 | 7.500 |
| Cùng tỉ lệ, $\lambda=0.7488$ | 0.892 | 10.000 | 0.2995 | 2.2464 | **7.500** |
| Cắt riêng bánh phải | 1.191 | 10.000 | 0.3078 | 2.1726 | 7.060 |

## 1.3. Odometry theo cung tròn

### 1.3.1. Bài toán

- **Vào**: bộ đếm encoder hai bánh tại mỗi chu kỳ, pose trước $(x_k,y_k,\theta_k)$ trong $\{O\}$.
- **Ra**: pose mới $(x_{k+1},y_{k+1},\theta_{k+1})$ trong $\{O\}$.

### 1.3.2. Mô hình toán và dẫn xuất

**Từ tick sang quãng đường.** Với $\Delta n$ là số tick trong chu kỳ:

$$
\Delta s_i=\frac{2\pi r}{N}\,\Delta n_i,\qquad
\Delta s=\frac{\Delta s_r+\Delta s_l}{2},\qquad
\Delta\theta=\frac{\Delta s_r-\Delta s_l}{L}
$$

**Tích phân.** Trong $\{O\}$, robot tuân theo

$$
\dot x=v\cos\theta,\qquad \dot y=v\sin\theta,\qquad \dot\theta=\omega
$$

Giả thiết trong một chu kỳ $\kappa=\omega/v$ không đổi. Khi đó $ds=\frac{\Delta s}{\Delta\theta}\,d\theta$, và với $\Delta\theta\ne0$:

$$
x_{k+1}-x_k=\frac{\Delta s}{\Delta\theta}\int_{\theta_k}^{\theta_k+\Delta\theta}\cos\vartheta\,d\vartheta
=\frac{\Delta s}{\Delta\theta}\big[\sin(\theta_k+\Delta\theta)-\sin\theta_k\big]
$$

$$
y_{k+1}-y_k=-\frac{\Delta s}{\Delta\theta}\big[\cos(\theta_k+\Delta\theta)-\cos\theta_k\big]
$$

Đây là dạng repo A dùng. Nó chia cho $\Delta\theta$ nên cần nhánh riêng khi $|\Delta\theta|<10^{-6}$.

**Dạng dây cung.** Đặt $h=\Delta\theta/2$ và $\operatorname{sinc}h=\frac{\sin h}{h}$. Áp dụng $\sin(a+2h)-\sin a=2\sin h\cos(a+h)$ và $\cos a-\cos(a+2h)=2\sin h\sin(a+h)$:

$$
\boxed{\;
\begin{aligned}
x_{k+1}&=x_k+\Delta s\,\operatorname{sinc}(\tfrac{\Delta\theta}{2})\cos(\theta_k+\tfrac{\Delta\theta}{2})\\
y_{k+1}&=y_k+\Delta s\,\operatorname{sinc}(\tfrac{\Delta\theta}{2})\sin(\theta_k+\tfrac{\Delta\theta}{2})\\
\theta_{k+1}&=\operatorname{wrap}(\theta_k+\Delta\theta)
\end{aligned}\;}
$$

Hai dạng bằng nhau về toán. Dạng dây cung không trừ hai số gần bằng nhau và liên tục tại $\Delta\theta=0$, nên sách dùng dạng này.

**Sai số của cách xấp xỉ.** Viết dịch chuyển một bước dưới dạng số phức $x+iy$:

| Phương pháp | Dịch chuyển một bước | So với cung tròn chính xác |
|---|---|---|
| Cung tròn | $\Delta s\,\operatorname{sinc}(h)\,e^{i(\theta_k+h)}$ | |
| Midpoint | $\Delta s\,e^{i(\theta_k+h)}$ | dài hơn $1/\operatorname{sinc}h\approx1+\Delta\theta^2/24$ lần |
| Euler | $\Delta s\,e^{i\theta_k}$ | dài như midpoint và xoay thêm góc $-\Delta\theta/2$ |

Khi $\Delta s,\Delta\theta$ không đổi qua các bước, các hệ số trên là hằng số nên áp dụng cho cả quãng đường. Gọi $D$ là khoảng cách từ điểm đầu đến điểm cuối, sai số vị trí xấp xỉ:

$$
e_{Euler}\approx D\,\frac{|\Delta\theta|}{2},\qquad e_{midpoint}\approx D\,\frac{\Delta\theta^2}{24}
$$

### 1.3.3. Mã giả

```text
function ODOMETRY_STEP(count_l, count_r):
    dl <- 2*pi*r/N * INT32_DIFF(count_l, prev_l);  prev_l <- count_l
    dr <- 2*pi*r/N * INT32_DIFF(count_r, prev_r);  prev_r <- count_r
    ds     <- (dr + dl) / 2
    dtheta <- (dr - dl) / L
    chord  <- ds * SINC(dtheta/2)
    x      <- x + chord * cos(theta + dtheta/2)
    y      <- y + chord * sin(theta + dtheta/2)
    theta  <- WRAP(theta + dtheta)
```

`INT32_DIFF` trừ theo modulo $2^{32}$ nên vẫn đúng khi bộ đếm tràn một lần giữa hai lần đọc.

### 1.3.4. Code chạy được

```python title="docs/scripts/ch01_diff_drive.py"
--8<-- "docs/scripts/ch01_diff_drive.py:odometry"
```

Các hàm tương ứng trong repo A:

| Việc | Vị trí |
|---|---|
| Hiệu hai bộ đếm, chống tràn | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_quadrature.h:51` |
| Tick sang rad | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_quadrature.h:55` |
| Tích phân cung tròn | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp:49-64` |
| Gọi trong vòng 50 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:119` |
| Ghi vào `/odom`, $q_z=\sin\frac\theta2$, $q_w=\cos\frac\theta2$ | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:231-247` |
| Phát TF `odom` → `base_footprint` | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:256-266` |

Test đối chiếu chạy 5000 bước ngẫu nhiên: code của sách và `Odometry2D` gốc lệch nhau dưới $10^{-9}$ (m và rad).

### 1.3.5. Phân tích

- **Độ phức tạp**: $O(1)$ mỗi chu kỳ. Pose cần `double`: `float` chỉ có khoảng 7 chữ số, cộng bước nhỏ vào tọa độ lớn sẽ mất độ chính xác.
- **Tham số**: tần số lấy mẫu $f$. Cung tròn chỉ cần $\kappa$ gần như không đổi trong $1/f$; Euler còn cần $\Delta\theta$ nhỏ.
- **Pose và `twist` lấy từ hai tín hiệu khác nhau.** Pose của repo A dùng tick thô, còn `twist` dùng tốc độ đã lọc với hệ số 0.5 (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:109`). Vì vậy tích phân `twist` không ra đúng pose; cần pose thì đọc thẳng pose.
- **Điều kiện thất bại**:
    - **Trượt, nhấc bánh, va chạm**: encoder vẫn đếm nhưng thân không đi theo. Sai số ở lại vĩnh viễn trong pose.
    - **Encoder một kênh lấy dấu từ lệnh** (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:237`): khi lệnh đảo chiều mà bánh còn trôi theo chiều cũ, quãng trôi bị ghi ngược dấu. Từ $v=0.2$ m/s với độ giảm tốc giả định $a=1$ m/s², robot trôi $\frac{v^2}{2a}=20$ mm và odometry sai $\frac{v^2}{a}=40$ mm. Dùng đủ hai kênh A/B thì lỗi này biến mất.
    - **Lượng tử hóa**: một cạnh một kênh bằng 2 tick, tức 0.864 mm và 3.87 mrad (0.22°) nếu chỉ một bánh có cạnh. Sai số này bị chặn bởi vài cạnh, không tích lũy theo quãng đường.
    - **Sai $r$, $L$**: tích lũy theo quãng đường và góc quay, xử lý ở [mục 1.5](#calibration).

Pose trong `odom` liên tục nhưng trôi không giới hạn. Theo REP 105, bộ định vị sửa độ trôi bằng TF `map` → `odom` và không ghi đè lên `odom` → `base`.

### 1.3.6. Ví dụ tính số

Repo A, pose đầu $(1.0,\ 2.0,\ 30°)$, một chu kỳ đọc được $\Delta n_l=40$, $\Delta n_r=72$ tick. Một tick ứng với $\frac{2\pi\cdot0.055}{800}=0.4320$ mm.

$$
\begin{aligned}
\Delta s_l&=17.279\ \text{mm},\qquad \Delta s_r=31.102\ \text{mm},\qquad \Delta s=24.190\ \text{mm}\\
\Delta\theta&=\frac{0.031102-0.017279}{0.223}=0.061987\ \text{rad}
\end{aligned}
$$

| Phương pháp | $x$ (m) | $y$ (m) | $\theta$ (rad) |
|---|---|---|---|
| Cung tròn | 1.0205612 | 2.0127365 | 0.5855854 |
| Midpoint | 1.0205645 | 2.0127385 | 0.5855854 |
| Euler | 1.0209494 | 2.0120951 | 0.5855854 |

Sai số tích lũy khi rẽ 90° với bán kính 0.4 m ($v=0.2$ m/s, $\omega=0.5$ rad/s), chỉ tính lỗi của phép tích phân:

| Tần số | Euler | Midpoint | Cung tròn |
|---|---|---|---|
| 50 Hz | 2.830 mm | 0.00236 mm | $<10^{-11}$ mm |
| 10 Hz | 14.332 mm | 0.06052 mm | $<10^{-11}$ mm |
| 5 Hz | 27.772 mm | 0.22724 mm | $<10^{-11}$ mm |

Kiểm tra bằng công thức ở 50 Hz: $D=0.4\sqrt2=0.5657$ m, $\Delta\theta=\frac{\pi/2}{157}=0.0100$ rad, $e_{Euler}\approx0.5657\cdot0.0050=2.83$ mm.

## 1.4. Lan truyền covariance

### 1.4.1. Bài toán

Tính ma trận hiệp phương sai $P\in\mathbb R^{3\times3}$ của sai số pose $(x,y,\theta)$ trong $\{O\}$ sau mỗi bước. Repo A gửi hằng số: $10^{-3}$ m² cho $x,y$ và $10^{-2}$ rad² cho yaw (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:57,58`), dù robot vừa khởi động hay đã chạy 100 m. Phần tính $P$ dưới đây là `[Đề xuất mới - chưa có trong repo gốc]`.

### 1.4.2. Mô hình toán và dẫn xuất

**Mô hình nhiễu.** Quãng đường đo của mỗi bánh có nhiễu trung bình 0, độc lập giữa hai bánh và giữa các bước, phương sai tỉ lệ với quãng đường:

$$
Q=\operatorname{diag}\big(k|\Delta s_l|,\ k|\Delta s_r|\big),\qquad [k]=\text{m}
$$

Phương sai tỉ lệ với quãng đường là điều cần có để kết quả không phụ thuộc cách chia bước: tổng phương sai của $n$ đoạn dài $d/n$ bằng $n\cdot k\frac dn=kd$.

**Tuyến tính hóa.** Đặt $\beta=\theta_k+\frac{\Delta\theta}{2}$, $c=\cos\beta$, $s=\sin\beta$, xấp xỉ $\operatorname{sinc}\approx1$. Đạo hàm theo pose và theo $(\Delta s_l,\Delta s_r)$, với $\frac{\partial\beta}{\partial\Delta s_l}=-\frac1{2L}$, $\frac{\partial\beta}{\partial\Delta s_r}=\frac1{2L}$:

$$
F=\begin{bmatrix}1&0&-\Delta s\,s\\0&1&\Delta s\,c\\0&0&1\end{bmatrix},\qquad
G=\begin{bmatrix}
\frac c2+\frac{\Delta s}{2L}s&\frac c2-\frac{\Delta s}{2L}s\\
\frac s2-\frac{\Delta s}{2L}c&\frac s2+\frac{\Delta s}{2L}c\\
-\frac1L&\frac1L
\end{bmatrix}
$$

Sai số bậc nhất $\mathbf e_{k+1}=F\mathbf e_k+G\mathbf w_k$ với $\mathbf w_k$ độc lập với $\mathbf e_k$, nên

$$
\boxed{P_{k+1}=F P_k F^\top+G Q G^\top}
$$

**Nghiệm đóng khi đi thẳng.** Đi quãng $D$ dọc trục $x$ của $\{O\}$, mỗi mét tạo nhiễu hướng có cường độ $q=\frac{2k}{L^2}$. Nhiễu hướng sinh tại vị trí $u$ gây lệch ngang $(D-u)$ lần nó, vì vậy

$$
\begin{aligned}
P_{\theta\theta}&=qD=\frac{2kD}{L^2},&\qquad
P_{yy}&=\int_0^D q(D-u)^2\,du=\frac{2kD^3}{3L^2}\\
P_{xx}&=\frac{kD}{2},&\qquad
P_{y\theta}&=\int_0^D q(D-u)\,du=\frac{kD^2}{L^2}
\end{aligned}
$$

Độ lệch chuẩn ngang tăng theo $D^{3/2}$, còn dọc chỉ theo $D^{1/2}$: **sai số hướng là nguồn chính của sai số vị trí**.

### 1.4.3. Mã giả

```text
function COVARIANCE_STEP(P, theta, dl, dr):        # call before theta is updated
    ds, dtheta <- (dr + dl)/2, (dr - dl)/L
    build F, G at heading theta + dtheta/2
    Q <- diag(k*|dl|, k*|dr|)
    return F*P*F^T + G*Q*G^T
```

### 1.4.4. Code chạy được

```python title="docs/scripts/ch01_diff_drive.py"
--8<-- "docs/scripts/ch01_diff_drive.py:covariance"
```

Trong `nav_msgs/msg/Odometry`, `pose.covariance` là ma trận $6\times6$ xếp theo hàng với thứ tự $(x,y,z,roll,pitch,yaw)$:

| Phần tử | $P_{xx}$ | $P_{xy}$ | $P_{x\theta}$ | $P_{yy}$ | $P_{y\theta}$ | $P_{\theta\theta}$ |
|---|---|---|---|---|---|---|
| Chỉ số | 0 | 1 và 6 | 5 và 30 | 7 | 11 và 31 | 35 |

Repo A chỉ điền đường chéo: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:99-101`.

### 1.4.5. Phân tích

- **Độ phức tạp**: $O(1)$, vài chục phép nhân mỗi chu kỳ.
- **Tham số $k$**: phải đo trên robot. Chạy thẳng quãng $D$ nhiều lần **sau khi hiệu chỉnh $r$, $L$**, đo hướng thật ở cuối, lấy phương sai mẫu của sai số hướng rồi tính

    $$
    \hat k=\frac{L^2}{2D}\,\widehat{\operatorname{Var}}(e_\theta)
    $$

- **Điều kiện thất bại**:
    - Sai số hệ thống ($r$, $L$ sai) không phải nhiễu trung bình 0. $P$ không bao phủ được nó.
    - Trượt lớn hoặc va chạm nằm ngoài mô hình; $P$ sẽ nhỏ hơn sai số thật.
    - Khi $\sqrt{P_{\theta\theta}}$ lớn (cỡ 0.5 rad trở lên), tuyến tính hóa sai rõ rệt: với sai số hướng Gauss $e$, $\mathbb E[\cos e]=e^{-P_{\theta\theta}/2}\approx0.88$ thay vì 1.

### 1.4.6. Ví dụ tính số

Giả định $k=10^{-5}$ m (chưa đo trên robot), repo A đi thẳng $D=2$ m, chia 500 bước. Monte Carlo dùng 20 000 mẫu.

| Độ lệch chuẩn | Công thức đóng | Lan truyền $P$ | Monte Carlo |
|---|---|---|---|
| Dọc $\sqrt{P_{xx}}$ | 3.162 mm | 3.162 mm | 3.199 mm |
| Ngang $\sqrt{P_{yy}}$ | 32.75 mm | 32.75 mm | 32.77 mm |
| Hướng $\sqrt{P_{\theta\theta}}$ | 1.625° | 1.625° | 1.625° |

So với hằng số của repo A, tức 31.6 mm và 5.73°: với $k$ giả định này, độ lệch ngang vượt hằng số sau **1.95 m**, còn độ lệch hướng phải tới **24.9 m**. Hằng số cố định vì vậy quá bi quan lúc mới chạy và quá lạc quan về sau.

## 1.5. Hiệu chỉnh bán kính bánh và khoảng cách bánh {#calibration}

### 1.5.1. Bài toán

Tìm $r$ và $L$ thật từ hai phép đo đơn giản: đi thẳng một đoạn đo bằng thước và quay tại chỗ một số vòng đếm được.

### 1.5.2. Mô hình toán và dẫn xuất

Ký hiệu: chỉ số *old* là giá trị đang nạp trong firmware, $\phi$ là góc quay thật của bánh (rad), encoder đo đúng $\phi$.

**Bán kính.** Đi thẳng, odometry báo $d_{odom}=r_{old}\phi$, thước đo được $d_{true}=r\phi$. Chia hai vế:

$$
\boxed{r=r_{old}\,\frac{d_{true}}{d_{odom}}}
$$

**Khoảng cách bánh.** Quay tại chỗ, hai bánh quay $\mp\phi$. Odometry báo $\theta_{odom}=\frac{2r_{fw}\phi}{L_{old}}$, góc thật là $\theta_{true}=\frac{2r\phi}{L}$, với $r_{fw}$ là bán kính firmware dùng lúc quay:

$$
\boxed{L=L_{old}\,\frac{\theta_{odom}}{\theta_{true}}\cdot\frac{r}{r_{fw}}}
$$

Nếu đã nạp $r$ mới **trước** khi quay thì $r_{fw}=r$ và hệ số cuối bằng 1. Đó là lý do phải hiệu chỉnh bán kính trước.

**Hai bánh không bằng nhau.** Nếu $r_r\ne r_l$, robot đi cung tròn trong khi odometry báo đi thẳng. Đo điểm cuối $(d,y)$ trong frame xuất phát. Góc dây cung bằng nửa góc quay. Với $\ell$ là chiều dài cung (m) và $\epsilon$ là độ lệch bán kính tương đối:

$$
\begin{aligned}
\Delta\theta&=2\operatorname{atan2}(y,d),&\qquad
\ell&=\frac{\sqrt{d^2+y^2}}{\operatorname{sinc}(\Delta\theta/2)}\\
\epsilon&=\frac{r_r-r_l}{r_r+r_l}=\frac{L\,\Delta\theta}{2\ell},&\qquad
\frac{r_r}{r_l}&=\frac{1+\epsilon}{1-\epsilon}
\end{aligned}
$$

### 1.5.3. Mã giả

```text
procedure CALIBRATE:
    drive straight, stop;  r <- r_old * d_true / d_odom
    flash r, restart odometry
    spin in place n full turns;  L <- L_old * |yaw_odom| / (2*pi*n)
    flash L
    drive straight again;  if the sideways drift y is significant: compute r_r / r_l
    repeat each measurement in both directions and average
```

### 1.5.4. Code chạy được

```python title="docs/scripts/ch01_diff_drive.py"
--8<-- "docs/scripts/ch01_diff_drive.py:calibration"
```

Bản gốc: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/calibrate_odom.py:70-82`. Script này cộng dồn góc theo từng mẫu (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/calibrate_odom.py:53`) nên đếm được nhiều vòng. Hiệu chỉnh $r_r/r_l$ là `[Đề xuất mới - chưa có trong repo gốc]`: firmware chỉ có một `WHEEL_RADIUS_M` cho cả hai bánh.

### 1.5.5. Phân tích

- **Độ phức tạp**: $O(1)$ cho phép tính, $O(n)$ để cộng dồn góc qua $n$ mẫu `/odom`.
- **Chọn phép đo**: sai số tương đối của $r$ là $\frac{\delta d}{d}$, của $L$ là $\frac{\delta\theta}{\theta}$. Đo lệch 5 mm trên 5 m là 0.1 %; lệch 2° trên 5 vòng (1800°) cũng khoảng 0.1 %. Đi càng dài, quay càng nhiều vòng thì càng chính xác.
- **Điều kiện thất bại**:
    - **Quay khi firmware còn $r$ cũ** rồi áp công thức rút gọn: $L$ sai đúng bằng tỉ lệ $r/r_{old}$.
    - **Áp dụng ngược tỉ lệ.** Website tham chiếu nêu ví dụ lệnh 5 m, đi thật 4.8 m và nhân bán kính với $5/4.8$ (`_references/ros2-zero-to-robot/18-sim-to-real.html`, mục 18.5). Theo dẫn xuất trên, hệ số đúng là $4.8/5=0.96$. Dùng hệ số ngược làm odometry từ dài hơn thực tế 4.2 % thành 8.5 %.
    - **Đặt lệch hướng ban đầu**: lệch 1° cho độ lệch ngang 52 mm sau 3 m, dễ nhầm với $r_r\ne r_l$. Phân biệt bằng cách đo $y$ ở hai quãng đường: do đặt lệch thì $y\propto d$, do khác bán kính thì $y\propto d^2$.
    - **Trượt khi quay tại chỗ** bị tính lẫn vào $L$, nên $L$ thu được là giá trị hiệu dụng cho đúng loại sàn đã đo.
    - Quên sửa URDF: $r$, $L$ còn nằm ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:4,5`.

Muốn tách sai số do $L$ và do hai bánh khác bán kính một cách chặt chẽ hơn, dùng UMBmark (Borenstein và Feng): chạy hình vuông theo cả hai chiều rồi so các cụm điểm cuối.

### 1.5.6. Ví dụ tính số

Số đo giả định, tham số cũ $r=0.055$ m, $L=0.223$ m.

1. Đi thẳng: odometry báo 2.00 m, thước đo 1.94 m.

    $$r=0.055\cdot\frac{1.94}{2.00}=0.05335\ \text{m}$$

2. Quay thật 5 vòng, odometry báo 5.2 vòng:

    | Lúc quay, firmware dùng | $L$ |
    |---|---|
    | $r$ mới, 0.05335 m | $0.223\cdot\frac{5.2}{5}=0.23192$ m |
    | $r$ cũ, 0.055 m | $0.223\cdot\frac{5.2}{5}\cdot0.97=0.22496$ m |

3. Chạy lại, sau 3 m robot lệch trái 0.10 m trong khi odometry báo thẳng: $\frac{r_r}{r_l}=1.00496$, tức bánh phải lớn hơn khoảng 0.5 %. Ví dụ này dùng $L=0.223$ m.

Vì sao 0.5 % đáng quan tâm: với chênh lệch 1 %, sau 5 m robot đã quay 12.8° và lệch ngang 0.558 m.

## 1.6. Tổng kết đối chiếu với repo A

| Chủ đề | Hiện trạng | Đề xuất |
|---|---|---|
| Tích phân pose | Cung tròn, đúng; có nhánh midpoint cho góc rất nhỏ | Giữ nguyên |
| Chiều quay bánh | Suy từ lệnh (encoder một kênh) | Bật chế độ hai kênh A/B đã có trong firmware: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:273-281`. Cần dây kênh B hoạt động |
| Giới hạn tốc độ | Cùng tỉ lệ cho hai bánh, nhưng $v,\omega$ bị kẹp riêng trước đó | Co $v,\omega$ theo cùng một hệ số `[Đề xuất mới - chưa có trong repo gốc]` |
| Covariance | Hằng số | Lan truyền $P$, đo $k$ trên robot `[Đề xuất mới - chưa có trong repo gốc]` |
| Bán kính bánh | Một giá trị chung | Tách $r_l$, $r_r$ nếu đo thấy lệch `[Đề xuất mới - chưa có trong repo gốc]` |

## Nguồn

- J. Borenstein, L. Feng, "Measurement and Correction of Systematic Odometry Errors in Mobile Robots", *IEEE Transactions on Robotics and Automation*, 12(5), 1996, [doi:10.1109/70.544770](https://doi.org/10.1109/70.544770). Sách chỉ đọc phần tóm tắt, chưa đọc toàn văn.
- [REP 105](https://reps.openrobotics.org/rep-0105/): quan hệ `map`, `odom`, `base_link`.
- [`nav_msgs/msg/Odometry` (Humble)](https://docs.ros.org/en/humble/p/nav_msgs/interfaces/msg/Odometry.html).
- Pouya Mansournia, [ROS2 Zero to Robot](https://pouya-mansournia.github.io/ros2-zero-to-robot/), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): ví dụ 5 m và 4.8 m ở mục 1.5.5, đã sửa lại chiều của hệ số.
