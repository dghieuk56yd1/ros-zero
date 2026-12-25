# Chương 1. Động học vi sai và odometry

!!! abstract "Bước 5/22 · Tầng 2: Chiếc xe đầu tiên"
    - **Cần có trước**: khung tọa độ ở [mục 01.6](01_architecture_dds_tf2.md#tf2), sin, cos, đạo hàm.
    - **Học xong làm được**: từ `/cmd_vel` ra tốc độ hai bánh, từ xung encoder ra vị trí xe, và biết vị trí đó sai cỡ bao nhiêu.
    - **Nối sang bước sau**: ở đây tính được tốc độ bánh **cần có**. Bước 6 làm cho bánh quay đúng tốc độ đó.
    - **Đọc lần đầu**: ở mỗi mục, đọc *Tại sao cần*, *Hình dung*, *Ví dụ tính số* và *Tự kiểm tra* trước. Phần dẫn xuất và phân tích để lượt hai.

Chương này đi từ lệnh vận tốc `/cmd_vel` xuống tốc độ hai bánh, rồi từ xung encoder ngược lên pose trong `/odom`. Sau đó tính độ bất định của pose và hiệu chỉnh hai tham số hình học $r$, $L$. Code gốc để đối chiếu là firmware của repo A (AMR ESP32).

!!! info "Mức kiểm chứng"
    - **Đã chạy**: toàn bộ code và số liệu trong chương ([`ch01_diff_drive.py`](../scripts/ch01_diff_drive.py), 13 test trong [`test_ch01_diff_drive.py`](../scripts/test_ch01_diff_drive.py)). Có một test biên dịch `amr_diff_drive.cpp` gốc bằng g++ trên máy tính và so từng kết quả với code của sách. Số trong các bước tính tay và phần tự kiểm tra: [`test_tier2_examples.py`](../scripts/test_tier2_examples.py).
    - **Chỉ đọc code**: vòng điều khiển FreeRTOS, phần publish micro-ROS và node Nav2.
    - **Chưa chạy**: ROS 2 và robot thật. Số đo thực địa trong các ví dụ là số giả định, có ghi rõ.

```bash
pip install numpy pytest
python3 docs/scripts/ch01_diff_drive.py
python3 -m pytest -q docs/scripts
```

## 1.1. Ký hiệu, frame và tham số

Robot có hai bánh chủ động đồng trục và các bánh phụ tự do. Hệ tọa độ thuận tay phải, $x$ hướng về trước, $y$ sang trái, $z$ lên trên (REP 103); góc dương là ngược chiều kim đồng hồ.

??? note "Ôn nhanh: radian, sin và cos, đạo hàm, tích phân"
    - **Radian** đo góc bằng độ dài cung chia bán kính. Bánh bán kính $r$ quay góc $\phi$ (rad) thì lăn được $r\phi$ mét. Vì vậy $v=r\omega$ chỉ đúng khi $\omega$ tính bằng rad/s. $\pi$ rad $=180°$, 1 rad $\approx57.3°$.
    - **sin và cos** tách một bước đi thành hai phần. Đi 1 m theo hướng 30° là đi $\cos30°=0.866$ m theo $x$ và $\sin30°=0.5$ m theo $y$.
    - **Đạo hàm** $\dot x$ là tốc độ thay đổi của $x$ theo thời gian. $x$ tính bằng m thì $\dot x$ tính bằng m/s.
    - **Tích phân** đi chiều ngược lại: biết tốc độ, cộng dồn rất nhiều mẩu nhỏ để ra quãng đường. Odometry chính là phép cộng dồn này.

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

#### Tại sao cần

Nav2, tay cầm hay bàn phím chỉ nói ở mức **thân xe**: "tiến 0.2 m/s, vừa đi vừa xoay 0.5 rad/s". Động cơ chỉ hiểu ở mức **bánh xe**: "quay 2.6 rad/s". Không có phép đổi giữa hai mức thì không ra được lệnh cho động cơ.

Chiều ngược lại cũng cần: encoder đo hai bánh, còn người dùng muốn biết **thân xe** đang chạy nhanh bao nhiêu.

#### Hình dung

Hai người khiêng một cây đòn đi vòng cua. Người phía ngoài phải đi nhanh hơn vì cung của họ dài hơn. Hai bánh xe cũng vậy, và cây đòn chính là trục bánh dài $L$.

- Phần $v$ chia đều: hai bánh nhanh như nhau.
- Phần $\omega$ chia ngược dấu: một bánh thêm bao nhiêu, bánh kia bớt bấy nhiêu.

```mermaid
flowchart LR
    V["v: tiến"] -->|"+v"| LW["Bánh trái<br/>v − ωL/2"]
    V -->|"+v"| RW["Bánh phải<br/>v + ωL/2"]
    W["ω: xoay trái"] -->|"− ωL/2"| LW
    W -->|"+ ωL/2"| RW
    LW -->|"chia r"| L2["ω_l (rad/s)"]
    RW -->|"chia r"| R2["ω_r (rad/s)"]
```

Bốn kiểu chạy của repo A, tính bằng đúng sơ đồ trên:

| Lệnh | $v$ (m/s) | $\omega$ (rad/s) | $\omega_l$ (rad/s) | $\omega_r$ (rad/s) |
|---|---|---|---|---|
| Đi thẳng | 0.2 | 0 | 3.636 | 3.636 |
| Xoay tại chỗ sang trái | 0 | 1 | −2.027 | 2.027 |
| Rẽ trái | 0.2 | 0.5 | 2.623 | 4.650 |
| Bánh trái đứng yên | 0.2 | 1.794 | 0 | 7.273 |

#### Vào và ra

- **Vào**: $(v,\omega)$ mong muốn trong $\{B\}$ và giới hạn $\omega_{max}$ của mỗi bánh.
- **Ra**: $(\omega_l,\omega_r)$ sao cho $|\omega_l|,|\omega_r|\le\omega_{max}$ và robot vẫn đi đúng cung tròn được yêu cầu.

### 1.2.2. Mô hình toán và dẫn xuất

Giả thiết: thân cứng, bánh **lăn không trượt** và không trượt ngang.

**Bước 1. Vị trí hai bánh.** Điểm tiếp xúc bánh trái và phải nằm tại $\mathbf p_l=(0,\,L/2)$ và $\mathbf p_r=(0,\,-L/2)$ trong $\{B\}$. Dấu của $p_y$ là chỗ duy nhất phân biệt trái với phải.

**Bước 2. Vận tốc của một điểm gắn với thân.** Mọi điểm đều có vận tốc tiến $(v,0)$ của thân. Khi thân xoay $\omega$, điểm $\mathbf p=(p_x,p_y)$ chạy thêm theo hướng vuông góc với cánh tay đòn $\mathbf p$, nhanh $\omega|\mathbf p|$. Xoay $\mathbf p$ đi 90° ngược chiều kim đồng hồ được $(-p_y,\,p_x)$, nên phần thêm là $\omega(-p_y,\,p_x)$. Cộng hai phần:

$$
\mathbf v_p=\begin{bmatrix}v-\omega p_y\\ \omega p_x\end{bmatrix}
$$

**Bước 3. Thay vị trí bánh vào.** Với $p_x=0$, thành phần ngang bằng 0. Thành phần tiến là $v_l=v-\omega L/2$ và $v_r=v+\omega L/2$. Kiểm tra bằng trực giác: rẽ trái là $\omega>0$, bánh trái nằm phía trong nên phải chậm hơn. Đúng dấu.

**Bước 4. Đổi mét mỗi giây sang vòng quay.** Lăn không trượt cho $v_l=r\omega_l$, $v_r=r\omega_r$. Chia hai vế cho $r$ được **động học nghịch** (từ thân xuống bánh):

$$
\begin{bmatrix}\omega_l\\ \omega_r\end{bmatrix}
=\frac1r\begin{bmatrix}1&-L/2\\ 1&L/2\end{bmatrix}
\begin{bmatrix}v\\ \omega\end{bmatrix}
$$

**Bước 5. Đi ngược lại.** Cộng $r\omega_l=v-\omega L/2$ với $r\omega_r=v+\omega L/2$ thì $\omega$ triệt tiêu, còn $r(\omega_l+\omega_r)=2v$. Trừ hai phương trình thì $v$ triệt tiêu, còn $r(\omega_r-\omega_l)=\omega L$. Đó là **động học thuận**: $v$ là **trung bình**, $\omega$ là **hiệu** của hai bánh. Cách này luôn làm được vì ma trận trên có định thức $L/r^2\ne0$ (đã gồm hệ số $1/r$):

$$
v=\frac r2(\omega_r+\omega_l),\qquad \omega=\frac rL(\omega_r-\omega_l)
$$

**Mệnh đề (giữ độ cong).** Nhân cả hai tốc độ bánh với cùng $\lambda>0$ thì $\kappa$ không đổi.

*Chứng minh.* Động học thuận tuyến tính và thuần nhất, nên $(\lambda\omega_l,\lambda\omega_r)\mapsto(\lambda v,\lambda\omega)$ và $\frac{\lambda\omega}{\lambda v}=\kappa$. $\blacksquare$

$\kappa=\omega/v$ là độ cong, nghịch đảo của bán kính cua $R=v/\omega$. Giữ $\kappa$ nghĩa là giữ nguyên vòng cua trên mặt sàn, chỉ đi chậm lại.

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

Kiểm tra bằng hình học: bán kính cua $R=\frac{0.2}{0.5}=0.4$ m. Bánh trái chạy vòng tròn bán kính $0.4-0.1115=0.2885$ m, nên nhanh $0.2885\cdot0.5=0.14425$ m/s, tức $\frac{0.14425}{0.055}=2.6227$ rad/s. Trùng với kết quả trên.

Giả sử bánh chỉ đạt 10 rad/s, lệnh $(0.4,\ 3.0)$ cần $(1.191,\ 13.355)$ rad/s:

| Cách xử lý | $\omega_l$ | $\omega_r$ | $v$ (m/s) | $\omega$ (rad/s) | $\kappa$ (1/m) |
|---|---|---|---|---|---|
| Lệnh gốc | 1.191 | 13.355 | 0.4000 | 3.0000 | 7.500 |
| Cùng tỉ lệ, $\lambda=0.7488$ | 0.892 | 10.000 | 0.2995 | 2.2464 | **7.500** |
| Cắt riêng bánh phải | 1.191 | 10.000 | 0.3078 | 2.1726 | 7.060 |

### 1.2.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Lệnh đi thẳng mà xe xoay tại chỗ | Hai động cơ lắp đối xứng gương, cùng một chiều điện thì một bánh quay lùi | Cờ đảo chiều từng bánh. Repo A: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:9,10` |
| $\omega>0$ mà xe xoay sang phải | Đổi chỗ dây hai bánh, hoặc sai dấu $\pm\omega L/2$ | Gửi $(0,\ 1)$: bánh **phải** phải quay tới |
| Xoay nhanh gấp đôi hoặc bằng nửa lệnh | Nhầm $L$ với $L/2$, hoặc nhầm $r$ với đường kính | Kê bánh, gửi $v=0.2$ m/s: mỗi bánh phải quay 34.7 vòng/phút |
| Tốc độ sai khoảng 57 lần | Đưa độ vào chỗ của radian | $\omega$ trong `/cmd_vel` luôn là rad/s |
| Xoay luôn thiếu một ít, đi thẳng thì đúng | $L$ đo theo mép ngoài bánh, hoặc bánh trượt ngang khi xoay | $L$ là khoảng cách hai **điểm tiếp xúc**; đo lại theo [mục 1.5](#calibration) |

### 1.2.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Encoder báo bánh trái 3 rad/s, bánh phải 5 rad/s. Xe đang làm gì?</summary>

$v=\frac{0.055}{2}(5+3)=0.22$ m/s, $\omega=\frac{0.055}{0.223}(5-3)=0.493$ rad/s. Xe tiến và rẽ trái, bán kính cua $R=\frac{0.22}{0.493}=0.446$ m.
</details>

<details markdown="1">
<summary markdown="span">2. Muốn xe xoay quanh đúng bánh trái (bánh trái đứng yên) khi v = 0.2 m/s thì ω bằng bao nhiêu?</summary>

Cần $v-\omega\frac L2=0$, nên $\omega=\frac{2v}{L}=\frac{0.4}{0.223}=1.794$ rad/s. Bánh phải khi đó chạy $\frac{2v}{r}=7.27$ rad/s, gấp đôi lúc đi thẳng.
</details>

<details markdown="1">
<summary markdown="span">3. Lệnh (0.4 m/s, −3.0 rad/s), bánh chỉ đạt 10 rad/s. Hai bánh nhận tốc độ nào?</summary>

Dấu âm là rẽ phải, nên bánh trái nhanh hơn: $(13.355,\ 1.191)$ rad/s. Nhân cả hai với $\frac{10}{13.355}=0.7488$ được $(10.000,\ 0.892)$. Đây là ảnh gương của bảng ở mục 1.2.6.
</details>

<details markdown="1">
<summary markdown="span">4. Chạy lùi mà ω vẫn dương, ví dụ (−0.2, 0.5). Bánh nào quay nhanh hơn?</summary>

$\omega_l=\frac{-0.2-0.05575}{0.055}=-4.65$, $\omega_r=\frac{-0.2+0.05575}{0.055}=-2.62$ rad/s. Bánh trái quay lùi nhanh hơn. Mũi xe vẫn xoay ngược chiều kim đồng hồ, đúng nghĩa của $\omega>0$: dấu của $\omega$ nói về **hướng mũi xe**, không nói về bên mà xe đi tới.
</details>

## 1.3. Odometry theo cung tròn

### 1.3.1. Bài toán

#### Tại sao cần

Trong nhà không có GPS. Vòng quét LiDAR của repo A chỉ tới 4.8 lần mỗi giây, còn bộ điều khiển cần biết vị trí đều đặn hơn nhiều. Encoder thì luôn có mặt, 50 lần mỗi giây, không cần nhìn thấy gì.

Odometry là nguồn vị trí **mượt và liên tục** đó. Khử méo LiDAR ([Bước 7](03_lidar_deskew.md)), AMCL ([Bước 8](04_amcl.md)) và Nav2 đều đứng trên nó.

#### Hình dung

Bạn nhắm mắt đi trong phòng và chỉ đếm bước của hai chân. Mỗi lần đếm, bạn ghép thêm **một mẩu đường ray cong rất ngắn** vào cuối đoạn ray đã có. Mẩu ray có chiều dài $\Delta s$ và uốn góc $\Delta\theta$.

- Ghép càng nhiều mẩu thì sai số của từng mẩu càng cộng dồn. Odometry vì vậy **luôn trôi**.
- Đặt mẩu ray theo hướng nào mới đúng? Theo hướng lúc **bắt đầu** là cách Euler, hơi lệch. Theo hướng ở **giữa** mẩu thì đúng.

```mermaid
flowchart LR
    T["Tick mới<br/>Δn_l, Δn_r"] --> S["Quãng mỗi bánh<br/>Δs_l, Δs_r"]
    S -->|"trung bình"| DS["Δs: dài bao nhiêu"]
    S -->|"hiệu chia L"| DT["Δθ: uốn bao nhiêu"]
    DS --> A["Ghép một mẩu cung<br/>vào pose cũ"]
    DT --> A
    A --> P["Pose mới<br/>x, y, θ"]
    P -->|"20 ms sau"| A
```

#### Vào và ra

- **Vào**: bộ đếm encoder hai bánh tại mỗi chu kỳ, pose trước $(x_k,y_k,\theta_k)$ trong $\{O\}$.
- **Ra**: pose mới $(x_{k+1},y_{k+1},\theta_{k+1})$ trong $\{O\}$.

### 1.3.2. Mô hình toán và dẫn xuất

**Từ tick sang quãng đường.** Với $\Delta n$ là số tick trong chu kỳ:

$$
\Delta s_i=\frac{2\pi r}{N}\,\Delta n_i,\qquad
\Delta s=\frac{\Delta s_r+\Delta s_l}{2},\qquad
\Delta\theta=\frac{\Delta s_r-\Delta s_l}{L}
$$

- $\frac{2\pi}{N}$ đổi tick sang radian, nhân $r$ đổi radian sang mét.
- Hai công thức sau chính là động học thuận ở mục 1.2.2, nhân cả hai vế với thời gian của chu kỳ: $v$ thành $\Delta s$, $\omega$ thành $\Delta\theta$.

**Tích phân.** Trong $\{O\}$, robot tuân theo

$$
\dot x=v\cos\theta,\qquad \dot y=v\sin\theta,\qquad \dot\theta=\omega
$$

Đọc là: xe đi theo hướng mũi xe $\theta$, nên tốc độ $v$ tách thành phần $x$ và phần $y$.

Giả thiết trong một chu kỳ $\kappa=\omega/v$ không đổi, tức mẩu đường là một cung tròn bán kính $R=\frac{\Delta s}{\Delta\theta}$. Quay thêm $d\theta$ thì đi thêm $ds=R\,d\theta$, nên có thể cộng dồn theo góc thay vì theo thời gian. Tích phân của $\cos$ là $\sin$, của $\sin$ là $-\cos$. Với $\Delta\theta\ne0$:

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

Đọc từng mảnh của công thức trong khung:

| Mảnh | Nghĩa hình học |
|---|---|
| $\Delta s$ | Chiều dài đi **dọc theo cung** |
| $\operatorname{sinc}\frac{\Delta\theta}2$ | Tỉ số dây cung trên cung. Dây cung dài $2R\sin\frac{\Delta\theta}2$, luôn ngắn hơn cung một chút |
| $\theta_k+\frac{\Delta\theta}2$ | Hướng của dây cung: đúng bằng hướng xe ở **giữa** cung |
| $\operatorname{wrap}$ | Đưa góc về $(-\pi,\pi]$, vì 181° và −179° là cùng một hướng |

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

Tính tay theo công thức trong khung:

1. Nửa góc: $h=\frac{0.061987}{2}=0.030993$ rad, $\operatorname{sinc}h=0.99984$. Dây cung dài $24.190\cdot0.99984=24.186$ mm.
2. Hướng dây cung: $30°=0.523599$ rad, cộng $h$ được $0.554592$ rad (31.78°).
3. $x=1+0.024186\cos31.78°=1+0.020561$ m, $y=2+0.024186\sin31.78°=2+0.012736$ m.
4. $\theta=0.523599+0.061987=0.585585$ rad (33.55°).

So ba cách tích phân:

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

### 1.3.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Quãng đường sai đúng 2 hoặc 4 lần | Nhầm **xung** (PPR), **cạnh** và **tick**. Encoder 200 xung cho 800 tick/vòng khi đọc đủ bốn cạnh của hai kênh | Quay bánh bằng tay đúng 1 vòng, bộ đếm phải đổi đúng $N$ |
| Pose cong nhẹ so với đường thật dù $r$, $L$ đúng | Cập nhật $\theta$ **trước** rồi mới tính $x,y$ | Với cua 90° ở 50 Hz trong ví dụ trên, lỗi này gây lệch 5.7 mm |
| Bộ điều khiển đột ngột quay cả vòng | Lấy hiệu hai góc mà quên $\operatorname{wrap}$: $179°-(-179°)$ ra 358° thay vì −2° | Mọi phép trừ góc đều phải qua $\operatorname{wrap}$ |
| Pose nhảy vọt sau khi chạy rất lâu | Bộ đếm `int32` tràn, trừ bằng số thực | Trừ theo modulo $2^{32}$ như `INT32_DIFF` |
| `/odom` nhảy khi AMCL sửa vị trí | Ghi vị trí đã sửa đè vào `odom` | Phần sửa phải nằm ở TF `map` → `odom` |

### 1.3.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Cả hai bánh của repo A tăng 800 tick. Xe đi được bao xa, xoay bao nhiêu?</summary>

800 tick là đúng một vòng bánh: $2\pi\cdot0.055=0.3456$ m. Hai bánh bằng nhau nên $\Delta\theta=0$. Dạng gốc của repo A chia cho 0 ở đây, nên nó cần nhánh riêng; dạng dây cung thì không.
</details>

<details markdown="1">
<summary markdown="span">2. Bánh trái −100 tick, bánh phải +100 tick. Pose đổi thế nào?</summary>

$\Delta s=0$ nên $x,y$ giữ nguyên. $\Delta\theta=\frac{200\cdot0.43197\ \text{mm}}{223\ \text{mm}}=0.3874$ rad $=22.2°$. Xe xoay tại chỗ sang trái.
</details>

<details markdown="1">
<summary markdown="span">3. Bộ đếm lần trước là 2147483640, lần này là −2147483646. Bánh đã đi mấy tick?</summary>

10 tick tiến. Bộ đếm vượt 2147483647 rồi nhảy về −2147483648. Hiệu thường là $-4294967286$; cộng $2^{32}=4294967296$ được 10.
</details>

<details markdown="1">
<summary markdown="span">4. Xe chạy một hình vuông kín. Odometry báo về đúng gốc, thước đo thấy lệch 10 cm. Lỗi nằm ở phép tích phân hay ở dữ liệu vào?</summary>

Ở dữ liệu vào. Phép cung tròn gần như chính xác tuyệt đối (bảng ở mục 1.3.6). Odometry "tin" là mình về gốc vì $r$, $L$ sai hoặc bánh trượt, những thứ nó không thể tự biết. Xử lý bằng [hiệu chỉnh](#calibration), hoặc bằng cảm biến nhìn ra ngoài như LiDAR.
</details>

## 1.4. Lan truyền covariance

### 1.4.1. Bài toán

#### Tại sao cần

Odometry nói xe ở $x=2.00$ m, LiDAR nói $x=2.05$ m. Tin ai? Nếu odometry đang sai cỡ 3 mm thì nên nghi LiDAR. Nếu odometry đang sai cỡ 10 cm thì nên nghe LiDAR.

Vì vậy một pose không kèm **độ sai dự kiến** thì gần như vô dụng với bộ lọc phía sau. [Bước 10](03_estimation_localization.md) dùng đúng con số này để trộn các cảm biến.

#### Hình dung

Cho xe chạy cùng một lệnh "thẳng 2 m" một trăm lần, mỗi lần chấm một điểm ở chỗ xe dừng. Các chấm tạo thành một **đám mây**. Đám mây dẹt: hẹp theo chiều dọc, rộng theo chiều ngang, vì lệch hướng một chút ở đầu đường thành lệch ngang nhiều ở cuối đường.

Ma trận $P$ là bản mô tả gọn của đám mây đó: đường chéo cho độ rộng, phần ngoài đường chéo cho biết hai sai số có đi cùng nhau không.

```mermaid
flowchart LR
    P0["Đám mây cũ<br/>P"] -->|"F: sai hướng cũ<br/>kéo rộng thêm"| A["F P Fᵀ"]
    Q["Nhiễu hai bánh<br/>trong bước này: Q"] -->|"G: đổi từ bánh<br/>sang pose"| B["G Q Gᵀ"]
    A --> S["Cộng lại"]
    B --> S
    S --> P1["Đám mây mới, rộng hơn<br/>là P của bước sau"]
```

#### Vào và ra

Tính ma trận hiệp phương sai $P\in\mathbb R^{3\times3}$ của sai số pose $(x,y,\theta)$ trong $\{O\}$ sau mỗi bước. Repo A gửi hằng số: $10^{-3}$ m² cho $x,y$ và $10^{-2}$ rad² cho yaw (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:57,58`), dù robot vừa khởi động hay đã chạy 100 m. Phần tính $P$ dưới đây là `[Đề xuất mới - chưa có trong repo gốc]`.

### 1.4.2. Mô hình toán và dẫn xuất

**Ba khái niệm cần có.** Phương sai $\sigma^2$ là trung bình của bình phương sai số, đơn vị m² hoặc rad². Độ lệch chuẩn $\sigma$ là căn của nó, cùng đơn vị với đại lượng gốc nên dễ hình dung hơn. Hiệp phương sai $P_{y\theta}$ là trung bình của tích hai sai số $e_ye_\theta$: dương nghĩa là hai sai số thường cùng dấu.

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

Từng ô đến từ đâu:

- **Cột 3 của $F$**: $x'=x+\Delta s\cos\beta$, đạo hàm theo $\theta$ là $-\Delta s\,s$. Nghĩa là sai hướng $e_\theta$ đẩy điểm đến lệch $\Delta s\,e_\theta$, vuông góc với đường đi.
- **Ô đầu của $G$**: $\Delta s_l$ tác động hai đường. Qua $\Delta s=\frac{\Delta s_r+\Delta s_l}2$ được $\frac c2$. Qua $\beta$ được $-\Delta s\,s\cdot\big(-\frac1{2L}\big)=\frac{\Delta s}{2L}s$. Cộng lại là ô đó. Các ô khác làm tương tự.
- **Hàng 3 của $G$**: $\Delta\theta=\frac{\Delta s_r-\Delta s_l}L$, nên hai bánh góp ngược dấu.

Sai số bậc nhất là $\mathbf e_{k+1}=F\mathbf e_k+G\mathbf w_k$, với $\mathbf w_k$ là nhiễu hai bánh trong bước này.

Với một biến, nhân sai số với $a$ thì phương sai nhân $a^2$. Với vector, "nhân $a^2$" trở thành $F(\cdot)F^\top$. Hai nguồn độc lập thì phương sai cộng lại. Do $\mathbf w_k$ độc lập với $\mathbf e_k$:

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

**Bước đầu tiên, tính tay.** Mỗi bánh đi 4 mm, $P=0$, $\theta=0$:

1. $Q=\operatorname{diag}(k\cdot0.004,\ k\cdot0.004)=4\cdot10^{-8}$ m² mỗi bánh, tức mỗi bánh sai cỡ 0.2 mm.
2. Dọc: $P_{xx}=\frac14Q_l+\frac14Q_r=2\cdot10^{-8}$ m², $\sigma_x=0.141$ mm.
3. Hướng: $P_{\theta\theta}=\frac{Q_l+Q_r}{L^2}=\frac{8\cdot10^{-8}}{0.223^2}=1.609\cdot10^{-6}$ rad², $\sigma_\theta=1.27$ mrad.
4. Khi đi thẳng, phương sai hướng chỉ cộng thêm đều đều. Sau 500 bước: $500\cdot1.609\cdot10^{-6}=8.04\cdot10^{-4}$ rad², $\sigma_\theta=0.0284$ rad $=1.625°$.

**Cả 500 bước:**

| Độ lệch chuẩn | Công thức đóng | Lan truyền $P$ | Monte Carlo |
|---|---|---|---|
| Dọc $\sqrt{P_{xx}}$ | 3.162 mm | 3.162 mm | 3.199 mm |
| Ngang $\sqrt{P_{yy}}$ | 32.75 mm | 32.75 mm | 32.77 mm |
| Hướng $\sqrt{P_{\theta\theta}}$ | 1.625° | 1.625° | 1.625° |

So với hằng số của repo A, tức 31.6 mm và 5.73°: với $k$ giả định này, độ lệch ngang vượt hằng số sau **1.95 m**, còn độ lệch hướng phải tới **24.9 m**. Hằng số cố định vì vậy quá bi quan lúc mới chạy và quá lạc quan về sau.

### 1.4.7. Bẫy hay gặp

- **Ghi độ² vào chỗ của rad².** $\sigma=1.625°$ mà ghi $1.625^2=2.64$ vào phần tử 35 thì bộ lọc hiểu là 1.625 rad, tức 93°.
- **Ghi $\sigma$ thay vì $\sigma^2$.** $\sigma=3$ mm phải ghi $9\cdot10^{-6}$. Ghi 0.003 thì bộ lọc hiểu là 55 mm.
- **Gọi sau khi đã cập nhật $\theta$.** `COVARIANCE_STEP` cần $\theta$ của **đầu** bước.
- **Bỏ phần ngoài đường chéo.** Với đường thẳng ở trên, tương quan giữa $y$ và $\theta$ là 0.87. Bỏ nó đi thì bộ lọc không biết rằng sửa hướng cũng phải sửa lệch ngang.
- **Dùng $k$ để che lỗi $r$, $L$.** Sai số hệ thống luôn lệch về một phía. Hiệu chỉnh trước, đo $k$ sau.

### 1.4.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Ví dụ trên đi 2 m. Nếu đi 8 m thì ba độ lệch chuẩn là bao nhiêu?</summary>

Quãng đường gấp 4. Dọc và hướng tăng $\sqrt4=2$ lần: 6.3 mm và 3.25°. Ngang tăng $4^{3/2}=8$ lần: khoảng 262 mm.
</details>

<details markdown="1">
<summary markdown="span">2. Giữ nguyên nhiễu bánh, làm xe rộng gấp đôi. Sai số nào giảm?</summary>

$P_{\theta\theta}=\frac{2kD}{L^2}$ giảm 4 lần, nên $\sigma_\theta$ giảm một nửa. Lệch ngang cũng giảm một nửa vì nó sinh ra từ sai hướng. Sai số dọc không đổi vì không chứa $L$.
</details>

<details markdown="1">
<summary markdown="span">3. P_yθ dương nói lên điều gì khi xe đi thẳng theo trục x?</summary>

Sai số hướng và sai số ngang cùng dấu: những lần xe lệch sang trái ($e_y>0$) cũng là những lần mũi xe đang quay sang trái ($e_\theta>0$). Biết một sai số thì đoán được sai số kia.
</details>

<details markdown="1">
<summary markdown="span">4. Vì sao phương sai tỉ lệ với quãng đường chứ không phải độ lệch chuẩn?</summary>

Vì các bước độc lập thì **phương sai** cộng được. Nếu cho độ lệch chuẩn tỉ lệ với quãng đường, kết quả sẽ đổi khi chia 2 m thành 100 bước hay 500 bước, dù robot vẫn là một.
</details>

## 1.5. Hiệu chỉnh bán kính bánh và khoảng cách bánh {#calibration}

### 1.5.1. Bài toán

#### Tại sao cần

$r$ sai 3 % thì cứ 1 m odometry sai 3 cm, lần nào cũng sai về cùng một phía. $L$ sai 3 % thì quay một vòng lệch 11°. Không bộ lọc nào ở mục 1.4 bắt được loại lỗi này, vì nó không phải nhiễu.

Thước kẹp không đủ: lốp cao su lún khi chở tải, còn điểm tiếp xúc thật của bánh khó xác định bằng mắt. Phải đo **bằng cách cho xe chạy**.

#### Hình dung

Odometry là một cây thước. $r$ là khoảng cách giữa hai vạch trên thước, $L$ là vạch chia độ của thước đo góc. Thước in sai thì chỉ cần đo một vật đã biết chiều dài rồi chia lại vạch: 2 m thật mà thước báo 2.06 m thì mọi vạch phải co lại theo tỉ số $\frac{2}{2.06}$.

```mermaid
flowchart LR
    A["Đi thẳng<br/>đo bằng thước dây"] -->|"d thật / d odometry"| B["Sửa r"]
    B --> C["Nạp firmware<br/>khởi động lại"]
    C --> D["Xoay tại chỗ<br/>đếm số vòng"]
    D -->|"góc odometry / góc thật"| E["Sửa L"]
    E --> F["Đi thẳng lại<br/>đo lệch ngang"]
    F -->|"lệch nhiều"| G["Tách r trái, r phải"]
    F -->|"lệch ít"| H["Xong"]
```

#### Vào và ra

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

**Hai bánh không bằng nhau.** Nếu $r_r\ne r_l$, robot đi cung tròn trong khi odometry báo đi thẳng. Đo điểm cuối $(d,y)$ trong frame xuất phát. Với $\ell$ là chiều dài cung (m) và $\epsilon$ là độ lệch bán kính tương đối:

1. Hướng nhìn từ đầu tới cuối là $\operatorname{atan2}(y,d)$. Đó là hướng dây cung, bằng **nửa** góc quay (mục 1.3.2).
2. Dây cung dài $\sqrt{d^2+y^2}$. Chia cho $\operatorname{sinc}$ được chiều dài cung $\ell$.
3. Hai bánh cùng quay $\phi$ nên $\Delta\theta=\frac{\phi(r_r-r_l)}L$ và $\ell=\frac{\phi(r_r+r_l)}2$. Chia hai vế thì $\phi$ biến mất và còn $\epsilon$.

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

3. Chạy lại, sau 3 m robot lệch trái 0.10 m trong khi odometry báo thẳng. Ví dụ này dùng $L=0.223$ m:

    - $\Delta\theta=2\operatorname{atan2}(0.10,\ 3)=0.06664$ rad (3.8°), $\ell=3.0022$ m.
    - $\epsilon=\frac{0.223\cdot0.06664}{2\cdot3.0022}=0.002475$.
    - $\frac{r_r}{r_l}=\frac{1.002475}{0.997525}=1.00496$: bánh phải lớn hơn khoảng 0.5 %.

Vì sao 0.5 % đáng quan tâm: với chênh lệch 1 %, sau 5 m robot đã quay 12.8° và lệch ngang 0.558 m.

### 1.5.7. Bẫy hay gặp

- **Đo hai mốc khác nhau trên xe.** Lúc đầu đo từ mũi xe, lúc cuối đo từ đuôi xe. Dán một chấm trên sàn xe, ngay giữa trục bánh, và luôn đo từ chấm đó.
- **Quên đặt lại `/odom`** trước khi chạy: con số đọc được gồm cả quãng đường cũ. Lấy hiệu cuối trừ đầu.
- **Đo khi xe trống, chạy khi chở hàng.** Lốp lún thêm nên $r$ nhỏ đi. Đo với tải thường dùng.
- **Tăng tốc gắt** làm bánh trượt lúc xuất phát. Đi chậm, tăng tốc từ từ.
- **Chỉ đo một lần.** Một lần đo không cho biết phép đo dao động bao nhiêu. Đo ít nhất 5 lần, lấy trung bình, ghi cả độ tản.

### 1.5.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Odometry báo 3.00 m, thước dây đo 3.06 m. r mới là bao nhiêu? Bánh thật to hơn hay nhỏ hơn số đang nạp?</summary>

$r=0.055\cdot\frac{3.06}{3.00}=0.0561$ m. Bánh thật to hơn: mỗi vòng nó lăn xa hơn firmware nghĩ. Mẹo để không nhân ngược: **thật chia báo**.
</details>

<details markdown="1">
<summary markdown="span">2. r đã đúng. Xe xoay thật 10 vòng, odometry báo 9.8 vòng. L mới là bao nhiêu?</summary>

$L=0.223\cdot\frac{9.8}{10}=0.2185$ m. Ở đây tỉ số là **báo chia thật**, ngược với bán kính, vì $L$ nằm ở mẫu số của $\Delta\theta$.
</details>

<details markdown="1">
<summary markdown="span">3. Sau 1.5 m xe lệch ngang 2.5 cm, sau 3 m lệch 10 cm. Do đặt lệch lúc đầu hay do hai bánh khác bán kính?</summary>

Quãng đường gấp đôi, lệch gấp 4, tức $y\propto d^2$: hai bánh khác bán kính. Đặt lệch hướng thì lệch chỉ gấp đôi. Cả hai số đo cùng cho $\epsilon\approx0.0025$.
</details>

<details markdown="1">
<summary markdown="span">4. Vì sao phải nạp r mới trước khi quay để đo L?</summary>

Lúc xoay, odometry tính góc bằng $\frac{2r_{fw}\phi}{L}$, có cả $r$ lẫn $L$. Nếu $r_{fw}$ còn sai thì phần sai đó bị đổ hết vào $L$. Trong ví dụ 1.5.6, quay với $r$ cũ mà vẫn dùng công thức rút gọn thì ra 0.2319 m thay vì 0.2250 m.
</details>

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
