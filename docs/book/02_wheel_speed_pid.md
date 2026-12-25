# Chương 2. PID tốc độ bánh

!!! abstract "Bước 5/21 · Tầng 2: Chiếc xe đầu tiên"
    - **Cần có trước**: [Bước 4](01_diff_drive_odometry.md).
    - **Học xong làm được**: đo động cơ, chọn $K_p$, $K_i$ có lý do, thêm feedforward, sửa lỗi windup.
    - **Nối sang bước sau**: xe chạy đúng lệnh nhưng vẫn mù. Bước 6 cho xe nhìn.
    - **Đọc lần đầu**: ở mỗi mục, đọc *Tại sao cần*, *Hình dung*, *Ví dụ tính số* và *Tự kiểm tra* trước. Phần dẫn xuất và phân tích để lượt hai.

Chương 1 cho tốc độ cần đặt cho từng bánh. Chương này biến tốc độ đó thành duty PWM: nhận dạng động cơ, đo tốc độ từ encoder, thiết kế PI/PID, rồi ghép feedforward và chống windup. Code gốc để đối chiếu là vòng điều khiển 50 Hz của repo A.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: toàn bộ code và số liệu ([`ch02_wheel_pid.py`](../scripts/ch02_wheel_pid.py), 14 test trong [`test_ch02_wheel_pid.py`](../scripts/test_ch02_wheel_pid.py)). Có một test biên dịch `amr_pid.cpp` và `amr_open_loop.h` gốc bằng g++ rồi so từng bước với code của sách. Số trong các bước tính tay và phần tự kiểm tra: [`test_tier2_examples.py`](../scripts/test_tier2_examples.py).
    - **Mô phỏng, không phải robot thật**: mọi đáp ứng vòng kín dùng động cơ giả lập với $K$, $u_0$ suy từ cấu hình repo A và $\tau$ lấy từ test của repo A. Chưa ai đo ba số này trên robot, nên hãy đọc các tỉ lệ vọt lố như so sánh giữa các thuật toán.
    - **Chỉ đọc code**: phần FreeRTOS, ngắt encoder, PWM và log Serial.

```bash
pip install numpy pytest
python3 docs/scripts/ch02_wheel_pid.py
python3 -m pytest -q docs/scripts
```

## 2.1. Ký hiệu và tham số

Mọi tốc độ và mô-men quy về **trục bánh** (sau hộp số), dương khi bánh đẩy robot tiến theo $x_B$.

??? note "Ôn nhanh: PWM, hằng số thời gian, vòng hở và vòng kín"
    - **PWM, duty**: mạch bật tắt điện áp pin rất nhanh. Duty 0.6 là bật 60 % thời gian, động cơ "cảm" như được cấp 60 % điện áp pin. Dấu âm là đảo chiều.
    - **Hằng số thời gian $\tau$**: hệ bậc 1 đi được 63 % quãng đường tới đích sau $1\tau$, 86 % sau $2\tau$, 95 % sau $3\tau$, 99.3 % sau $5\tau$.
    - **Vòng hở**: đặt duty rồi mặc kệ. **Vòng kín**: đo tốc độ thật, so với tốc độ đặt, chỉnh duty liên tục.
    - **Sai số $e$** luôn là *muốn trừ có*: $e=\omega^*-y$. Dương nghĩa là đang chậm.

| Ký hiệu | Ý nghĩa | Đơn vị |
|---|---|---|
| $\omega,\ \omega^*$ | Tốc độ bánh thật, tốc độ đặt | rad/s |
| $y$ | Tốc độ bánh đo được (đã lọc) | rad/s |
| $e=\omega^*-y$ | Sai số | rad/s |
| $u\in[-1,1]$ | Duty PWM, dấu là chiều quay | không thứ nguyên |
| $K$ | Hệ số khuếch đại động cơ | rad/s mỗi đơn vị duty |
| $u_0$ | Duty vừa đủ thắng ma sát | không thứ nguyên |
| $\tau$ | Hằng số thời gian cơ điện | s |
| $T$ | Chu kỳ điều khiển | s |
| $N_e,\ \delta=2\pi/N_e$ | Số cạnh encoder mỗi vòng bánh, góc mỗi cạnh | cạnh/vòng, rad |
| $K_p,\ K_i,\ K_d$ | Hệ số PID | s/rad, 1/rad, s²/rad |

Cấu hình thật của repo A, trong `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h`:

| Tham số | Giá trị | Dòng |
|---|---|---|
| $K_p,\ K_i,\ K_d$ | 0.05, 0.60, 0 | 26-28 |
| Giới hạn tích phân $I_{max}$ | 0.80 | 29 |
| Hệ số lọc tốc độ $\alpha$ | 0.5 | 32 |
| $1/T$ | 50 Hz | 34 |
| Mô hình feedforward: tốc độ ở duty 1, duty tối thiểu | 10 rad/s, 0.35 | 18, 19 |
| Encoder | 200 xung/vòng, một kênh, đếm hai cạnh: $N_e=400$ | 6, 14, 15 |

Sơ đồ vòng điều khiển đề xuất ở cuối chương:

```mermaid
flowchart LR
    R["ω*"] --> MOD["Mô hình<br/>động cơ + lọc"]
    MOD -->|"y dự kiến"| PI["PID, so với<br/>giới hạn thật"]
    PI --> SAT["Cộng và<br/>giới hạn duty"]
    SAT --> MOT["Động cơ"]
    MOT --> ENC["Encoder<br/>+ lọc"]
    ENC -->|"y đo"| PI
    R --> FF["Feedforward"]
    FF --> SAT
```

## 2.2. Mô hình động cơ và nhận dạng tham số {#identify}

### 2.2.1. Bài toán

#### Tại sao cần

Cùng một $K_p$, động cơ yếu thì ì, động cơ khỏe gấp nhiều lần thì rung. Hệ số PID không có giá trị "tốt" chung, chỉ có giá trị tốt **cho một động cơ cụ thể**. Muốn chọn $K_p$, $K_i$ bằng tính toán thay vì mò, phải biết động cơ trước.

#### Hình dung

Đạp xe đạp trên đường có ma sát:

- Đạp quá nhẹ thì xe không nhúc nhích. Lực vừa đủ để xe lăn là $u_0$.
- Phần đạp **vượt quá** $u_0$ quyết định tốc độ cuối cùng. Mỗi đơn vị vượt thêm cho $K$ rad/s.
- Tốc độ không lên ngay. Thời gian để lên được 63 % là $\tau$.

Ba con số đó mô tả đủ động cơ trong chương này.

```mermaid
flowchart LR
    U["Duty u"] --> A["Trừ ma sát<br/>u − u₀"]
    A --> B["Nhân K<br/>tốc độ cuối ω_ss"]
    B --> C["Lên dần<br/>hằng số τ"]
    C --> W["Tốc độ ω(t)"]
```

#### Vào và ra

- **Vào**: góc encoder ghi theo thời gian khi cấp các mức duty không đổi.
- **Ra**: $K$, $u_0$, $\tau$ của động cơ đang mang tải thật.

### 2.2.2. Mô hình toán và dẫn xuất

Với điện trở phần ứng $R$ (Ω), điện áp pin $V_b$ (V), hằng số sức điện động $k_e$ (V·s/rad), hằng số mô-men $k_t$ (N·m/A), quán tính $J$ (kg·m²), ma sát nhớt $b$ (N·m·s/rad) và ma sát Coulomb $M_c$ (N·m). Bỏ qua điện cảm vì hằng số thời gian điện nhỏ hơn cơ nhiều:

$$
Ri=V_bu-k_e\omega,\qquad J\dot\omega=k_ti-b\omega-M_c\operatorname{sign}\omega
$$

Phương trình đầu là **điện**: điện áp cấp trừ đi điện áp động cơ tự phát ra khi quay thì còn lại để đẩy dòng qua $R$. Phương trình sau là **cơ**: mô-men do dòng sinh ra trừ ma sát thì còn lại để tăng tốc.

Gộp lại từng bước, khi bánh đang quay:

1. Từ phương trình đầu: $i=\frac{V_bu-k_e\omega}{R}$.
2. Thay vào phương trình sau rồi nhân hai vế với $R$: $JR\dot\omega=k_tV_bu-k_tk_e\omega-Rb\omega-RM_c\operatorname{sign}\omega$.
3. Chuyển các số hạng có $\omega$ sang trái: $JR\dot\omega+(k_tk_e+Rb)\,\omega=k_tV_bu-RM_c\operatorname{sign}\omega$.
4. Chia hai vế cho $k_tk_e+Rb$ và đặt tên ba nhóm hằng số:

$$
\boxed{\tau\dot\omega+\omega=K\big(u-u_0\operatorname{sign}\omega\big)}
$$

$$
K=\frac{k_tV_b}{k_tk_e+Rb},\qquad \tau=\frac{JR}{k_tk_e+Rb},\qquad u_0=\frac{RM_c}{k_tV_b}
$$

$\tau\dot\omega$ là phần "đang tăng tốc". Khi tốc độ đã ổn định, $\dot\omega=0$ và chỉ còn $\omega=K(u-u_0)$ với bánh quay tới.

Hệ quả: khi pin tụt 20 %, $K$ giảm 20 % còn $u_0$ tăng 25 %. Feedforward cố định vì vậy luôn cần phần phản hồi đi kèm.

**Tách $\omega_{ss}$ và $\tau$ từ góc, không cần đạo hàm.** Cấp duty $u$ tại $t=0$ từ trạng thái nghỉ, $\omega_{ss}=K(u-u_0)$:

$$
\omega(t)=\omega_{ss}\big(1-e^{-t/\tau}\big)
\ \Rightarrow\
\theta(t)=\omega_{ss}\big[t-\tau(1-e^{-t/\tau})\big]
\ \xrightarrow{\ t\gg\tau\ }\ \omega_{ss}(t-\tau)
$$

Phần cuối của $\theta(t)$ là một đường thẳng: **độ dốc là $\omega_{ss}$, giao điểm với trục thời gian là $\tau$**. Làm với nhiều mức duty rồi khớp đường thẳng $\omega_{ss}=K(u-u_0)$ để có $K$ và $u_0$.

**Đổi sang tham số của repo A.** Feedforward trong `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_open_loop.h:14-21` chính là nghịch đảo của mô hình tĩnh, với `min_duty` $=u_0$ và `full_speed` $=K(1-u_0)$. Cấu hình hiện tại tương ứng $K=\frac{10}{1-0.35}=15.385$ rad/s.

### 2.2.3. Mã giả

```text
procedure IDENTIFY:
    for each duty u_j above breakaway:
        apply u_j from rest, log (t, angle) until well past 5*tau
        fit a line to the late samples:  angle = a*t + c
        w_j <- a;  tau_j <- -c / a
    fit a line to (u_j, w_j):  w = K*u + d
    return K, u0 = -d/K, tau = mean(tau_j)
```

### 2.2.4. Code chạy được

```python title="docs/scripts/ch02_wheel_pid.py"
--8<-- "docs/scripts/ch02_wheel_pid.py:identify"
```

**Làm trên repo A.** $K$ và $u_0$ lấy được bằng firmware có sẵn [đọc code, chưa thử trên robot]:

1. Đặt `USE_WHEEL_ENCODERS 0`. Firmware chạy vòng hở nhưng vẫn đếm encoder: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:102-104`.
2. Gửi `/cmd_vel` với 3 đến 4 mức $v$. Log `[STAT]` in thời gian (ms), `duty` và `tick` mỗi giây: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/main.cpp:73-85`.
3. $\omega_{ss}=\frac{2\pi}{800}\cdot\frac{\Delta tick}{\Delta t}$ giữa hai dòng log khi tốc độ đã ổn định.

Riêng $\tau$ cần log nhanh, khoảng 50 Hz trở lên, và mốc bắt đầu cấp duty: `[Đề xuất mới - chưa có trong repo gốc]`.

### 2.2.5. Phân tích

- **Độ phức tạp**: $O(n)$ cho $n$ mẫu mỗi mức duty.
- **Tham số**: bỏ các mẫu trước $5\tau$; mức duty nên trải đều từ trên $u_0$ đến 1. Dùng duty cao để đo $\tau$ vì sai nửa cạnh encoder làm $\tau$ lệch $\frac{\delta/2}{\omega_{ss}}$.
- **Điều kiện thất bại**:
    - **Đo khi kê bánh**: thiếu tải nên $u_0$ và $\tau$ đều nhỏ hơn khi chạy trên sàn.
    - **Chỉ đo một tốc độ**: không tách được $K$ và $u_0$. Hướng dẫn của tác giả (`_references/esp32-4wd-amr-ros2-humble/buoi/phu_luc_e_chay_khong_encoder.md:68-75`) chỉnh `OPENLOOP_FULL_SPEED_RAD_S` ở riêng 0.10 m/s. Ở đó, `min_duty` sai 0.05 làm tốc độ lệch 0.77 rad/s, tức 42 %, và bị dồn hết vào tham số kia.
    - **Pin yếu dần trong lúc đo** làm $K$ trôi; ghi lại điện áp pin cùng số liệu.

### 2.2.6. Ví dụ tính số

Động cơ giả lập $K=15.385$, $u_0=0.350$, $\tau=80$ ms, ghi góc đã lượng tử hóa ở 50 Hz trong 1.5 s:

| Duty | $\omega_{ss}$ (rad/s) | $\tau$ (ms) |
|---|---|---|
| 0.45 | 1.5412 | 81.4 |
| 0.60 | 3.8464 | 80.0 |
| 0.80 | 6.9221 | 79.7 |
| 1.00 | 10.0007 | 79.9 |

Khớp đường thẳng cho $K=15.381$, $u_0=0.3499$, trung bình $\tau=80.3$ ms.

**Tính tay chỉ với hai dòng** 0.60 và 1.00 cũng ra gần như vậy:

1. Duty tăng 0.40, tốc độ tăng $10.0007-3.8464=6.1543$ rad/s, nên $K=\frac{6.1543}{0.40}=15.386$ rad/s.
2. Ở duty 0.60, phần vượt ma sát là $\frac{3.8464}{15.386}=0.250$, nên $u_0=0.60-0.25=0.350$.

### 2.2.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách sửa |
|---|---|---|
| $u_0$ tính ra âm hoặc gần 0 | Có một mức duty mà bánh thật ra đứng yên, vẫn đưa vào phép khớp | Bỏ mọi mức có $\omega_{ss}\approx0$ |
| $\tau$ mỗi mức một khác, có khi âm | Mốc $t=0$ không phải lúc cấp duty, hoặc lấy giờ laptop thay vì giờ ESP32 | Ghi mốc cấp duty và góc bằng cùng một đồng hồ |
| $\omega_{ss}$ thấp hơn thật | Lấy mẫu khi bánh còn đang tăng tốc | Bỏ các mẫu trước $5\tau$ |
| Hai bánh cho hai bộ số khác nhau | Bình thường: hai động cơ không giống hệt | Nhận dạng riêng từng bánh |

### 2.2.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Với K = 15.385, u₀ = 0.35, cấp duty 0.30 thì bánh quay bao nhiêu? Cần duty bao nhiêu để giữ 5 rad/s?</summary>

Duty 0.30 nhỏ hơn $u_0$ nên bánh đứng yên. Tốc độ không âm, dù thay số vào $K(u-u_0)$ ra số âm. Để giữ 5 rad/s: $u=0.35+\frac{5}{15.385}=0.675$.
</details>

<details markdown="1">
<summary markdown="span">2. Pin tụt 20 %. Vẫn cấp duty 0.675 thì bánh còn chạy 5 rad/s không?</summary>

Không. $K$ còn $12.31$, $u_0$ tăng lên $\frac{0.35}{0.8}=0.4375$, nên $\omega=12.31\,(0.675-0.4375)=2.92$ rad/s. Muốn giữ 5 rad/s phải tăng duty lên 0.844. Đây là lý do cần phản hồi.
</details>

<details markdown="1">
<summary markdown="span">3. τ = 80 ms. Từ lúc cấp duty, sau bao lâu bánh đạt 95 % tốc độ cuối?</summary>

$3\tau=240$ ms, tức 12 chu kỳ điều khiển của repo A.
</details>

<details markdown="1">
<summary markdown="span">4. Vì sao kê bánh lên để đo thì ra số sai, dù đo rất cẩn thận?</summary>

Bánh không chở trọng lượng xe nên ma sát nhỏ hơn ($u_0$ nhỏ), và động cơ không phải kéo khối lượng xe nên quán tính nhỏ hơn ($\tau$ nhỏ). Đo đúng một động cơ khác với động cơ sẽ dùng.
</details>

## 2.3. Đo tốc độ bánh từ encoder {#speed}

### 2.3.1. Bài toán

#### Tại sao cần

PID cần **tốc độ**, còn encoder chỉ biết **đếm**. Ở 0.2 m/s, mỗi chu kỳ 20 ms chỉ có 4 hoặc 5 cạnh. Bốn cạnh nghĩa là 3.14 rad/s, năm cạnh nghĩa là 3.93 rad/s, không có số nào ở giữa. Tốc độ thật 3.64 rad/s không bao giờ hiện ra.

Đưa thẳng con số nhảy bậc đó vào PID thì duty cũng nhảy theo. Lọc cho mượt thì lại trễ. Mục này tìm cách vừa mượt vừa không trễ.

#### Hình dung

Ngồi trên xe khách, muốn biết tốc độ bằng cột cây số:

- **Cách đếm**: trong 10 phút đi qua mấy cột? 9 hay 10 cột tùy lúc bắt đầu, nên kết quả nhảy bậc.
- **Cách đo giờ**: từ cột này đến cột kia mất đúng bao nhiêu giây? Quãng đường biết chính xác, thời gian đo mịn, nên kết quả mịn.

```mermaid
flowchart TB
    subgraph A["Đếm cạnh (repo A)"]
        direction LR
        A1["Số cạnh n<br/>trong đúng 20 ms"] --> A2["n·δ / T"] --> A3["Nhảy bậc 0.785 rad/s"] --> A4["EMA: mượt hơn<br/>nhưng trễ thêm"]
    end
    subgraph B["Đo thời gian cạnh (đề xuất)"]
        direction LR
        B1["Số cạnh n và giờ của<br/>cạnh đầu, cạnh cuối"] --> B2["n·δ / Δt thật"] --> B3["Mịn, không cần lọc"]
    end
    A ~~~ B
```

#### Vào và ra

- **Vào**: bộ đếm cạnh encoder và (nếu có) thời điểm cạnh gần nhất.
- **Ra**: $y\approx\omega$ mỗi chu kỳ $T$, ít nhiễu và ít trễ.

### 2.3.2. Mô hình toán và dẫn xuất

**Đếm cạnh trong một chu kỳ.** Tốc độ thô $\omega_{raw}=q\,n$, với $n$ là số cạnh trong chu kỳ và bước lượng tử

$$
q=\frac{\delta}{T}=\frac{2\pi}{N_eT}
$$

Ở tốc độ không đổi, số cạnh kỳ vọng là $\omega/q=m+f$ với $m$ nguyên và $0\le f<1$. Mỗi chu kỳ đếm được $m+1$ cạnh với tỉ lệ $f$, còn lại là $m$ cạnh. Đây là phân bố Bernoulli: một đại lượng bằng 1 với xác suất $f$, bằng 0 với xác suất $1-f$ có phương sai $f(1-f)$. Mỗi cạnh ứng với $q$ rad/s, nên

$$
\sigma_{raw}=q\sqrt{f(1-f)}\ \le\ \frac q2
$$

**Bộ lọc EMA** $y_k=y_{k-1}+\alpha(\omega_{raw,k}-y_{k-1})$. Đọc là: đi một phần $\alpha$ của quãng từ giá trị cũ tới giá trị mới. $\alpha=1$ là không lọc, $\alpha=0$ là không bao giờ đổi.

Nhiễu còn lại sau khi lọc là bao nhiêu? Gọi $\varepsilon_k\in[0,\delta)$ là phần góc chưa kịp thành cạnh ở cuối chu kỳ $k$; sai số thô là $(\varepsilon_{k-1}-\varepsilon_k)/T$. Coi $\varepsilon_k$ độc lập và phân bố đều, phương sai $\delta^2/12$. Khai triển EMA: mẫu cũ $j$ chu kỳ có trọng số $\alpha(1-\alpha)^j$. Mỗi $\varepsilon$ xuất hiện ở hai mẫu liền nhau với dấu ngược nhau, nên hệ số của $\varepsilon_k$ là $-\frac\alpha T$, còn của $\varepsilon_{k-1-j}$ là $\frac{\alpha(1-\alpha)^j-\alpha(1-\alpha)^{j+1}}T=\frac{\alpha^2(1-\alpha)^j}T$. Phương sai của tổng là tổng bình phương hệ số nhân $\frac{\delta^2}{12}$, với $\frac\delta T=q$:

$$
\sigma_y^2=\frac{q^2}{12}\,\alpha^2\Big[1+\alpha^2\sum_{j\ge0}(1-\alpha)^{2j}\Big]=\frac{q^2}{12}\cdot\frac{2\alpha^2}{2-\alpha}
$$

Với $\alpha=0.5$: $\sigma_y=q/6$.

**Độ trễ.** Tốc độ thô là trung bình của chu kỳ vừa qua, nên trễ $T/2$. EMA trễ thêm $T\frac{1-\alpha}{\alpha}$. Tổng trễ đo $T_m$ (s):

$$
T_m=\frac T2+T\,\frac{1-\alpha}{\alpha}
$$

Giảm $\alpha$ thì bớt nhiễu nhưng tăng trễ. Với $q=0.785$ rad/s và $T=20$ ms:

| $\alpha$ | $\sigma_y$ (rad/s) | Trễ (ms) |
|---|---|---|
| 1 (không lọc) | 0.321 | 10 |
| 0.5 (repo A) | 0.131 | 30 |
| 0.2 | 0.048 | 90 |

**Đo thời gian giữa các cạnh (M/T).** Thay vì chia cho $T$, chia cho đúng khoảng thời gian giữa cạnh cuối của lần đọc trước và cạnh cuối của lần đọc này:

$$
\boxed{\omega=\frac{n\,\delta}{t_{edge,k}-t_{edge,k-1}}}
$$

Tử số giờ là góc **chính xác**, không còn lượng tử hóa góc. Sai số chỉ còn từ đồng hồ: $\frac{\sigma_\omega}{\omega}\approx\frac{\sigma_t}{t_{edge,k}-t_{edge,k-1}}$. Khi không có cạnh mới, bánh phải chậm hơn một cạnh trong khoảng thời gian đã chờ, tức $|\omega|\le\frac{\delta}{t-t_{edge}}$.

### 2.3.3. Mã giả

```text
on encoder edge (interrupt):
    count <- count + dir;  t_edge <- NOW()

function EDGE_TIME_SPEED():                    # every control period
    atomically read (count, t_edge)
    n <- count - prev_count
    if n != 0:
        w <- n * delta / (t_edge - prev_t_edge)
        prev_count <- count;  prev_t_edge <- t_edge
    else:
        w <- CLAMP(w, +-delta / (NOW() - prev_t_edge))
    return w
```

### 2.3.4. Code chạy được

```python title="docs/scripts/ch02_wheel_pid.py"
--8<-- "docs/scripts/ch02_wheel_pid.py:speed"
```

`CountSpeed` là cách của repo A: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:102-109`. `EdgeTimeSpeed` là `[Đề xuất mới - chưa có trong repo gốc]`. Hàm ngắt `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/encoders.cpp:34-40` hiện chỉ cộng bộ đếm; cần lưu thêm thời điểm cạnh bằng `esp_timer_get_time()`, hàm có độ phân giải 1 µs và gọi được trong ngắt theo tài liệu ESP-IDF.

### 2.3.5. Phân tích

- **Độ phức tạp**: $O(1)$ mỗi chu kỳ, thêm một lần đọc đồng hồ mỗi cạnh.
- **Tham số**: với cách đếm cạnh, $\alpha$ và $T$. Tăng $T$ giảm $q$ nhưng tăng trễ. Encoder hai kênh x4 giảm $\delta$ một nửa so với một kênh hai cạnh.
- **Điều kiện thất bại**:
    - **Đọc `count` và `t_edge` không nguyên tử**: ngắt chen giữa làm hai giá trị thuộc hai cạnh khác nhau. `t_edge` 64 bit còn có thể bị đọc dở trên MCU 32 bit. Cần critical section.
    - **Xung encoder không đều 50/50**: nếu hai nửa xung dài $(0.5\pm\eta)$ chu kỳ xung thì với $n$ lẻ, sai số tương đối là $\frac{2\eta}{n}$. Ví dụ $\eta=0.05$, $n=5$ cho 2 %. Chỉ dùng cạnh cùng loại để tránh.
    - **Nhiễu cạnh** (bouncing) tạo khoảng thời gian rất ngắn và tốc độ rất lớn; cần lọc phần cứng hoặc bỏ cạnh quá sát nhau.

### 2.3.6. Ví dụ tính số

Repo A: $q=\frac{2\pi}{400\cdot0.02}=0.7854$ rad/s. Ở 0.2 m/s, $\omega^*=\frac{0.2}{0.055}=3.6364$ rad/s, tức $\frac{3.6364}{0.7854}=4.63$ cạnh mỗi chu kỳ, $f=0.63$:

$$
\sigma_{raw}=0.7854\sqrt{0.63\cdot0.37}=0.379\ \text{rad/s}
$$

Sai số hiệu dụng đo trong mô phỏng, giả định ngắt trễ ngẫu nhiên 0 đến 5 µs:

| $\omega$ (rad/s) | Thô | Công thức cho thô | EMA $\alpha=0.5$ | Đo thời gian cạnh |
|---|---|---|---|---|
| 1.000 | 0.3497 | 0.3500 | 0.1425 | 0.0001 |
| 3.636 | 0.3792 | 0.3792 | 0.1441 | 0.0004 |
| 8.000 | 0.3055 | 0.3056 | 0.1374 | 0.0008 |

Độ trễ đo khi tăng tốc đều: thô 10.5 ms, EMA 30.1 ms, đo thời gian cạnh 10.4 ms. Cách thứ ba vừa ít nhiễu nhất vừa không trễ hơn tốc độ thô.

**Tính tay từng chu kỳ.** Tốc độ thật 3.636 rad/s không đổi, EMA với $\alpha=0.5$ đang ở đúng 3.636:

| Số cạnh $n$ | Tốc độ thô $0.7854\,n$ | $y=y_{cũ}+0.5\,(\text{thô}-y_{cũ})$ |
|---|---|---|
| 5 | 3.927 | 3.782 |
| 4 | 3.142 | 3.462 |
| 5 | 3.927 | 3.694 |
| 5 | 3.927 | 3.811 |
| 4 | 3.142 | 3.476 |

Số đo dao động quanh giá trị thật dù bánh quay đều tuyệt đối. Cách đo giờ với 5 cạnh trong 21.6 ms cho $\frac{5\cdot0.015708}{0.0216}=3.636$ rad/s ngay lần đầu.

### 2.3.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Tốc độ nhảy giữa vài mức cách đều nhau | Lượng tử hóa, không phải nhiễu điện | Khoảng cách giữa các mức bằng đúng $\frac{2\pi}{N_eT}$ |
| Tốc độ thỉnh thoảng vọt lên rồi tụt | Chia cho $T$ danh nghĩa trong khi vòng lặp chạy trễ | Chia cho $\Delta t$ đo được. Repo A làm đúng: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:108` |
| Chỉnh $\alpha$ mà kết quả ngược ý | Có tài liệu viết $y=\alpha y_{cũ}+(1-\alpha)\,\text{thô}$ | $\alpha$ lớn ở sách này là lọc **ít** |
| Tốc độ kẹt ở số cũ khi bánh dừng | Cách đo giờ không có cạnh mới nên giữ giá trị cuối | Phải có nhánh chặn trên $\frac{\delta}{t-t_{edge}}$ |

### 2.3.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Cho vòng điều khiển chạy nhanh gấp đôi, T = 10 ms, vẫn đếm cạnh. Tốc độ đo mịn hơn hay thô hơn?</summary>

Thô hơn. $q=\frac{0.015708}{0.01}=1.571$ rad/s, gấp đôi trước. Mỗi chu kỳ có ít cạnh hơn để đếm. Đổi lại, trễ do lấy trung bình giảm một nửa.
</details>

<details markdown="1">
<summary markdown="span">2. Đã 40 ms không có cạnh nào. Bánh có thể đang quay nhanh nhất bao nhiêu?</summary>

$\frac{\delta}{0.04}=\frac{0.015708}{0.04}=0.393$ rad/s. Nhanh hơn thì đã phải có một cạnh. Đây là chặn trên, không phải tốc độ thật.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao không lọc thật mạnh, ví dụ α = 0.05, cho số đo đẹp?</summary>

Trễ thành $10+20\cdot\frac{0.95}{0.05}=390$ ms. PID sẽ sửa một sai số của gần nửa giây trước, và vòng kín dễ dao động (mục 2.4). Đồ thị đẹp không có nghĩa là điều khiển tốt.
</details>

<details markdown="1">
<summary markdown="span">4. Encoder có gấp đôi số xung. Những con số nào trong mục này thay đổi?</summary>

$\delta$ và $q$ giảm một nửa, nên nhiễu của cách đếm cạnh giảm khoảng một nửa. Trễ không đổi, vì trễ chỉ phụ thuộc $T$ và $\alpha$.
</details>

## 2.4. PID rời rạc và cách chọn hệ số

### 2.4.1. Bài toán

#### Tại sao cần

Đã có mô hình động cơ, sao không tính luôn duty rồi cấp? Vì mô hình đúng hôm nay, sai ngày mai. Duty 0.586 giữ 3.64 rad/s khi pin đầy. Pin tụt 20 % thì cùng duty đó chỉ còn 1.83 rad/s, tức mất một nửa tốc độ. Lên dốc, lên thảm, chở nặng cũng vậy.

PID không cần biết vì sao chậm. Nó thấy chậm thì đẩy thêm.

#### Hình dung

Lái ô tô, muốn giữ 50 km/h khi đường bắt đầu dốc:

| Khâu | Người lái nghĩ gì | Nhìn vào | Nếu quá tay |
|---|---|---|---|
| **P** | "Đang thiếu 10 km/h, đạp thêm" | Sai số **bây giờ** | Rung, vọt lố |
| **I** | "Thiếu mãi 5 giây rồi, giữ ga sâu hơn" | Sai số **đã tích lại** | Vọt lố, lâu ổn định |
| **D** | "Kim đang lao lên, nhả bớt ga" | Sai số **đang đổi nhanh cỡ nào** | Giật theo nhiễu đo |

```mermaid
flowchart LR
    R["ω* muốn"] --> E["e = ω* − y"]
    Y["y đo"] --> E
    E -->|"bây giờ"| P["P = Kp · e"]
    E -->|"cộng dồn"| I["I = Ki · ∫e dt"]
    Y -->|"độ dốc"| D["D = −Kd · dy/dt"]
    P --> S(("+"))
    I --> S
    D --> S
    S -->|"duty"| M["Động cơ,<br/>encoder, lọc"]
    M --> Y2["y của<br/>chu kỳ sau"]
```

#### Vào và ra

Tính duty $u$ từ $\omega^*$ và $y$ sao cho $y\to\omega^*$ dù tải thay đổi, đáp ứng nhanh, ít vọt lố và còn dự trữ ổn định.

### 2.4.2. Mô hình toán và dẫn xuất

**Dạng rời rạc.**

$$
u_k=K_pe_k+I_k+K_dD_k,\qquad I_k=I_{k-1}+K_iTe_k
$$

$$
D_k=D_{k-1}+\frac{T}{\tau_d+T}\left(-\frac{y_k-y_{k-1}}{T}-D_{k-1}\right)
$$

Tổng cộng dồn $K_iTe$ qua từng chu kỳ chính là tích phân viết cho máy tính. Quên nhân $T$ thì $K_i$ thật sự phụ thuộc tần số vòng lặp.

$D$ lấy đạo hàm của $-y$ thay vì của $e$. Hai cách chỉ khác nhau khi $\omega^*$ thay đổi, và cách này không tạo xung lớn khi lệnh nhảy bậc. $\tau_d$ (s) là hằng số lọc của $D$.

**Sai số xác lập bằng 0.** Nếu hệ ổn định và về trạng thái dừng thì $I_k=I_{k-1}$, suy ra $K_iTe=0$, tức $e=0$, với mọi tải không đổi. Chỉ có $P$ thì cần $e\ne0$ để tạo duty.

**Đặt cực.** Bỏ qua trễ và ma sát ($u_0$ là nhiễu hằng, khâu $I$ tự bù), thay $u=K_pe+K_i\int e\,dt$ vào $\tau\dot\omega+\omega=Ku$, với $\omega^*$ không đổi:

1. $\tau\dot\omega+\omega=KK_pe+KK_i\int e\,dt$.
2. Lấy đạo hàm hai vế để bỏ dấu tích phân. Vì $\dot e=-\dot\omega$: $\tau\ddot\omega+\dot\omega=-KK_p\dot\omega+KK_i(\omega^*-\omega)$. Mọi hằng số, kể cả ma sát $u_0$, biến mất ở bước này.
3. Gom về một vế: $\tau\ddot\omega+(1+KK_p)\dot\omega+KK_i\,\omega=KK_i\,\omega^*$.
4. Chia cho $\tau$ rồi so với dạng chuẩn của hệ bậc hai $\ddot\omega+2\zeta\omega_n\dot\omega+\omega_n^2\omega$. Hệ số của $\omega$ cho $\omega_n$, hệ số của $\dot\omega$ cho $\zeta$.

Trong đó $\omega_n$ là **nhanh cỡ nào**, còn $\zeta$ là **có dao động không**: $\zeta=1$ thì vào đích không vọt qua, $\zeta$ càng nhỏ thì lắc càng lâu. Viết gọn với $s$ thay cho phép lấy đạo hàm:

$$
\tau s^2+(1+KK_p)s+KK_i=0
\quad\Rightarrow\quad
\omega_n=\sqrt{\frac{KK_i}{\tau}},\qquad
\zeta=\frac{1+KK_p}{2\sqrt{KK_i\tau}}
$$

Giải ngược cho tần số riêng $\omega_n$ (rad/s) và hệ số tắt dần $\zeta$ mong muốn:

$$
\boxed{K_p=\frac{2\zeta\omega_n\tau-1}{K},\qquad K_i=\frac{\omega_n^2\tau}{K}}
$$

$K_p>0$ đòi hỏi $\omega_n>\frac{1}{2\zeta\tau}$. Với $\tau=80$ ms và $\zeta=1$, ngưỡng là 6.25 rad/s.

**Giới hạn do trễ.** Vòng kín có tổng trễ

$$
T_d=\underbrace{\tfrac T2}_{\text{giữ duty}}+\underbrace{\tfrac T2}_{\text{lấy trung bình}}+\underbrace{T\tfrac{1-\alpha}{\alpha}}_{\text{EMA}}=10+10+20=40\ \text{ms}
$$

Trễ lấy đi khoảng $\omega_nT_d$ rad pha quanh tần số $\omega_n$. Công thức đặt cực chỉ đáng tin khi $\omega_nT_d$ nhỏ, khoảng 0.4 trở xuống theo bảng ở mục 2.4.6.

**Kiểm tra bằng mô hình rời rạc đầy đủ.** Với $a=e^{-T/\tau}$, $m_1=\frac{\tau(1-a)}{T}$, $v$ là duty trừ phần hằng, một chu kỳ cho

$$
\omega_{k+1}=a\,\omega_k+K(1-a)v_k,\qquad
\bar\omega_{k+1}=m_1\omega_k+K(1-m_1)v_k
$$

$$
y_{k+1}=(1-\alpha)y_k+\alpha\bar\omega_{k+1},\qquad
I_{k+1}=I_k-K_iTy_{k+1},\qquad v_k=I_k-K_py_k
$$

($\omega^*=0$ khi xét ổn định.) Đây là hệ tuyến tính bậc 3 theo $(\omega,y,I)$. Hệ ổn định khi mọi trị riêng có $|z|<1$. Hàm `loop_poles` trong script tính các trị riêng này.

### 2.4.3. Mã giả

```text
function PID(target, y, ff, lo, hi):
    e <- target - y
    D <- LOW_PASS( -(y - y_prev)/T );  y_prev <- y
    base <- ff + Kp*e + Kd*D
    I_new <- CLAMP(I + Ki*e*T, -I_max, I_max)
    if base + I_new > hi and e > 0:  I_new <- max(I, min(I_new, hi - base))
    if base + I_new < lo and e < 0:  I_new <- min(I, max(I_new, lo - base))
    I <- I_new
    return CLAMP(base + I, lo, hi)
```

Hai dòng `if` là chống windup, giải thích ở [mục 2.5](#windup). Mục này dùng `ff = 0`, `lo = -1`, `hi = 1`.

### 2.4.4. Code chạy được

```python title="docs/scripts/ch02_wheel_pid.py"
--8<-- "docs/scripts/ch02_wheel_pid.py:pid"
```

Bản gốc C++: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_pid.cpp:32-64`. Khi `ff = 0`, code của sách cho cùng kết quả: lệch dưới $2\cdot10^{-5}$ qua 4000 bước ngẫu nhiên, trong đó bản gốc dùng `float`.

### 2.4.5. Phân tích

- **Độ phức tạp**: $O(1)$ thời gian và bộ nhớ.
- **Quy trình chỉnh**:
    1. Nhận dạng $K$, $\tau$ ([mục 2.2](#identify)).
    2. Chọn $\zeta=1$ và $\omega_n\approx0.4/T_d$, tính $K_p$, $K_i$.
    3. Kiểm tra $|z|<1$ với $K$ lớn hơn 2 lần, rồi mới thử trên robot.
- **Vì sao $K_d=0$ là hợp lý**: vòng $PI$ với động cơ bậc 1 đã đặt được cả hai cực. $D$ chỉ khuếch đại lượng tử hóa: với $K_d=0.002$, một cạnh thừa làm duty nhảy $K_d\cdot\alpha\frac{q}{T}\cdot\frac{T}{\tau_d+T}=0.02$.
- **Điều kiện thất bại**:
    - **Tăng $K_i$ để hết trễ bám**: vượt ngưỡng thì dao động. Trong mô hình này, $K_i$ của repo A tăng được 7.8 lần trước khi mất ổn định.
    - **Lọc mạnh hơn** ($\alpha$ nhỏ) tăng $T_d$ và làm giảm dự trữ ổn định, dù số đo trông mượt hơn.
    - **Lệnh vượt khả năng động cơ**: không hệ số nào bù được. Theo mô hình trong cấu hình repo A, duty 1 chỉ cho 10 rad/s (0.55 m/s), trong khi `MAX_WHEEL_SPEED_RAD_S` là 15 (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:22`) và lệnh $(0.40,\ 3.0)$ cần 13.35 rad/s. README của firmware khuyên đặt khoảng 80 % tốc độ tối đa thực đo (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/README.md:290`), tức 8 rad/s nếu con số 10 là đúng. Khi đó bộ giới hạn giữ độ cong ở chương 1 mới có tác dụng.

### 2.4.6. Ví dụ tính số

**Một bước tính tay**, repo A, $\omega^*=3.6364$, $y=3.0$, $I=0$:

$$
e=0.6364,\quad P=0.05e=0.0318,\quad \Delta I=0.60\,e\cdot0.02=0.0076,\quad u=0.0395
$$

**Trích 12 chu kỳ đầu khi khởi động**, chỉ PID, bánh đứng yên, $\omega^*=3.6364$ (chạy bằng động cơ giả lập của chương):

| Chu kỳ | $y$ | $e$ | $P$ | $I$ | Duty | Bánh |
|---|---|---|---|---|---|---|
| 0 | 0 | 3.636 | 0.182 | 0.044 | 0.225 | đứng yên |
| 1 | 0 | 3.636 | 0.182 | 0.087 | 0.269 | đứng yên |
| 2 | 0 | 3.636 | 0.182 | 0.131 | 0.313 | đứng yên |
| 3 | 0 | 3.636 | 0.182 | 0.175 | 0.356 | bắt đầu nhúc nhích |
| 7 | 0.393 | 3.244 | 0.162 | 0.344 | 0.507 | 0.83 rad/s |
| 11 | 1.841 | 1.796 | 0.090 | 0.461 | 0.551 | 2.14 rad/s |

$P$ đứng yên ở 0.182, không đủ thắng ma sát 0.35. $I$ mỗi chu kỳ thêm $0.60\cdot3.636\cdot0.02=0.0436$ nên phải đợi tới chu kỳ 3 tổng mới vượt 0.35. Xe "ì" 60 ms rồi mới đi. Mục 2.5 xóa khoảng ì này bằng feedforward.

**Kiểm tra hệ số của repo A**: $\omega_n=\sqrt{\frac{15.385\cdot0.60}{0.08}}=10.74$ rad/s, $\zeta=\frac{1+15.385\cdot0.05}{2\sqrt{15.385\cdot0.60\cdot0.08}}=1.029$, tức gần tới hạn. Cực rời rạc: $0.842$ và $0.691\pm0.183i$. Cực chậm nhất ứng với hằng số thời gian 116 ms, khớp với mục tiêu "bám trong khoảng 0.3 s" mà tác giả nêu (`_references/esp32-4wd-amr-ros2-humble/README.md:475-476`). Dự trữ ổn định: $K_p$ được phép tăng 14.6 lần, hoặc $K$ của động cơ tăng 10.3 lần.

**Đẩy nhanh hơn thì sao?** Đặt cực với $\zeta=1$, chỉ dùng PI, bước $0\to3.636$ rad/s:

| $\omega_n$ | $\omega_nT_d$ | $K_p$ | $K_i$ | $\zeta$ thật (cực rời rạc) | Vọt lố | Vào hẳn ±5 % |
|---|---|---|---|---|---|---|
| 8 | 0.32 | 0.0182 | 0.333 | 0.93 | 0 % | 0.70 s |
| 10 | 0.40 | 0.0390 | 0.520 | 0.90 | 1 % | 0.46 s |
| 15 | 0.60 | 0.0910 | 1.170 | 0.53 | 3 % | 0.24 s |
| 20 | 0.80 | 0.1430 | 2.080 | 0.34 | 10 % | 1.10 s |
| 30 | 1.20 | 0.2470 | 4.680 | 0.12 | 30 % | không vào trong 3 s |

Ở $\omega_n=20$, nhiễu lượng tử còn đẩy tốc độ ra khỏi dải ±5 % sau hơn 1 s; ở $\omega_n=30$ thì dao động không tắt trong 3 s mô phỏng. Muốn nhanh hơn thì phải giảm trễ trước, ví dụ dùng cách đo ở [mục 2.3](#speed).

### 2.4.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách sửa |
|---|---|---|
| Vừa bật là bánh lao hết tốc | Dấu tốc độ đo ngược với dấu duty: càng nhanh, PID càng tưởng là chậm | Đảo cờ encoder hoặc động cơ. Repo A có bộ phát hiện bánh quay ngược duty (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:207`), nhưng nó chỉ có ích khi đọc đủ hai kênh, vì encoder một kênh lấy dấu từ lệnh |
| Chép hệ số từ bài khác về thì không chạy | $K_p$ có đơn vị. Bài dùng PWM 0–255 cho $K_p$ lớn gấp 255 lần bài dùng duty 0–1 | Quy đổi đơn vị trước khi so |
| Đổi tần số vòng lặp thì phải chỉnh lại $K_i$ | Code cộng `Ki*e` mà quên nhân $T$ | Nhân $T$ đo được |
| Đứng yên mà duty vẫn khác 0 | $I$ giữ giá trị cũ | Xóa PID khi lệnh bằng 0 |
| Chỉnh mãi không xong | Đổi cả ba hệ số cùng lúc | Theo quy trình ở mục 2.4.5, mỗi lần một thứ, ghi lại đồ thị |

### 2.4.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bỏ khâu I, chỉ dùng Kp = 0.05 với ω* = 3.636. Bánh của repo A chạy nhanh bao nhiêu?</summary>

Đứng yên. Lúc nghỉ $u=0.05\cdot3.636=0.182$, nhỏ hơn $u_0=0.35$, và sai số không đổi nên duty không bao giờ tăng. Khâu $I$ là thứ duy nhất ở đây làm bánh nhúc nhích.
</details>

<details markdown="1">
<summary markdown="span">2. Tính Kp, Ki cho ωₙ = 9 rad/s, ζ = 1. Đã nên thử ngay trên xe chưa?</summary>

$K_p=\frac{2\cdot9\cdot0.08-1}{15.385}=0.0286$, $K_i=\frac{81\cdot0.08}{15.385}=0.421$. $\omega_nT_d=0.36$, dưới 0.4 nên công thức còn tin được. Vẫn phải kiểm tra bằng `loop_poles` với $K$ lớn gấp đôi trước.
</details>

<details markdown="1">
<summary markdown="span">3. Giữ Kp, tăng Ki lên 4 lần. ωₙ và ζ đổi thế nào?</summary>

$\omega_n=\sqrt{KK_i/\tau}$ gấp đôi, $\zeta$ còn một nửa. Hệ nhanh hơn nhưng dao động hơn. Muốn nhanh mà không lắc thì phải tăng cả $K_p$.
</details>

<details markdown="1">
<summary markdown="span">4. Lệnh nhảy từ 0 lên 3.6 rad/s. Nếu D lấy đạo hàm của e thay vì của −y thì chuyện gì xảy ra?</summary>

$e$ nhảy 3.6 rad/s trong 20 ms, tức "tốc độ đổi" 180 rad/s². $D$ sinh ra một xung duty dù bánh chưa kịp làm gì: với $K_d=0.002$, xung đó là 0.36 trước khi lọc. $y$ thì không nhảy, nên $D$ trên $-y$ không có xung đó.
</details>

## 2.5. Feedforward và chống windup {#windup}

### 2.5.1. Bài toán

#### Tại sao cần

PID thuần có hai điểm yếu vừa thấy hoặc sắp thấy:

- **Ì lúc khởi động**: phải đợi $I$ tích đủ để thắng ma sát (bảng ở mục 2.4.6). Bánh cần 0.38 s mới đạt 90 % tốc độ đặt.
- **Lao đi sau khi kẹt**: bánh vấp dây điện, $I$ cứ cộng dồn. Khi thoát ra, xe phóng tới trước vài cm trong lúc $I$ xả hết.

Cách chữa điểm thứ nhất là **feedforward**. Nhưng ghép vội thì điểm thứ hai nặng hơn, đúng như repo A đang gặp.

#### Hình dung

- **Feedforward** là kinh nghiệm: "muốn chạy cỡ này thì đạp ga cỡ này". Đạp ngay, không đợi thấy sai mới sửa. PI chỉ còn lo phần lẻ.
- **Windup** là lò xo bị nén khi cửa khóa. Bạn càng đẩy lâu, lò xo càng nén. Cửa mở, lò xo bung và bạn ngã nhào. Chống windup là **thôi nén lò xo khi biết cửa đang khóa**.

```mermaid
stateDiagram-v2
    state "Bám tốt: e ≈ 0" as OK
    state "Kẹt: duty đã chạm 1, e vẫn dương" as ST
    state "I tiếp tục tăng vô ích" as WU
    state "Nhả ra: duty còn kẹt ở 1" as RE
    state "I dừng ở mức vừa đủ" as AW
    [*] --> OK
    OK --> ST: bánh vấp
    ST --> WU: không chống windup
    ST --> AW: có chống windup
    WU --> RE: hết vấp
    RE --> OK: vọt lố, chờ I xả
    AW --> OK: hết vấp, về nhanh
```

#### Vào và ra

Cộng duty dự đoán trước $u_{ff}(\omega^*)$ để PI chỉ còn phải sửa sai lệch, trong khi:

- tích phân không tăng vô ích khi duty **thật** đã bão hòa;
- feedforward không gây vọt lố.

### 2.5.2. Mô hình toán và dẫn xuất

**Feedforward tĩnh.** Nghịch đảo mô hình ở trạng thái dừng, với $\omega^*>0$:

$$
u_{ff}=u_0+\frac{\omega^*}{K}
$$

Đây là $\omega=K(u-u_0)$ giải ngược cho $u$: duty thắng ma sát, cộng duty tạo tốc độ. Chạy lùi thì cả hai đổi dấu.

**Lỗi 1: bão hòa tính sai chỗ.** Repo A cho PID tự bão hòa ở $\pm1$ rồi mới cộng $u_{ff}$ và cắt lần nữa (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:189-191`). Duty thật bão hòa khi $u_{ff}+P+I\ge1$, nhưng PID chỉ ngừng tích phân khi $P+I\ge1$ hoặc $I=I_{max}$. Khi bánh bị giữ, $I$ chỉ cần tới $1-u_{ff}-P$ là duty đã chạm 1. Thực tế nó còn tăng tới $\min(I_{max},\,1-P)$. Hiệu hai số là phần thừa:

$$
\Delta I=\min(I_{max},\,1-P)-(1-u_{ff}-P)
$$

Sau đó, giả sử bánh chạy nhanh hơn lệnh một lượng $\bar e>0$ không đổi. Khi ấy $P=-K_p\bar e$ và $I$ giảm dần: $I(t)=I_{max}-K_i\bar e\,t$. Duty rời khỏi 1 khi $u_{ff}-K_p\bar e+I(t)=1$, tức sau

$$
t_x=\frac{I_{max}+u_{ff}-1-K_p\bar e}{K_i\bar e}
$$

Tài liệu của tác giả nói phần $I$ ngừng cộng dồn khi duty chạm tối đa (`_references/esp32-4wd-amr-ros2-humble/buoi/buoi06_lai_xe_va_pid.md:58-59`). Điều đó đúng với riêng lớp PID, không còn đúng với duty tổng khi `USE_FEEDFORWARD 1`.

**Sửa lỗi 1.** Đưa $u_{ff}$ vào trong PID, để $base=u_{ff}+P+D$ và so với giới hạn thật $[u_{lo},u_{hi}]$.

**Mệnh đề 1.** Nếu $base$ không đổi trong lúc bão hòa trên và $I$ ban đầu không vượt $u_{hi}-base$, thì $I\le u_{hi}-base$ suốt thời gian đó. Khi $e$ đổi dấu và $base$ không tăng, duty rời bão hòa ngay trong bước đầu tiên.

*Chứng minh.* Mỗi lần tăng, $I_{new}\le\max(I,\ u_{hi}-base)$ theo luật cập nhật; quy nạp cho vế đầu. Khi $e<0$, $I$ giảm một lượng dương và $base$ không tăng, nên $base+I<u_{hi}$. $\blacksquare$

**Lỗi 2: feedforward đúng lại buộc PI vọt lố.**

**Mệnh đề 2.** Xuất phát từ nghỉ với $I=0$, lệnh nhảy lên $\omega^*>0$, hệ ổn định và $I$ không bị cắt. Nếu $u_{ff}$ đúng bằng duty xác lập thì $y$ **chắc chắn** vượt $\omega^*$, với mọi $K_p$ và mọi $K_i>0$.

*Chứng minh.* Ở trạng thái dừng $e=0$, $D=0$, nên $u_{ff}+I_\infty=u_{ss}$. Do $I_\infty=K_iT\sum_ke_k$:

$$
K_iT\sum_ke_k=u_{ss}-u_{ff}=0
$$

Bước đầu có $e_0=\omega^*>0$, vậy phải có bước $e_k<0$, tức $y_k>\omega^*$. $\blacksquare$

Khi không có feedforward, $\sum e_k=\frac{u_{ss}}{K_iT}>0$ nên không bắt buộc vọt lố. Nguyên nhân gốc: PI coi thời gian động cơ tăng tốc là sai số cần sửa.

**Sửa lỗi 2.** So $y$ với đáp ứng **dự kiến** của động cơ dưới feedforward, không so với bậc thang. Mô hình tham chiếu mô phỏng cả động cơ lẫn bộ lọc đo:

$$
\hat\omega_{k+1}=\omega_g+(\hat\omega_k-\omega_g)e^{-T/\tau},\qquad
\hat y_{k+1}=\hat y_k+\alpha\big(\bar{\hat\omega}_{k+1}-\hat y_k\big),\qquad
e_k=\hat y_k-y_k
$$

với $\omega_g$ là $\omega^*$ cắt theo tốc độ tối đa đạt được và $\bar{\hat\omega}$ là trung bình trong chu kỳ. Mô hình đúng thì $e\equiv0$ và PI đứng yên; mô hình sai thì PI sửa đúng phần sai. Vì $\hat y\to\omega^*$, sai số xác lập vẫn bằng 0.

### 2.5.3. Mã giả

```text
function WHEEL_CONTROL(target, y):
    ff <- FEEDFORWARD(target)
    (lo, hi) <- (0, 1) if target > 0 else (-1, 0)      # one-channel encoder
    u  <- PID(y_model, y, ff, lo, hi)
    advance the motor model toward CLAMP(target, +-w_full)
    y_model <- same averaging and EMA as the real measurement
    return u
```

### 2.5.4. Code chạy được

```python title="docs/scripts/ch02_wheel_pid.py"
--8<-- "docs/scripts/ch02_wheel_pid.py:feedforward"
```

Lớp `Book` là `[Đề xuất mới - chưa có trong repo gốc]`. Giới hạn `lo`, `hi` một phía thay cho `singleChannelDuty`, hàm chặn duty ngược chiều lệnh **sau** PID (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:193-195`): đó cũng là một chỗ bão hòa mà PID gốc không biết.

### 2.5.5. Phân tích

- **Độ phức tạp**: $O(1)$, thêm hai biến trạng thái cho mô hình.
- **Tham số**: $u_0$, $K$, $\tau$ từ nhận dạng. Chúng không cần thật chính xác, xem bảng độ nhạy bên dưới.
- **Điều kiện thất bại**:
    - **$u_0$ đặt quá lớn**: feedforward đẩy dư ở tốc độ thấp, $I$ phải âm. Với giới hạn một phía, duty không thể âm để hãm, chỉ có thể về 0.
    - **Kẹt rồi nhả vẫn vọt tốc**: chống windup chặn phần tích phân thừa, không xóa được việc duty đang ở 1 lúc bánh được nhả.
    - **Kẹt lâu**: repo A báo lỗi và cắt động cơ khi $|duty|\ge0.9$ và $|\omega|<0.5$ rad/s trong 1 s (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:39,42,43,208`). Vì vậy ví dụ dưới chỉ giữ bánh 0.8 s.
    - **Lệnh đảo chiều mà không qua 0**: $I$ của chiều cũ còn lại. Repo A chỉ xóa PID khi tốc độ đặt bằng 0 (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:185-187`).

Độ nhạy: vọt lố khi động cơ thật khác mô hình, bước $0\to3.636$ rad/s:

| Động cơ thật | Repo A | Sách |
|---|---|---|
| Đúng mô hình | 36 % | 1 % |
| $K$ giảm 20 % | 22 % | 1 % |
| $K$ tăng 30 % | 56 % | 2 % |
| $u_0=0.25$ | 56 % | 4 % |
| $u_0=0.42$ | 22 % | 1 % |
| $\tau=0.05$ s | 42 % | 2 % |
| $\tau=0.12$ s | 35 % | 5 % |

Bậc thang là trường hợp xấu nhất. Cấu hình `velocity_smoother` của Nav2 trong repo A giới hạn gia tốc ở 0.8 m/s² (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:317`). Với lệnh tăng đều đúng gia tốc đó, vọt lố của repo A là 23 %, của sách là 1 %.

### 2.5.6. Ví dụ tính số

Repo A, $\omega^*=3.6364$ rad/s: $u_{ff}=0.35+\frac{3.6364}{15.385}=0.5864$.

**Bước đầu tiên**: $u=u_{ff}+K_p\omega^*+K_iT\omega^*=0.5864+0.1818+0.0436=0.8118$, trong khi chỉ cần 0.5864 để giữ tốc độ.

**Mệnh đề 2 trên số liệu**: tích phân cuối là 0.002 khi có feedforward, và 0.586 khi chỉ có PID.

**Bánh kẹt**: $P=0.1818$ nên $\Delta I=0.80-(1-0.5864-0.1818)=0.568$. Nếu sau đó bánh chạy nhanh hơn lệnh 20 %, $\bar e=0.7273$:

$$
t_x=\frac{0.80+0.5864-1-0.0364}{0.60\cdot0.7273}=0.80\ \text{s}
$$

Với cách của sách, trong lúc kẹt $base=0.5864+0.1818=0.7682$, nên $I$ dừng ở $1-0.7682=0.2318$ thay vì 0.80. Khi nhả ra không có gì thừa để xả.

**Ba bộ điều khiển trên cùng động cơ giả lập**, encoder lượng tử hóa:

| Tình huống | Chỉ PID | Repo A | Sách |
|---|---|---|---|
| Bước $0\to3.636$: vọt lố | 1 % | 36 % | 1 % |
| Bước $0\to3.636$: vào hẳn ±5 % | 0.44 s | 0.38 s | **0.24 s** |
| Kẹt 0.8 s: $I$ lúc nhả | 0.800 | 0.800 | **0.233** |
| Kẹt 0.8 s: tốc độ đỉnh sau khi nhả | 5.65 rad/s | 8.95 rad/s | 6.30 rad/s |
| Kẹt 0.8 s: quãng chạy thừa sau khi nhả | 20 mm | 73 mm | 27 mm |
| Lệnh 12 rồi về 5 rad/s: vào hẳn ±10 % | 0.18 s | 0.38 s | 0.16 s |

Chỉ dùng PID thì chậm hơn khi khởi động nhưng ít chạy thừa nhất sau khi kẹt, vì duty của nó không bão hòa sớm. Bản của sách nhanh nhất khi khởi động và gần bằng PID thuần khi kẹt.

### 2.5.7. Bẫy hay gặp

- **Cộng feedforward ở ngoài PID** rồi mới cắt duty. PID không biết duty đã đầy. Đưa $u_{ff}$ vào trong, và cắt ở **một** chỗ duy nhất.
- **Hạ $I_{max}$ để trị windup.** Hạ quá tay thì khi pin yếu hoặc chở nặng, $I$ không đủ sức bù và xe chạy chậm vĩnh viễn.
- **Quên $u_0$ khi chạy lùi.** $u_{ff}$ phải là $-u_0-\frac{|\omega^*|}K$. Quên đổi dấu $u_0$ thì ở tốc độ thấp feedforward đẩy ngược chiều lệnh.
- **Cộng $u_0$ cả khi lệnh bằng 0.** Xe đứng yên mà động cơ kêu và nóng. Lệnh dưới 0.1 rad/s thì $u_{ff}=0$.
- **Thấy vọt lố liền giảm $K_p$, $K_i$.** Nếu vọt lố do feedforward (Mệnh đề 2) thì chỉnh hệ số không hết được. Phải sửa cái mà PI so sánh.

### 2.5.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Tính feedforward cho 2 rad/s và −2 rad/s.</summary>

$0.35+\frac{2}{15.385}=0.48$ và $-0.48$.
</details>

<details markdown="1">
<summary markdown="span">2. Bánh kẹt với e = 3.636 rad/s, không chống windup. Sau bao lâu I của repo A chạm trần 0.8?</summary>

$I$ tăng $0.60\cdot3.636=2.18$ mỗi giây, nên mất $\frac{0.8}{2.18}=0.37$ s. Kẹt chưa tới nửa giây là đã đầy.
</details>

<details markdown="1">
<summary markdown="span">3. Feedforward thiếu 0.05 duty so với mức cần. Bước nhảy có còn buộc phải vọt lố không?</summary>

Không bắt buộc. Khi đó $K_iT\sum e_k=0.05$, nên $\sum e_k=\frac{0.05}{0.60\cdot0.02}=4.17>0$. Tổng sai số được phép dương, không cần bước nào âm. Vì vậy đặt feedforward hơi thiếu là mẹo hay gặp, còn mô hình tham chiếu là cách sửa tận gốc.
</details>

<details markdown="1">
<summary markdown="span">4. Vì sao sách đặt lo = 0 khi lệnh dương, thay vì cho phép duty âm để hãm?</summary>

Encoder một kênh lấy dấu từ lệnh. Nếu duty âm làm bánh quay lùi, bộ đếm vẫn ghi là tiến, và PID nhận số đo sai dấu. Có đủ hai kênh A/B thì đặt `lo = -1` được.
</details>

## 2.6. Đối chiếu với các repo

| Chủ đề | Repo A hiện tại | Đề xuất |
|---|---|---|
| Lõi PID | Đúng: $D$ trên số đo, tích phân có điều kiện, chặn NaN | Giữ nguyên |
| Hệ số | $\zeta\approx1.03$ theo mô hình trong cấu hình, dự trữ lớn | Giữ, kiểm tra lại sau khi đo $K$, $\tau$ |
| Chống windup | Không biết feedforward và giới hạn một phía | Đưa $u_{ff}$, $u_{lo}$, $u_{hi}$ vào PID `[Đề xuất mới - chưa có trong repo gốc]` |
| Feedforward | Buộc PI vọt lố | Mô hình tham chiếu `[Đề xuất mới - chưa có trong repo gốc]` |
| Đo tốc độ | Đếm cạnh + EMA, bước 0.785 rad/s, trễ 30 ms | Đo thời gian cạnh `[Đề xuất mới - chưa có trong repo gốc]` |
| Tốc độ bánh tối đa | 15 rad/s, cao hơn 10 rad/s của mô hình feedforward | Đo tốc độ thật khi có tải rồi đặt khoảng 80 % |

**Repo B** không dùng PID mà dùng actuator `velocity` của MuJoCo với `kv="10"` và giới hạn 12 N·m (`_references/sorting-robot-sim/models/robot/robot.xml:100,101`). Mô-men là $k_v(\omega^*-\omega)$, tức chỉ có khâu $P$: tải $M_L$ để lại sai số xác lập $M_L/k_v$, ví dụ 1 N·m cho 0.1 rad/s. Đây là mô hình driver lý tưởng, không có encoder và trễ như repo A.

## Nguồn

- K. J. Åström, T. Hägglund, *Advanced PID Control*, ISA, 2006: các phương pháp chống windup, theo dẫn nguồn của [tài liệu Simulink về anti-windup](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html). Chưa đọc trực tiếp cuốn này.
- T. Ohmae, T. Matsuda, K. Kamiyama, M. Tachikawa, "A Microprocessor-Controlled High-Accuracy Wide-Range Speed Regulator for Motor Drives", *IEEE Transactions on Industrial Electronics*, IE-29(3), 1982: phương pháp M/T. Chỉ đọc phần tóm tắt.
- [ESP-IDF: ESP Timer](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/system/esp_timer.html): `esp_timer_get_time()` và gọi trong ngắt.
