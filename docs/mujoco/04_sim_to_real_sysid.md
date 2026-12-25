# MuJoCo 04. Từ mô phỏng ra robot thật

!!! abstract "Bước 17/22 · Tầng 4: Mô phỏng"
    - **Cần có trước**: nhận dạng động cơ ([mục 2.2](../book/02_wheel_speed_pid.md#identify)), [Bước 16](03_python_cpp_ros2_bridge.md).
    - **Học xong làm được**: đo ma sát, độ trễ, nhiễu của robot rồi đưa vào mô phỏng.
    - **Nối sang bước sau**: bạn có đủ lý thuyết và chỗ thử. Tầng 5 dùng cả hai để mổ xẻ ba robot thật.

Hệ số $k_p$ tốt nhất trong mô phỏng lý tưởng là 10. Thêm 120 ms trễ Wi-Fi, giới hạn ổn định tụt xuống 9.7, và robot lắc mãi không dừng. Mô phỏng không nói dối, nó chỉ không được hỏi về độ trễ. Trang này đo những thứ mô phỏng không biết, ghi chúng vào MJCF, và **ngẫu nhiên hóa** phần không đo được.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: [`mujoco_sysid.py`](../scripts/mujoco_sysid.py), 13 test, trên MuJoCo 3.17.0 và 4.2.0.
    - **Không có robot thật**: "robot" trong mọi thí nghiệm là một mô hình MuJoCo có tham số **giấu** khỏi thuật toán khớp, log bằng xung encoder nguyên ở 50 Hz như ESP32 của repo A. Kết quả chứng minh **phương pháp** đúng, không phải số liệu của robot nào.
    - **Chỉ đọc**: `mujoco.sysid`, tài liệu Gazebo, Isaac Sim, MuJoCo Warp. Không chạy Gazebo hay Isaac Sim khi viết trang này.

```bash
# chạy tất cả, khoảng 10 giây
python3 docs/scripts/mujoco_sysid.py
# hoặc từng mục: hand scale fit delay allan stale random heading
python3 docs/scripts/mujoco_sysid.py fit delay
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [PID, mục 2.2](../book/02_wheel_speed_pid.md#identify) | Khớp $K$, $u_0$, $\tau$ của bánh **có tải** | Tách thành `armature`, `damping`, `frictionloss` |
| [PID, mục 2.3](../book/02_wheel_speed_pid.md#speed) | Lượng tử hóa encoder, trễ bộ lọc | Đưa đúng lượng tử đó vào mô phỏng |
| [Odometry, mục 1.5](../book/01_diff_drive_odometry.md#calibration) | Hiệu chỉnh bán kính, khoảng cách bánh | Dùng ngay kết quả cho MJCF |
| [Bộ lọc IMU, mục 03.6](../book/03_estimation_localization.md#imu) | Dùng $\sigma_g$, $\sigma_{bg}$ | Cách **đo** chúng bằng Allan variance |
| [MJCF, mục 01.3](01_mjcf_modeling_urdf2mjcf.md#worldbody) | Ý nghĩa ba tham số khớp | Đo chúng |

## 04.1. Quy trình và nguyên tắc {#pipeline}

### 04.1.1. Tại sao cần

MJCF của một xe 2 bánh có hàng chục con số vật lý. Khớp tất cả cùng lúc thì luôn ra được đường cong đẹp và bộ số vô nghĩa. Cần thứ tự: đo trực tiếp được thì đo, không đo được thì khớp, không khớp được thì ngẫu nhiên hóa.

### 04.1.2. Hình dung

May áo: số đo vai, eo lấy bằng thước. Độ co giãn của vải thì phải mặc thử rồi chỉnh. Hôm nay người mặc ăn no hay đói thì không đo được, nên chừa đường may.

```mermaid
flowchart TB
    subgraph S1["Đo từng phần"]
        direction LR
        A["1. Thước, cân<br/>khối lượng, trọng tâm"] --> B["2. Từng khớp<br/>ma sát, quán tính, trễ"] --> C["3. Tiếp xúc<br/>ma sát sàn"] --> D["4. Cảm biến<br/>Allan, encoder"]
    end
    S1 --> E{"5. Phát lại log lạ:<br/>sai số nằm trong nhiễu?"}
    E -->|"không"| S1
    E -->|"có"| F["6. Ngẫu nhiên hóa phần còn lại"]
```

### 04.1.3. Giải phẫu: đo bằng gì

| Tham số MJCF | Cách đo | Sai số thường gặp |
|---|---|---|
| `mass` | cân nhà bếp, cân cả robot rồi từng cụm | 1 g |
| trọng tâm (`ipos`) | cân ở từng điểm tựa, công thức dưới | 1–2 mm |
| bán kính, khoảng cách bánh | chạy thẳng, xoay vòng, [mục 1.5](../book/01_diff_drive_odometry.md#calibration) | 0.2 % |
| `armature`, `damping`, `frictionloss`, gain, trễ | log duty và encoder, [mục 04.2](#joint-id) | 1–5 % |
| ma sát sàn | kéo ngang bằng cân lò xo, bánh khóa: $\mu=F/N$ | 10 % |
| ma sát khay, máng | nghiêng tới khi trượt: $\mu=\tan\theta$ | 5 % |
| $\chi$ skid-steer | xoay 10 vòng, đếm encoder | 1 % |
| `solref` | khó đo, chỉnh cho độ lún và số bánh chạm đất hợp lý | – |

**Trọng tâm từ hai lần cân.** Robot tựa ở $x_1$ và $x_2$ (m), cân tại $x_2$ chỉ $m_2$ (kg), khối lượng tổng $m$. Cân bằng mô-men quanh $x_1$: $m\,(x_c-x_1)=m_2(x_2-x_1)$, suy ra

$$
x_c=x_1+\frac{m_2}m(x_2-x_1)
$$

**Nguyên tắc nhận dạng được** (identifiability): chỉ khớp tổ hợp tham số mà thí nghiệm **phân biệt** được. Nếu hai bộ số cho cùng một log thì không thuật toán nào chọn được giữa chúng.

### 04.1.4. Ví dụ số

URDF repo A, mô phỏng đặt xe lên sàn: hai bánh tại $x=0$ mỗi bên đỡ 0.304 kg, bi đỡ tại $x=0.18$ m đỡ 0.626 kg, tổng 1.234 kg.

$$
x_c=0+\frac{0.626}{1.234}\cdot0.18=0.0913\ \text{m}
$$

Khớp với `subtree_com` của MuJoCo (0.0913 m). Tức là theo URDF, bi đỡ gánh **hơn nửa** xe, hai bánh kéo chỉ còn 49 % lực bám. Đặt bi đỡ của xe thật lên cân. Nếu không ra khoảng 626 g thì phân bố khối lượng trong URDF là sai.

### 04.1.5. Bẫy hay gặp

- **Khớp bằng chính log dùng để kiểm tra.** Luôn giữ lại một log mà thuật toán chưa từng thấy.
- **Dùng sai số odometry làm thước đo** khi chưa khớp bánh: ba nguyên nhân (bán kính, trượt, trễ) trộn vào nhau.
- **Khớp cho hết sai số**: khi phần dư đã bằng lượng tử của encoder, mọi cải thiện thêm là khớp nhiễu.

### 04.1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Chỉ cho xe chạy thẳng đều. Khớp được khối lượng thân xe không?</summary>

Không. Chạy đều thì gia tốc bằng 0, khối lượng chỉ xuất hiện qua tải lên ma sát. Phải có đoạn tăng tốc và giảm tốc.
</details>

## 04.2. Khớp và bánh: `armature`, `damping`, `frictionloss` {#joint-id}

### 04.2.1. Bài toán

- **Vào**: log của một khớp quay tự do (bánh **nhấc khỏi sàn**): duty $u_k$ mỗi 20 ms và số xung encoder $n_k$.
- **Ra**: độ khuếch đại $k$ (N·m ứng với duty 1), `damping` $b$ (N·m·s/rad), `frictionloss` $f$ (N·m), `armature` $I_a$ (kg·m²), trễ $L$ (s).

**Tại sao nhấc bánh?** [Mục 2.2](../book/02_wheel_speed_pid.md#identify) khuyên đo khi **có** tải, vì firmware cần tham số lúc chạy thật. MuJoCo thì ngược lại: trọng lượng xe, ma sát sàn do bộ mô phỏng tự tính. Khớp khi có tải rồi đưa vào MJCF là tính tải hai lần.

**Hình dung.** Con quay trên bàn: đẩy một phát rồi buông. Quán tính quyết định nó quay **bao lâu**, cản nhớt quyết định nó chậm lại theo **đường cong**, ma sát khô quyết định nó **dừng hẳn** thay vì chậm mãi.

```mermaid
flowchart LR
    U["duty u(t)"] --> L["trễ L"] --> K["× k"] --> S(("+"))
    S --> J["1 / (I + Iₐ)"] --> W["ω"] --> E["encoder<br/>800 xung/vòng"]
    W -->|"− b·ω"| S
    W -->|"− f·sign ω"| S
```

### 04.2.2. Mô hình toán và chứng minh

Với $J=I+I_a$ ($I$ là quán tính bánh đã biết từ URDF):

$$
J\dot\omega=k\,u(t-L)-b\,\omega-f\operatorname{sign}\omega
$$

**Động cơ DC gộp vào đâu?** Từ [mục 2.2](../book/02_wheel_speed_pid.md#identify), mô-men là $\frac{k_t}R(V_bu-k_e\omega)$. Phần $-\frac{k_tk_e}R\omega$ là cản nhớt, nên $k=\frac{k_tV_b}R$ và $b=b_\text{mech}+\frac{k_tk_e}R$. Phần điện thường chiếm phần lớn $b$. Hệ quả: pin yếu đi làm giảm $k$ nhưng **không** đổi $b$.

**a) Tốc độ ổn định** ($\dot\omega=0$, $u>0$): $k\,u=b\,\omega_{ss}+f$. Vẽ $ku$ theo $\omega_{ss}$ được đường thẳng, dốc $b$, cắt trục tung tại $f$.

**b) Thả trôi** (tắt điện khi đang quay $\omega_0$): $\dot\omega=-\frac{b\omega+f}J$. Đặt $y=\omega+\frac fb$ thì $\dot y=-\frac bJy$, nên

$$
\omega(t)=\left(\omega_0+\frac fb\right)e^{-bt/J}-\frac fb,\qquad t_\text{stop}=\frac Jb\ln\left(1+\frac{b\,\omega_0}f\right)
$$

Tích phân $J\dot\omega=-b\omega-f$ từ 0 tới $t_\text{stop}$ cho góc trôi $\Delta\theta$:

$$
\boxed{\ J\,\omega_0=b\,\Delta\theta+f\,t_\text{stop}\ }
$$

Chỉ còn một ẩn $J$. Góc $\Delta\theta$ đọc thẳng từ encoder, không cần đạo hàm.

**c) Vì sao phải biết trước $k$.** *Mệnh đề: từ log duty và góc, không thể tìm được cả bốn số $k$, $b$, $f$, $J$.* Chứng minh: nhân cả bốn với cùng hằng số $c>0$, phương trình chuyển động chia cho $c$ trở về như cũ, nên quỹ đạo giống hệt. Mọi log đều khớp với vô số bộ số. ∎

Hai cách phá thế bí:

1. Đo $k$ bằng cân: kẹp bánh, cấp duty $u$, cân lò xo ở bán kính $r$ chỉ $F$ (N), $k=\frac{Fr}u$.
2. Chạy lần hai với một **đĩa quán tính đã biết** $\Delta J$ gắn thêm. Khi đó $c$ phải thỏa $c\,(J+\Delta J)=cJ+\Delta J$, chỉ còn $c=1$.

**d) Khớp tự động.** Gọi $\mathbf p$ là logarit của năm tham số, $\boldsymbol\theta(\mathbf p)$ góc mô phỏng tại các mẫu, $\mathbf r=\boldsymbol\theta_\text{meas}-\boldsymbol\theta(\mathbf p)$. Tối thiểu $\lVert\mathbf r\rVert^2$ bằng Levenberg–Marquardt:

$$
\left(\mathbf S^\top\mathbf S+\lambda\operatorname{diag}(\mathbf S^\top\mathbf S)\right)\Delta\mathbf p=\mathbf S^\top\mathbf r,\qquad \mathbf S=\frac{\partial\boldsymbol\theta}{\partial\mathbf p}
$$

- *Vì sao logarit*: tham số luôn dương, và bước nhảy là **tỉ lệ**, nên $10^{-3}$ và $0.5$ được đối xử như nhau.
- *Vì sao so góc, không so tốc độ*: encoder đo góc. Lấy hiệu để ra tốc độ làm nhiễu tăng, xem [mục 2.3](../book/02_wheel_speed_pid.md#speed).
- *Độ tin cậy*: hiệp phương sai $\approx\sigma^2(\mathbf S^\top\mathbf S)^{-1}$. Trị kỳ dị nhỏ của $\mathbf S$ chỉ ra hướng không nhận dạng được.
- *Trễ phải khớp trơn*: lệnh bậc thang trễ đi 0.3 ms không đổi gì nếu bước mô phỏng là 1 ms, đạo hàm bằng 0. Hàm `held` lấy **trung bình** lệnh trong từng bước nên trơn theo $L$.

### 04.2.3. Mã giả

$$
\begin{array}{l}
\textbf{FitJoint}(\text{logs},\ \mathbf p_0):\\
\quad \mathbf p\leftarrow\log\mathbf p_0,\ \lambda\leftarrow10^{-2}\\
\quad \textbf{repeat}\\
\qquad \mathbf r\leftarrow\boldsymbol\theta_\text{meas}-\texttt{rollout}(\mathbf p),\quad \mathbf S\leftarrow\text{central differences of }\texttt{rollout}\\
\qquad \Delta\leftarrow(\mathbf S^\top\mathbf S+\lambda\operatorname{diag}\mathbf S^\top\mathbf S)^{-1}\mathbf S^\top\mathbf r\\
\qquad \textbf{if } \lVert\mathbf r(\mathbf p+\Delta)\rVert<\lVert\mathbf r\rVert:\ \mathbf p\leftarrow\mathbf p+\Delta,\ \lambda\leftarrow\lambda/5\\
\qquad \textbf{else } \lambda\leftarrow5\lambda\\
\quad \textbf{return } e^{\mathbf p},\ \sigma^2(\mathbf S^\top\mathbf S)^{-1}
\end{array}
$$

### 04.2.4. Code chạy được

Mô hình bánh và cách ghi log:

```python title="docs/scripts/mujoco_sysid.py"
--8<-- "docs/scripts/mujoco_sysid.py:plant"
```

Ba thí nghiệm làm tay:

```python title="docs/scripts/mujoco_sysid.py"
--8<-- "docs/scripts/mujoco_sysid.py:hand"
```

Khớp tự động:

```python title="docs/scripts/mujoco_sysid.py"
--8<-- "docs/scripts/mujoco_sysid.py:fit"
```

**Làm trên robot thật.** Firmware repo A in `duty` và `tick` mỗi giây một lần (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/main.cpp:73-85`), quá thưa. Cần ghi vào RAM mỗi chu kỳ 20 ms rồi in ra sau khi thử xong: 210 mẫu × 8 byte cho 4.2 s. `[Đề xuất mới - chưa có trong repo gốc]`

`mujoco.sysid` (`pip install "mujoco[sysid]"`, từ 3.5) làm cùng việc này cho mô hình nhiều khớp: Gauss–Newton, sai phân hữu hạn, `rollout` song song, có khớp cả quán tính 10 tham số. Viết tay một lần để hiểu, sau đó dùng thư viện.

### 04.2.5. Phân tích

- **Độ phức tạp**: mỗi vòng $2n_p+1$ lần mô phỏng cho mỗi log. 5 tham số, 2 log, 4.2 s dữ liệu: khoảng 4 s cho cả quá trình trên một nhân CPU.
- **Tham số chỉnh**: lệnh kích thích. Phải có nhiều mức duty (tách $b$ khỏi $f$), có đoạn tắt điện (thấy $f$), có đảo chiều, có nhảy bậc (thấy $J$ và $L$).
- **Điều kiện thất bại**:
    - **Duty chỉ một mức**: $b$ và $f$ dính nhau.
    - **Ma sát tĩnh lớn hơn ma sát động** (stiction, hiệu ứng Stribeck): MuJoCo chỉ có một `frictionloss`. Hộp số giun rẻ tiền lệch rõ ở duty thấp. Khớp trong vùng tốc độ bạn thật sự dùng.
    - **Khe hở bánh răng** (backlash): góc động cơ khác góc bánh. Triệu chứng là phần dư nhảy bậc mỗi lần đảo chiều.
    - **Pin tụt trong lúc đo**: $k$ trôi. Ghi điện áp, chia duty cho nó.

### 04.2.6. Ví dụ tính số

Robot giấu tham số: $k=0.45$, $b=0.021$, $f=0.055$, $I_a=0.0021$, $L=34$ ms.

**a) Làm tay.** $k=0.45$ biết từ cân lò xo.

*Bước 1*, bốn mức duty, tốc độ ổn định:

| $u$ | 0.3 | 0.5 | 0.7 | 0.9 |
|---|---|---|---|---|
| $ku$ (N·m) | 0.135 | 0.225 | 0.315 | 0.405 |
| $\omega_{ss}$ (rad/s) | 3.809 | 8.097 | 12.386 | 16.666 |

Độ dốc $b=\frac{0.405-0.135}{16.666-3.809}=0.0210$. Cắt trục: $f=0.135-0.0210\cdot3.809=0.0550$.

*Bước 2*, duty 1 rồi tắt: $\omega_0=18.81$ rad/s, encoder đếm thêm 257 xung, tức 2.018 rad. Trừ phần quay trong lúc lệnh tắt còn đang trễ: $18.81\cdot0.034=0.640$, còn $\Delta\theta=1.379$ rad.

*Bước 3*, giải $J\omega_0=b\Delta\theta+f\,t_\text{stop}(J)$. Thử $J=2.176\cdot10^{-3}$:

- $t_\text{stop}=\frac{2.176\cdot10^{-3}}{0.021}\ln\left(1+\frac{0.021\cdot18.81}{0.055}\right)=0.1036\cdot2.102=0.2178$ s
- vế phải $0.021\cdot1.379+0.055\cdot0.2178=0.04094$, vế trái $2.176\cdot10^{-3}\cdot18.81=0.04093$. Khớp.

$I_a=2.176\cdot10^{-3}-7.6\cdot10^{-5}=2.10\cdot10^{-3}$ kg·m². Đúng giá trị giấu.

`armature` lớn gấp **28 lần** quán tính bánh ghi trong URDF. Bỏ nó đi thì bánh mô phỏng tăng tốc nhanh gấp 29 lần bánh thật.

**b) Không biết $k$.** Trị kỳ dị nhỏ nhất của $\mathbf S$ (đã chuẩn hóa cột): một log ra **0.0000**, hướng yếu nhất gồm $k$, $b$, $f$, $I_a$ cùng chiều, đúng như mệnh đề. Thêm log thứ hai với đĩa $\Delta J=0.002$ kg·m²: 0.0185.

**c) Khớp tự động** từ điểm xuất phát sai 2–3 lần, hai log 4.2 s:

| | Xuất phát | Tìm được | Thật | Sai |
|---|---|---|---|---|
| $k$ | 0.8 | 0.45016 | 0.45 | $+0.0\,\%$ |
| $b$ | 0.01 | 0.02101 | 0.021 | $+0.0\,\%$ |
| $f$ | 0.02 | 0.05503 | 0.055 | $+0.0\,\%$ |
| $I_a$ | 0.006 | 0.00210 | 0.0021 | $+0.2\,\%$ |
| $L$ | 10 ms | 33.8 ms | 34 ms | $-0.5\,\%$ |

Phần dư RMS 0.28 xung, sát giới hạn lý thuyết $\frac1{\sqrt{12}}=0.289$ xung của encoder: không còn gì để khớp thêm. Trên một log lạ: bộ số ban đầu sai 915 xung, bộ số đã khớp sai **0.31 xung**.

Sai số thật của $I_a$ gấp 3 lần độ lệch chuẩn mà công thức báo (0.06 %). Công thức giả định nhiễu các mẫu độc lập, còn nhiễu lượng tử thì không. Nhân đôi, nhân ba con số đó khi dùng.

### 04.2.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Tay repo C dùng servo PWM, không có encoder ngoài. Khớp `armature` cho khớp vai thế nào?</summary>

Cần nguồn đo góc độc lập: quay video chậm có thước góc, hoặc gắn IMU lên khâu rồi so $\dot q$. Firmware giới hạn tốc độ lệnh theo `max_speed_dps` cho từng servo, nên trong mô hình phải có bộ giới hạn tốc độ **trước** servo `position`, nếu không sẽ gán nhầm sự chậm chạp đó cho `armature`.
</details>

<details markdown="1">
<summary markdown="span">Khớp ra `frictionloss` 0.055 và `damping` 0.021. Bánh có tự quay được ở duty 0.1 không?</summary>

$ku=0.045<0.055$ N·m: không. Ngưỡng là $u_0=\frac fk=0.122$. Đây chính là `min_duty` của feedforward ở [mục 2.2](../book/02_wheel_speed_pid.md#identify), nhưng đo lúc không tải.
</details>

## 04.3. Độ trễ {#delay}

### 04.3.1. Tại sao cần

Trễ là lý do số một khiến bộ điều khiển đẹp trong mô phỏng lại lắc trên robot. Nó không nằm trong URDF, không nằm trong MJCF mặc định, và cách đo hay dùng nhất (tương quan chéo) cho kết quả **sai gấp đôi**.

### 04.3.2. Hình dung

Tắm vòi nóng lạnh ở khách sạn cũ: vặn, chờ, chưa thấy nóng, vặn thêm, rồi bỏng. Người vặn mạnh tay ($k_p$ lớn) bỏng nặng hơn. Ống càng dài càng phải vặn nhẹ.

```mermaid
flowchart LR
    PC["laptop<br/>tính lệnh"] -->|"Wi-Fi 5–100 ms"| ESP["ESP32<br/>chờ chu kỳ 0–20 ms"]
    ESP -->|"PWM, cuộn dây ~1 ms"| M["động cơ"]
    M --> EN["encoder<br/>lọc 10–30 ms"]
    EN -->|"Wi-Fi 5–100 ms"| PC
```

### 04.3.3. Giải phẫu

**a) Đo bằng tương quan chéo thì được gì?** Tìm độ dịch làm tín hiệu lệnh giống tín hiệu tốc độ nhất. Nhưng bánh có quán tính, tốc độ trễ sau lệnh **thêm** một lượng cỡ $\frac Jb$. Kết quả là trễ cộng quán tính. Sửa bằng cách so với **mô hình không trễ** thay vì so với lệnh: phần quán tính có mặt ở cả hai bên và triệt tiêu.

**b) Giới hạn ổn định.** Vòng hướng của repo A nhìn từ laptop: $\omega_\text{cmd}=k_p(\psi_\text{ref}-\psi)$. Vòng hở gồm tích phân, trễ $L$, giữ mẫu $T_s$ (trễ thêm $\frac{T_s}2$), và vòng tốc độ có hằng số thời gian $T$:

$$
G(s)=\frac{k_p\,e^{-s(L+T_s/2)}}{s\,(1+sT)}
$$

Pha tại $\omega$ là $-\frac\pi2-\omega\left(L+\frac{T_s}2\right)-\arctan\omega T$. Mất ổn định khi pha chạm $-\pi$ mà biên độ còn bằng 1:

$$
\boxed{\ \omega_u\left(L+\tfrac{T_s}2\right)+\arctan\omega_uT=\frac\pi2,\qquad k_{p,\text{max}}=\omega_u\sqrt{1+\omega_u^2T^2}\ }
$$

Khi $T\to0$ và $T_s\to0$: $k_{p,\text{max}}=\frac\pi{2L}$. Quy tắc nhớ: **gấp đôi trễ, chia đôi gain**. Cùng lập luận cho pure pursuit ở [chương 05](../book/05_planning_control.md).

**c) Đưa trễ vào MuJoCo** (từ 3.5):

```xml
<velocity joint="yaw" kv="0.4" delay="0.12" nsample="150"/>
```

- `delay` (s): đọc `ctrl` từ quá khứ. `nsample`: số ô nhớ, chọn $\lceil L_\text{max}/h\rceil$.
- `sensor` cũng có `delay` và `interval` (chu kỳ lấy mẫu).
- Đổi lúc chạy qua `m.actuator_delay[i]`, miễn không vượt $h\cdot$`nsample`.
- Bộ nhớ chỉ được đọc mỗi bước một lần, nên trễ thực tế là bội số của $h$.

```python title="docs/scripts/mujoco_sysid.py"
--8<-- "docs/scripts/mujoco_sysid.py:delay"
```

### 04.3.4. Ví dụ số

**a) Đo trễ**, giá trị thật 34 ms, $\frac Jb=104$ ms, lệnh sóng vuông ngẫu nhiên 7 s:

| Cách | Kết quả |
|---|---|
| tương quan lệnh với tốc độ | **81 ms** |
| tương quan mô hình không trễ với tốc độ | 34.0 ms |
| khớp chung với các tham số khác, [mục 04.2](#joint-id) | 33.8 ms |

**b) Giới hạn $k_p$**, repo A xoay tại chỗ, $T=36$ ms, lệnh 25 Hz:

| Trễ $L$ | 0 | 50 ms | 120 ms | 180 ms |
|---|---|---|---|---|
| $k_{p,\text{max}}$, công thức | 55.5 | 17.9 | 9.7 | 7.0 |

Kiểm bằng mô phỏng: ở 93 % giới hạn dao động tắt, ở 107 % dao động lớn dần, cho cả ba mức trễ khác 0.

### 04.3.5. Bẫy hay gặp

- **`delay` đúng bằng bội của `timestep`**: $0.154-0.034$ có thể ra $0.11999\ldots$ và đọc nhầm ô bên cạnh, trễ thêm một bước. Đo được sai lệch 0.028 rad. Đặt $(n-\frac12)h$ thay cho $nh$ thì khớp tới $10^{-14}$.
- **Đo trễ bằng cách trừ `header.stamp`** của hai máy chưa đồng bộ giờ: ra cả số âm. Xem [mục 06.7](../book/06_perception_microros.md#timing).
- **Chỉ lấy trung bình**: Wi-Fi có đuôi dài. Ghi p50 và p99, dùng p99 để chọn gain.
- **Bù trễ bằng cách tăng `kd`**: đạo hàm của tín hiệu trễ cũng trễ. Giảm $k_p$, hoặc chuyển vòng kín xuống ESP32.

### 04.3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Vì sao repo A đặt PID tốc độ bánh trên ESP32 mà không đặt trên laptop?</summary>

Vòng tốc độ cần băng thông cao, tức gain lớn. Trễ Wi-Fi 50–100 ms khống chế gain ở mức thấp. Trên ESP32 trễ chỉ khoảng một chu kỳ 20 ms. Laptop chỉ gửi mục tiêu, là vòng ngoài chậm.
</details>

## 04.4. Nhiễu cảm biến: encoder và IMU {#noise}

### 04.4.1. Tại sao cần

Bộ lọc chạy hoàn hảo với cảm biến sạch rồi trôi 5° mỗi phút trên robot thật. EKF hỏi "nhiễu bao nhiêu", và phần lớn người dùng điền số đoán. Allan variance cho con số đó từ một log **đứng yên**, không cần thiết bị chuẩn.

### 04.4.2. Hình dung

Lấy trung bình nhiều mẫu thì nhiễu nhanh triệt tiêu, nhưng nếu trung bình quá lâu thì **sự trôi** của cảm biến bắt đầu lộ ra. Allan deviation vẽ đường "trung bình bao lâu thì tốt nhất": đi xuống, chạm đáy, rồi đi lên.

```mermaid
flowchart LR
    R["log đứng yên<br/>1 giờ, 100 Hz"] --> A["chia khối dài τ,<br/>lấy trung bình"] --> D["so hai khối<br/>liền nhau"] --> S["σ(τ)"]
    S -->|"dốc −1/2"| N["N: nhiễu trắng"]
    S -->|"dốc +1/2"| K["K: bias trôi"]
```

### 04.4.3. Giải phẫu

**Mô hình**: $\omega_\text{meas}=\omega+b(t)+n(t)$, $n$ là nhiễu trắng mật độ $N$ (rad/s/√Hz), $\dot b$ là nhiễu trắng mật độ $K$ (rad/s/√s).

**Định nghĩa.** $\bar\omega_i$ là trung bình của khối thứ $i$ dài $\tau$ (s):

$$
\sigma^2(\tau)=\tfrac12\left\langle(\bar\omega_{i+1}-\bar\omega_i)^2\right\rangle
$$

Với góc tích lũy $\theta$, $\bar\omega_i=\frac{\theta(t+\tau)-\theta(t)}\tau$, nên chỉ cần **sai phân bậc hai** của $\theta$: $\theta(t+2\tau)-2\theta(t+\tau)+\theta(t)$. Bản "overlapping" cho $t$ chạy từng mẫu để dùng hết dữ liệu.

**Nhiễu trắng.** Trung bình của nhiễu trắng trong $\tau$ có phương sai $\frac{N^2}\tau$. Hai khối độc lập, hiệu có phương sai $\frac{2N^2}\tau$, nhân $\frac12$ ra $\sigma=\frac N{\sqrt\tau}$.

**Bias trôi.** Hiệu hai trung bình là $\frac1\tau\int_0^\tau[b(t+\tau)-b(t)]\,dt$. Viết theo $\dot b$: trọng số là hình tam giác cao 1, đáy $2\tau$. Phương sai bằng $K^2$ nhân tích phân bình phương tam giác, $\int=\frac{2\tau}3$. Nhân $\frac12$:

$$
\boxed{\ \sigma^2(\tau)=\frac{N^2}\tau+\frac{K^2\tau}3\ }
$$

Đó là điều cần chứng minh. ∎

Đáy ở $\tau^*=\frac{\sqrt3N}K$. Đọc nhanh: $N$ là giá trị của đoạn dốc $-\frac12$ tại $\tau=1$ s, $K$ là giá trị của đoạn dốc $+\frac12$ tại $\tau=3$ s.

IMU thật có thêm đáy phẳng (bias instability) giữa hai đoạn. EKF bậc thấp không mô hình được nó, nên cách làm thông thường là nâng $K$ lên một chút.

**Đưa vào mô phỏng** với chu kỳ $\Delta t$: nhiễu trắng mỗi mẫu có độ lệch chuẩn $\frac N{\sqrt{\Delta t}}$, bias mỗi mẫu nhích $K\sqrt{\Delta t}$. Nhầm hai căn này là lỗi phổ biến nhất.

```python title="docs/scripts/mujoco_sysid.py"
--8<-- "docs/scripts/mujoco_sysid.py:allan"
```

**Encoder** không cần đo: repo A có $\delta=\frac{2\pi}{800}$, sai số phân bố đều, $\sigma=\frac\delta{\sqrt{12}}$. Bridge ở [mục 03.7](03_python_cpp_ros2_bridge.md#bridge) đếm xung nguyên nên đã có sẵn nhiễu này. Hai encoder của repo A chạy **một kênh** (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:14-15`), không biết chiều quay. Bánh bị đẩy ngược vẫn đếm tiến. Muốn thử tình huống đó phải mô phỏng cả lỗi này.

### 04.4.4. Ví dụ số

Gyro giả $N=1.5\cdot10^{-4}$ rad/s/√Hz (0.0086 °/s/√Hz, cỡ IMU tiêu dùng), $K=3\cdot10^{-5}$ rad/s/√s, đứng yên 1 giờ ở 100 Hz:

| $\tau$ (s) | $\sigma$ đo | $\sigma$ công thức |
|---|---|---|
| 0.12 | $4.32\cdot10^{-4}$ | $4.33\cdot10^{-4}$ |
| 1.10 | $1.42\cdot10^{-4}$ | $1.44\cdot10^{-4}$ |
| 9.66 | $7.20\cdot10^{-5}$ | $7.23\cdot10^{-5}$ |
| 84.7 | $1.49\cdot10^{-4}$ | $1.60\cdot10^{-4}$ |

- Khớp ngược: $N=1.50\cdot10^{-4}$ (đúng), $K=2.71\cdot10^{-5}$ (thiếu 10 %). Qua 12 lần thử, $N$ dao động 0.1 %, $K$ dao động 4 % và thiên nhỏ 5 %. $K$ chỉ lộ ra ở $\tau$ dài, nơi 1 giờ dữ liệu chỉ có vài chục khối.
- Đáy: $\tau^*=\sqrt3\cdot\frac{1.5\cdot10^{-4}}{3\cdot10^{-5}}=8.7$ s. Đứng yên lấy bias lúc khởi động 5–10 s là hợp lý, lâu hơn không lợi thêm.
- Tích phân gyro 60 s: $\sigma_\psi=\sqrt{N^2t+\frac{K^2t^3}3}=\sqrt{1.35\cdot10^{-6}+6.48\cdot10^{-5}}=0.0081$ rad $=0.47°$. Mô phỏng 400 lần: 0.0081 rad. Phần bias trôi chiếm 98 % phương sai.

### 04.4.5. Bẫy hay gặp

- **Thuộc tính `noise` của `<sensor>`** trong MJCF **không** thêm nhiễu khi `mj_step`. Phải tự cộng, hoặc dùng `mujoco_ros2_control` (plugin đó có đọc thuộc tính này).
- **Dùng thẳng số trong datasheet**: đó là phần trắng, ở 25 °C, không rung. Động cơ quay làm nhiễu gia tốc kế tăng hàng chục lần. Đo thêm một log lúc bánh quay trên không.
- **`angular_velocity_covariance` trong message là $\sigma^2$ mỗi mẫu**, tức $\frac{N^2}{\Delta t}$, không phải $N$ hay $N^2$.
- **Nhiễu LiDAR**: cộng vào **khoảng cách**, không cộng vào điểm $(x,y)$. Kèm vài phần nghìn tia mất hẳn (`inf`).

### 04.4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Datasheet ghi 0.005 °/s/√Hz. IMU chạy 200 Hz, không lọc. Độ lệch chuẩn mỗi mẫu là bao nhiêu?</summary>

$0.005\cdot\sqrt{200}=0.071$ °/s $=1.2\cdot10^{-3}$ rad/s. Covariance đưa vào message: $1.5\cdot10^{-6}$ (rad/s)².
</details>

## 04.5. Ngẫu nhiên hóa mô phỏng (domain randomization) {#randomization}

### 04.5.1. Tại sao cần

Đo kỹ tới đâu cũng còn thứ thay đổi theo ngày: pin, sàn gạch hay thảm, nhiệt độ mỡ bánh răng, độ trễ Wi-Fi của giờ ăn trưa. Tối ưu trên **một** mô hình là tối ưu cho một ngày không bao giờ lặp lại.

### 04.5.2. Hình dung

Học lái xe chỉ trên một chiếc, một con đường, trời nắng: thuộc lòng chứ chưa biết lái. Đổi xe, đổi đường, đổi thời tiết mỗi buổi thì học được phần **chung**.

```mermaid
flowchart LR
    M["mô hình đã khớp"] --> R1["m₁: nặng hơn, trễ 40 ms"]
    M --> R2["m₂: trơn hơn, trễ 110 ms"]
    M --> R3["m₃: tối hơn, lệch trọng tâm"]
    R1 --> O["chọn tham số có<br/>chi phí trung bình nhỏ nhất"]
    R2 --> O
    R3 --> O
    O --> X["robot thật:<br/>chỉ là một mẫu nữa"]
```

### 04.5.3. Giải phẫu

Thay cho $\min_\pi C(\pi;\,m_0)$, giải

$$
\min_\pi\ \mathbb E_{m\sim\mathcal D}\left[C(\pi;\,m)\right]\approx\min_\pi\frac1M\sum_{i=1}^MC(\pi;\,m_i)
$$

$\pi$: bộ điều khiển hoặc chính sách, $\mathcal D$: phân phối quanh mô hình đã khớp. Độ rộng của $\mathcal D$ lấy từ **độ bất định đo được**, không lấy theo cảm hứng.

| Nhóm | Trường của `mjModel` | Khoảng gợi ý | Lưu ý |
|---|---|---|---|
| khối lượng | `body_mass`, `body_inertia` | ±15 % | nhân **cùng** hệ số cho cả hai |
| trọng tâm | `body_ipos` | ±1 cm | chỉ thân chính |
| ma sát sàn | `geom_friction[:, 0]` | ±30 % | nhớ quy tắc max, [mục 02.5](02_physics_contacts_solvers.md#friction) |
| khớp | `dof_damping`, `dof_frictionloss`, `dof_armature` | 3 lần $\sigma$ của phép khớp, tối thiểu ±20 % | |
| trễ | `actuator_delay` | p5 đến p99 đo được | cần `nsample` đủ lớn |
| camera | `cam_fovy`, `cam_pos`, `cam_quat` | ±3 %, ±3 mm, ±1° | bằng sai số hiệu chuẩn |
| ánh sáng, màu | `light_pos`, `light_diffuse`, `geom_rgba` | rộng | rẻ, cứ làm rộng |
| cảm biến | $N$, $K$, tỉ lệ tia mất | ×0.5 đến ×2 | cộng ở phía bridge |

**`mj_setConst`** phải gọi sau khi đổi khối lượng, quán tính, trọng tâm hoặc `armature`. MuJoCo tính sẵn nhiều đại lượng lúc biên dịch, trong đó có $\hat A$ của [mục 02.3](02_physics_contacts_solvers.md#contact). Không cập nhật thì độ cứng tiếp xúc sai theo.

*Vì sao phải nhân quán tính cùng khối lượng.* Quán tính là $\int\rho(\ldots)dV$. Nhân $\rho$ với $c$ thì khối lượng và cả ba quán tính chính cùng nhân $c$, bất đẳng thức tam giác giữ nguyên. Xê dịch riêng từng quán tính có thể tạo vật thể không tồn tại.

```python title="docs/scripts/mujoco_sysid.py"
--8<-- "docs/scripts/mujoco_sysid.py:random"
```

### 04.5.4. Ví dụ số

**a) Quên `mj_setConst`.** Bi 0.1 kg đổi thành 1 kg: lún 1962 µm nếu quên, 367 µm nếu gọi. 367 µm là con số đúng, vì độ lún không phụ thuộc khối lượng ([mục 02.3](02_physics_contacts_solvers.md#contact)).

**b) Chọn $k_p$ cho vòng hướng repo A** ([mục 04.3](#delay)), chi phí $\int t\,\lvert e\rvert\,dt$ khi xoay 1 rad:

- Tối ưu trên mô hình lý tưởng, không trễ: $k_p=10$.
- Tối ưu trên 12 mô hình, trễ 20–200 ms, quán tính ±20 %: $k_p=3.5$.

Đem thử với các độ trễ cụ thể:

| Trễ thật | $k_p=10$: chi phí / vọt lố | $k_p=3.5$: chi phí / vọt lố |
|---|---|---|
| 0 ms | **0.046** / 2.3° | 0.116 / 0.0° |
| 50 ms | 0.096 / 10.2° | 0.103 / 0.0° |
| 120 ms | 1.097 / 21.7° | **0.116** / 5.1° |
| 180 ms | 1.585 / 32.1° | **0.249** / 14.0° |

Trong phòng lab lý tưởng, bộ số ngẫu nhiên hóa **thua** 2.5 lần. Khi trễ 120 ms, nó thắng 9.5 lần, còn $k_p=10$ thì lắc biên độ 38° và sau 60 s vẫn chưa dừng.

**c) Đừng ngẫu nhiên hóa thứ vô ích.** 20 xe mẫu với khối lượng, ma sát, trọng tâm khác nhau, cùng `/cmd_vel` trong 3 s: điểm cuối chỉ tản 4–5 mm và 0.7°. Vòng tốc độ bánh đã triệt tiêu gần hết. Với bài toán này, trễ và sai bán kính bánh đáng ngẫu nhiên hóa hơn khối lượng.

### 04.5.5. Bẫy hay gặp

- **Khoảng quá rộng**: bộ điều khiển trở nên rụt rè, chậm ở mọi nơi. Thu hẹp bằng phép đo rồi mới nới.
- **Khoảng không chứa robot thật**: trung bình trên 1000 mô hình sai cùng một kiểu vẫn sai. Khớp trước, ngẫu nhiên sau.
- **Đổi tham số giữa chừng một lượt chạy**: ma sát nhảy bậc sinh xung lực. Chỉ đổi lúc `reset`.
- **Sửa thẳng mô hình gốc**: sai số cộng dồn qua mỗi lượt. Luôn sao chép từ bản danh định, như `randomize` làm.

### 04.5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Huấn luyện YOLO cho repo C bằng ảnh MuJoCo. Nên ngẫu nhiên hóa nhóm nào trước?</summary>

Ánh sáng, màu, vân bề mặt, nền, `fovy` và vị trí camera, rồi nhiễu và nhòe ảnh cộng thêm sau khi vẽ. Khối lượng và ma sát không ảnh hưởng tới ảnh. Vẫn cần vài chục ảnh thật để kiểm tra, vì MuJoCo không mô phỏng ống kính và ISP của webcam.
</details>

<details markdown="1">
<summary markdown="span">Có 12 mô hình ngẫu nhiên và bộ số tốt trên cả 12. Làm sao biết nó không chỉ hợp với 12 cái đó?</summary>

Thử trên mẫu mới chưa dùng để chọn, giống tập validation. Bảng ở phần b dùng bốn độ trễ không nằm trong tập 12 mô hình.
</details>

## 04.6. Gazebo, MuJoCo hay Isaac Sim {#tools}

### 04.6.1. Tại sao cần

Chọn sai công cụ tốn vài tuần. Câu hỏi đúng không phải "cái nào tốt nhất" mà là "bài toán của **robot này** hỏng ở đâu": ở tiếp xúc, ở cảm biến, hay ở phần mềm ROS.

### 04.6.2. Hình dung

Gazebo là **xưởng lắp ráp**: mọi dây cắm ROS có sẵn. MuJoCo là **phòng thí nghiệm lực học**: tiếp xúc chính xác, nhanh, nhưng dây tự nối. Isaac Sim là **phim trường**: hình ảnh thật nhất, nghìn cảnh song song, và cần cả một trạm phát điện.

```mermaid
flowchart TB
    Q{"Rủi ro chính ở đâu?"} -->|"tích hợp ROS, Nav2, nhiều cảm biến"| G["Gazebo"]
    Q -->|"tiếp xúc, kẹp, điều khiển, sysid"| M["MuJoCo"]
    Q -->|"ảnh thật, RL nghìn môi trường, có GPU RTX"| I["Isaac Sim / Isaac Lab"]
```

### 04.6.3. Giải phẫu: so sánh

| | Gazebo (Sim) | MuJoCo | Isaac Sim |
|---|---|---|---|
| Vật lý mặc định | DART, tọa độ suy rộng | tọa độ suy rộng, tiếp xúc mềm lồi | PhysX 5, articulation tọa độ rút gọn |
| Phần cứng | CPU, GPU thường | CPU, laptop cũ chạy tốt | GPU RTX, tối thiểu RTX 4080 16 GB theo tài liệu bản mới nhất |
| Song song hàng nghìn | không | CPU đa luồng, hoặc MJX, MuJoCo Warp trên GPU | có, qua Isaac Lab |
| ROS 2 Humble | tốt nhất: Fortress là cặp chính thức, cài bằng apt | tự viết bridge hoặc `mujoco_ros2_control` | đang rút: gói `IsaacSim-ros_workspaces` 6.13.0 (29/10/2026) **đã bỏ** workspace Humble |
| LiDAR, camera, IMU | plugin có sẵn, có nhiễu | có hàm gốc, tự ghép | đẹp nhất: ray tracing |
| Skid-steer, Mecanum | có plugin động học sẵn | làm được đúng vật lý, [mục 02.7](02_physics_contacts_solvers.md#wheels) | làm được, tự dựng con lăn |
| Kẹp vật | hay trượt, rung, cần chỉnh | mạnh nhất, [mục 02.6](02_physics_contacts_solvers.md#slip) | tốt |
| Khớp tham số | tự viết | `mujoco.sysid` có sẵn | tự viết |
| Mô hình robot | SDF, URDF | MJCF, URDF | USD, URDF |

Các ô về cảm biến và kẹp vật của Gazebo, Isaac Sim là nhận định từ tài liệu và kinh nghiệm chung, **không** phải phép đo của trang này. Fortress được hỗ trợ tới 5/2027 theo trang phát hành của Gazebo. Gazebo Classic đã hết hạn từ 1/2025, đừng bắt đầu dự án mới với nó.

### 04.6.4. Ví dụ: chọn cho ba robot trong `_references/`

| Robot | Việc | Chọn | Vì sao |
|---|---|---|---|
| **Repo A**, xe 2 bánh, SLAM, Nav2 | thử launch, costmap, tham số Nav2 | **Gazebo Fortress** | phần khó là tích hợp, vật lý đơn giản. Repo chưa có file Gazebo: thêm plugin DiffDrive và LiDAR vào URDF `[Đề xuất mới - chưa có trong repo gốc]` |
| | chỉnh PID, bù trễ, sai số odometry, méo LiDAR | **MuJoCo**, [bridge 03.7](03_python_cpp_ros2_bridge.md#bridge) | cần trễ, encoder nguyên xung, thời gian chính xác |
| **Repo B**, đội AGV, băng tải, khay lật | tất cả | **MuJoCo** (đang dùng) | tiếp xúc hàng–khay là cốt lõi. Cả kho chạy trên CPU với bước 2 ms, 4 ms khi chạy cả đội (`_references/sorting-robot-sim/sim/scene.py:15`) |
| | huấn luyện nhìn mã QR với ảnh thật | Isaac Sim, nếu có GPU | chất lượng ảnh |
| **Repo C**, tay 5 bậc, camera cổ tay, IBVS | kẹp vật, động lực học, servo | **MuJoCo** với `mujoco_ros2_control` | đã có `ros2_control`, đổi một plugin |
| | sinh ảnh huấn luyện YOLO | Isaac Sim, hoặc MuJoCo với ngẫu nhiên hóa mạnh | tùy GPU |
| | học chính sách RL | MuJoCo Warp hoặc Isaac Lab | song song trên GPU |

Đề xuất cho repo A và C trên một laptop không có RTX: **MuJoCo cho vật lý, Gazebo cho diễn tập hệ thống, robot thật cho phần còn lại**.

### 04.6.5. Bẫy hay gặp

- **Chép tham số ma sát giữa các công cụ.** Mỗi engine có mô hình tiếp xúc riêng. Chép **phép đo** (góc trượt, $\chi$, độ lún), rồi khớp lại.
- **Đánh giá bằng video đẹp.** Đánh giá bằng sai số khi phát lại log thật.
- **Cài Gazebo Harmonic trên Humble** từ `packages.osrfoundation.org`: theo tài liệu Gazebo, gói đó xung đột với `ros-humble-ros-gz*`. Dùng Fortress, hoặc container riêng.
- **MuJoCo Warp chưa bằng MuJoCo CPU**: README của dự án ghi chưa hỗ trợ `PGS` và một số tổ hợp `noslip`. Đọc danh sách đó trước khi chuyển bài toán kẹp lên GPU.

### 04.6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Sinh viên có laptop không GPU rời, muốn làm luận văn "Nav2 cho xe repo A với MPPI". Chọn gì?</summary>

Gazebo Fortress để chạy Nav2 đầy đủ, vì mọi plugin đã có. Thêm một mô hình MuJoCo có trễ và odometry lượng tử để kiểm tra độ bền của tham số MPPI, chạy nhanh hơn thời gian thực nhiều lần ([mục 03.5](03_python_cpp_ros2_bridge.md#cpp) đo được 105 lần). Isaac Sim không chạy được trên máy này.
</details>

## 04.7. Danh sách nghiệm thu {#checklist}

- [ ] Khối lượng, trọng tâm đo bằng cân. Lực lên từng bánh trong mô phỏng khớp với cân dưới 5 %.
- [ ] Mỗi khớp có `armature` khác 0, đo hoặc ước lượng có ghi nguồn.
- [ ] Phát lại một log lạ: sai số góc bánh cỡ 1–3 xung encoder cho mỗi giây.
- [ ] Trễ đo được p50, p99, đã ghi vào `actuator_delay`.
- [ ] Số bánh chạm sàn trung bình bằng số bánh thật, $\chi$ khớp với phép xoay 10 vòng dưới 5 %.
- [ ] $N$, $K$ của IMU từ log của **chính con IMU đó**.
- [ ] Gain cuối cùng thử trên các mẫu ngẫu nhiên chưa dùng để chỉnh.
- [ ] Lần chạy thật đầu tiên: tốc độ 30 %, tay để trên nút dừng.

## Nguồn

- MuJoCo 4.2.0: mục [Delays](https://mujoco.readthedocs.io/en/stable/modeling.html) và README của [`mujoco.sysid`](https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid).
- IEEE Std 952. *Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros*, phụ lục về Allan variance.
- J. Tobin và cộng sự. [*Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World*](https://arxiv.org/abs/1703.06907). IROS 2017.
- [Gazebo Releases](https://gazebosim.org/docs/all/releases), [Installing Gazebo with ROS](https://gazebosim.org/docs/all/ros_installation), [ros_gz README](https://github.com/gazebosim/ros_gz).
- [Isaac Sim Requirements](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html) (đọc qua kết quả tìm kiếm, 12/2026), [IsaacSim-ros_workspaces CHANGELOG](https://github.com/isaac-sim/IsaacSim-ros_workspaces/blob/main/CHANGELOG.md).
- [MuJoCo Warp README](https://github.com/google-deepmind/mujoco_warp).
- Firmware và URDF của các repo trong `_references/`, đường dẫn ghi tại chỗ.
