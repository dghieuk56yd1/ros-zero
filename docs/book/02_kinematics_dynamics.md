# 02. Động học và động lực học

!!! abstract "Bước 9/22 · Tầng 3: Thuật toán tổng quát"
    - **Cần có trước**: [mục 01.5](01_architecture_dds_tf2.md#geometry), đại số tuyến tính, [Bước 5](01_diff_drive_odometry.md).
    - **Học xong làm được**: tính tay máy với tới đâu, cần mô-men bao nhiêu, và viết phương trình cho mọi loại bánh. Chỉ làm xe thì đọc 02.8 trước.
    - **Nối sang bước sau**: **Jacobian** học ở đây là công cụ chính của bộ lọc Kalman ở Bước 10.

Từ góc khớp ra vị trí kẹp, từ vị trí kẹp ngược về góc khớp, mô-men cần để giữ hoặc di chuyển tay, và cách mỗi loại đế xe lăn, trượt trên sàn. Tay máy dùng làm ví dụ xuyên suốt là tay 5 khớp của repo C.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: [`manipulator_dls_ik.py`](../scripts/manipulator_dls_ik.py) (khoảng 25 s) và 22 test trong [`test_manipulator_dls_ik.py`](../scripts/test_manipulator_dls_ik.py). Test đối chiếu động học với module gốc của repo C, đối chiếu mô-men, Jacobian và độ trượt của xe bốn bánh với MuJoCo.
    - **Chỉ đọc code**: node IBVS, planner, cấu hình MoveIt của repo C.
    - **Chưa chạy**: MoveIt, MoveIt Servo, tay máy thật. Khối lượng lấy từ URDF của repo C, quán tính trong URDF đó là số tạm $10^{-4}$ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:97`).

```bash
pip install numpy pytest
python3 docs/scripts/manipulator_dls_ik.py
python3 -m pytest -q docs/scripts/test_manipulator_dls_ik.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Chương này dùng để làm gì |
|---|---|---|
| [Mục 01.5](01_architecture_dds_tf2.md#geometry) | $SO(3)$, $SE(3)$, Rodrigues, $\exp$, $\log$, quaternion | Mọi công thức động học thuận |
| [Mục 01.7](01_architecture_dds_tf2.md#urdf) | URDF thành TF | Nguồn của các frame khớp |
| [Động học vi sai, mục 1.2](01_diff_drive_odometry.md#12-ong-hoc-vi-sai-va-gioi-han-toc-o-banh) | Xe hai bánh vi sai, giảm tốc mà giữ độ cong | Là trường hợp riêng của phương trình bánh tổng quát ở mục 02.8 và là $\chi=1$ của xe skid-steer; cùng ý tưởng giảm tốc ở mục 02.5 |
| [Động học vi sai, mục 1.5](01_diff_drive_odometry.md#calibration) | Đo $r$ và $L$ | $L$ đo được chính là $\chi L$ |

**Ký hiệu chung.** $n$ là số khớp, $\mathbf q\in\mathbb R^n$ góc khớp (rad), $\dot{\mathbf q}$ (rad/s), $\boldsymbol\tau$ mô-men khớp (N·m). Mọi vector viết trong `base_link` trừ khi ghi khác. Twist xếp theo thứ tự $(\mathbf v,\boldsymbol\omega)$ như `geometry_msgs/Twist`.

## 02.1. Động học thuận: DH và PoE {#fk}

### 02.1.1. Tại sao cần

Encoder hoặc servo chỉ cho góc khớp. Muốn biết kẹp đang ở đâu, có chạm bàn không, camera nhìn hướng nào, phải đổi góc khớp ra tư thế của kẹp. Mọi thuật toán sau trong chương đều gọi hàm này.

### 02.1.2. Hình dung

Gập ngón tay: mỗi khớp xoay **tất cả phần phía sau nó**. DH đi từ gốc ra ngọn, đặt một hệ trục mới tại mỗi khớp. PoE không đặt hệ trục nào ở giữa: chỉ ghi lại trục quay trong không gian lúc tay ở tư thế 0, rồi xoay lần lượt từ ngọn về gốc.

```mermaid
flowchart LR
    Q["Góc khớp q"] --> D["DH<br/>4 số mỗi khớp"]
    Q --> P["PoE<br/>1 trục xoắn mỗi khớp"]
    Q --> U["URDF<br/>origin và axis"]
    D --> T["T(q): tư thế kẹp"]
    P --> T
    U --> T
```

### 02.1.3. Giải phẫu

**Tay máy của repo C** (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:21-28,162-185`). Tư thế 0 là tay dựng thẳng đứng.

| Khớp | Chức năng | Trục ở tư thế 0 | Điểm trên trục (m) | Giới hạn (rad) |
|---|---|---|---|---|
| 1 | xoay đế | $z$ | $(0,0,0.060)$ | $[-1.449,\ 1.518]$ |
| 2 | vai | $y$ | $(0,0,0.0925)$ | $[-1.620,\ 1.220]$ |
| 3 | khuỷu | $y$ | $(0,0,0.2125)$ | $[-0.550,\ 1.550]$ |
| 4 | xoay cổ tay | $z$ | $(0,0,0.2525)$ | $[-1.396,\ 1.571]$ |
| 5 | gập cổ tay | $y$ | $(0,0,0.3425)$ | $[-0.611,\ 1.571]$ |

Độ dài đặt tên: $H=0.0925$ (sàn đến vai), $L_1=0.120$ (vai đến khuỷu), $L_2=0.130$ (khuỷu đến khớp 5), $L_3=0.100$ m (khớp 5 đến `tool0`).

**DH chuẩn.** Đặt trục $z_i$ dọc theo trục của khớp $i+1$, trục $x_i$ dọc theo đường vuông góc chung của $z_{i-1}$ và $z_i$. Nhờ hai lựa chọn này, chỉ còn 4 số thay vì 6:

$$
\boxed{{}^{i-1}\mathbf T_i=\operatorname{Rot}_z(\theta_i)\,\operatorname{Trans}_z(d_i)\,\operatorname{Trans}_x(a_i)\,\operatorname{Rot}_x(\alpha_i)}
$$

- $\theta_i$: góc quanh $z_{i-1}$. Với khớp quay, $\theta_i=q_i+\text{offset}_i$ là biến duy nhất.
- $d_i$: khoảng dịch dọc $z_{i-1}$ (m).
- $a_i$: độ dài đường vuông góc chung, dọc $x_i$ (m).
- $\alpha_i$: góc giữa $z_{i-1}$ và $z_i$, quanh $x_i$.

Bảng DH của tay này, `[Đề xuất mới - chưa có trong repo gốc]`:

| $i$ | $a_i$ (m) | $\alpha_i$ | $d_i$ (m) | offset |
|---|---|---|---|---|
| 1 | 0 | $-90°$ | 0.0925 | 0 |
| 2 | 0.120 | 0 | 0 | $-90°$ |
| 3 | 0 | $+90°$ | 0 | $+90°$ |
| 4 | 0 | $-90°$ | 0.130 | 0 |
| 5 | 0.100 | 0 | 0 | $-90°$ |

Hệ trục DH cuối cùng có trục $x$ dọc theo hướng kẹp, còn `tool0` có trục $z$ dọc theo hướng kẹp, nên phải nhân thêm một phép quay cố định. Bảng DH trong comment của URDF (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:5-10`) là của tay trong **bài báo**, khác thứ tự khớp cổ tay. Chính file đó ghi rõ điều này ở dòng 12.

**PoE.** Khớp quay quanh trục đơn vị $\boldsymbol\omega_i$ đi qua điểm $\mathbf p_i$, xét ở tư thế 0. Một điểm $\mathbf x$ gắn với phần phía sau có vận tốc $\boldsymbol\omega_i\times(\mathbf x-\mathbf p_i)=\boldsymbol\omega_i\times\mathbf x+\mathbf v_i$, với

$$
\mathbf v_i=-\boldsymbol\omega_i\times\mathbf p_i,\qquad \mathcal S_i=\begin{bmatrix}\mathbf v_i\\ \boldsymbol\omega_i\end{bmatrix}
$$

$\mathbf v_i$ là vận tốc của điểm đang đi qua gốc tọa độ. Quay góc $q_i$ là nghiệm của phương trình vi phân đó sau $q_i$ giây, tức $e^{\hat{\mathcal S}_iq_i}$ của [mục 01.5](01_architecture_dds_tf2.md#geometry).

Gọi $\mathbf M$ là tư thế kẹp khi $\mathbf q=\mathbf 0$. Quay khớp $n$ trước: các trục $1..n-1$ vẫn đứng yên nên $\mathcal S_n$ còn đúng, kẹp ở $e^{\hat{\mathcal S}_nq_n}\mathbf M$. Rồi quay khớp $n-1$: trục của nó cũng chưa bị ai dời. Lặp đến khớp 1:

$$
\boxed{\mathbf T(\mathbf q)=e^{\hat{\mathcal S}_1q_1}\,e^{\hat{\mathcal S}_2q_2}\cdots e^{\hat{\mathcal S}_nq_n}\,\mathbf M}
$$

Trục xoắn của tay repo C, theo thứ tự $(\mathbf v,\boldsymbol\omega)$:

$$
\begin{aligned}
\mathcal S_1&=(0,0,0,\ 0,0,1) & \mathcal S_2&=(-0.0925,0,0,\ 0,1,0) & \mathcal S_3&=(-0.2125,0,0,\ 0,1,0)\\
\mathcal S_4&=(0,0,0,\ 0,0,1) & \mathcal S_5&=(-0.3425,0,0,\ 0,1,0) & \mathbf M&:\ \mathbf p=(0,0,0.4425),\ \mathbf R=\mathbf I
\end{aligned}
$$

Kiểm một trục: $\mathbf v_2=-\hat{\mathbf y}\times(0,0,0.0925)=-(0.0925,0,0)$. ✓

### 02.1.4. Mã giả và code

```text
function FK_DH(q):   T <- I;  for i = 1..n: T <- T * RotZ(q_i + off_i) TransZ(d_i) TransX(a_i) RotX(alpha_i)
function FK_POE(q):  T <- I;  for i = 1..n: T <- T * EXP(S_i * q_i);   return T * M
```

=== "Theo URDF"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:arm"
    ```

=== "PoE"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:poe"
    ```

=== "DH"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:dh"
    ```

**Độ phức tạp**: $O(n)$ cho cả ba cách. **Chọn cách nào**: có URDF thì dùng thẳng URDF hoặc PoE; DH khi cần viết nghiệm giải tích hoặc đọc tài liệu cũ. DH có hai quy ước (chuẩn và sửa đổi), cùng bảng số cho hai robot khác nhau.

### 02.1.5. Ví dụ số

Tư thế tìm vật của repo C, $\mathbf q=(0,0,1.38,0,1.45)$ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:43`). Khớp 1 và 4 bằng 0 nên tay nằm trong mặt phẳng $xz$, tính tay được:

1. Khuỷu: $z=0.0925+0.120=0.2125$, $x=0$.
2. Cẳng tay nghiêng $1.38$ rad: $x=0.130\sin1.38=0.1276$, $z=0.2125+0.130\cos1.38=0.2372$.
3. Bàn kẹp nghiêng $1.38+1.45=2.83$ rad: $x=0.1276+0.100\sin2.83=\mathbf{0.1583}$, $z=0.2372+0.100\cos2.83=\mathbf{0.1420}$ m.

URDF, PoE và DH cùng cho $(0.1583,\ 0,\ 0.1420)$, hướng kẹp $(0.3066,\ 0,\ -0.9518)$: chúi xuống, lệch 17.9° so với phương thẳng đứng.

### 02.1.6. Bẫy hay gặp

- **Trộn DH chuẩn với DH sửa đổi** (Craig): thứ tự bốn phép nhân khác nhau.
- **Quên offset** khi tư thế 0 của servo khác tư thế 0 của DH.
- **Hai trục song song** (khớp 2, 3, 5): đường vuông góc chung không duy nhất, $d_i$ chọn tùy ý. Hai trục **gần** song song thì $d_i$ rất lớn và nhạy với sai số đo. PoE không gặp chuyện này.
- **PoE với trục đo ở tư thế khác 0**: $\mathcal S_i$ và $\mathbf M$ phải lấy ở cùng một tư thế.

### 02.1.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Tính vị trí kẹp khi chỉ khớp 2 quay 90°, các khớp khác bằng 0.</summary>

Tay nằm ngang: $x=0.120+0.130+0.100=0.350$, $z=0.0925$. URDF chỉ cho khớp 2 đến 1.22 rad (69.9°) nên tay thật không làm được, nhưng công thức vẫn đúng.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao khớp 4 có cùng trục xoắn với khớp 1?</summary>

Ở tư thế 0 tay dựng thẳng, cả hai trục đều là trục $z$ của đế. Đó cũng là một tư thế kỳ dị: hai khớp làm cùng một việc.
</details>

## 02.2. Jacobian hình học và giải tích {#jacobian}

### 02.2.1. Tại sao cần

Động học thuận trả lời "ở đâu". Để điều khiển, cần trả lời "quay khớp này 0.1 rad/s thì kẹp chạy nhanh bao nhiêu, về đâu", và chiều ngược lại. Cùng ma trận đó còn đổi lực ở kẹp thành mô-men ở khớp.

### 02.2.2. Hình dung

Cột $i$ của Jacobian là **vận tốc của kẹp khi chỉ khớp $i$ quay 1 rad/s**. Khớp quay như một cánh tay đòn: kẹp càng xa trục thì chạy càng nhanh, và luôn chạy vuông góc với cánh tay đòn.

```mermaid
flowchart LR
    A["Trục z_i của khớp i"] --> C["z_i × (p − p_i)<br/>vận tốc dài"]
    B["Cánh tay đòn<br/>p − p_i"] --> C
    A --> W["z_i<br/>vận tốc góc"]
    C --> J["Cột i của J"]
    W --> J
    J --> V["J q̇ = twist của kẹp"]
    J --> F["Jᵀ F = mô-men khớp"]
```

### 02.2.3. Giải phẫu

**Jacobian hình học.** $\mathbf z_i$, $\mathbf p_i$ là trục và điểm trên trục của khớp $i$ tại $\mathbf q$ hiện tại, $\mathbf p$ là vị trí kẹp. Vật rắn quay quanh trục cho $\mathbf v=\boldsymbol\omega\times(\mathbf p-\mathbf p_i)$. Vận tốc cộng được, nên

$$
\boxed{\begin{bmatrix}\mathbf v\\ \boldsymbol\omega\end{bmatrix}=\mathbf J(\mathbf q)\,\dot{\mathbf q},\qquad
\mathbf J_i=\begin{bmatrix}\mathbf z_i\times(\mathbf p-\mathbf p_i)\\ \mathbf z_i\end{bmatrix}}
$$

Khớp tịnh tiến có $\mathbf J_i=(\mathbf z_i,\mathbf 0)$. Ba hàng đầu có đơn vị m/rad, ba hàng cuối không thứ nguyên.

**Jacobian giải tích.** Nếu hướng của kẹp mô tả bằng roll, pitch, yaw $\boldsymbol\Phi$ thì cần $\dot{\boldsymbol\Phi}$ chứ không phải $\boldsymbol\omega$. Theo [mục 01.5](01_architecture_dds_tf2.md#geometry), $\boldsymbol\omega=\mathbf B(\boldsymbol\Phi)\dot{\boldsymbol\Phi}$ với $\det\mathbf B=\cos(\text{pitch})$:

$$
\begin{bmatrix}\dot{\mathbf p}\\ \dot{\boldsymbol\Phi}\end{bmatrix}=\underbrace{\begin{bmatrix}\mathbf I&\mathbf 0\\ \mathbf 0&\mathbf B^{-1}\end{bmatrix}\mathbf J}_{\mathbf J_a}\,\dot{\mathbf q}
$$

$\mathbf J_a$ có thêm điểm kỳ dị ở pitch ±90° dù tay máy vẫn cử động bình thường. Repo C dùng Jacobian hình học, tính bằng sai phân (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:84`).

**Lực.** Công suất ở kẹp bằng công suất ở khớp: $\mathbf F^\top\mathbf J\dot{\mathbf q}=\boldsymbol\tau^\top\dot{\mathbf q}$ với mọi $\dot{\mathbf q}$, nên

$$
\boldsymbol\tau=\mathbf J^\top\mathbf F
$$

$\mathbf F=(\mathbf f,\mathbf m)$ là lực (N) và mô-men (N·m) mà kẹp tác dụng ra ngoài.

```text
function JACOBIAN(q):
    compute every joint frame and the tool position p         # one forward pass
    for i = 1..n:  z <- axis of joint i in the base frame;  J[:, i] <- [ z x (p - p_i) ; z ]
```

```python title="docs/scripts/manipulator_dls_ik.py"
--8<-- "docs/scripts/manipulator_dls_ik.py:jacobian"
```

**Độ phức tạp**: $O(n)$ sau một lần động học thuận. Sai phân tốn $n$ lần động học thuận, tức $O(n^2)$.

### 02.2.4. Ví dụ số

Vẫn ở $\mathbf q=(0,0,1.38,0,1.45)$, cột 2 (vai):

1. $\mathbf z_2=\hat{\mathbf y}$, $\mathbf p-\mathbf p_2=(0.1583,\ 0,\ 0.1420-0.0925)=(0.1583,\ 0,\ 0.0495)$.
2. $\hat{\mathbf y}\times(x,0,z)=(z,0,-x)$, nên $\mathbf J_2=(0.0495,\ 0,\ -0.1583,\ 0,\ 1,\ 0)$.
3. Vai võng 2° $=0.0349$ rad: kẹp hạ $0.1583\cdot0.0349=5.5$ mm.

Nhật ký repo C ghi võng 2° làm kẹp thấp 8 mm (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:253`). Con số đó ứng với tầm với $\frac{0.008}{0.0349}=0.229$ m, hợp lý cho lúc với tới vật trên bàn.

Lực: kẹp ấn xuống bàn 2 N, bàn đẩy lại. $\mathbf F=(0,0,-2)$ cho $\tau_2=-0.1583\cdot(-2)=0.317$ N·m, hơn một phần ba mô-men của servo vai.

### 02.2.5. Bẫy hay gặp

- **Sai frame.** $\mathbf J$ trong frame đế và trong frame kẹp khác nhau: ${}^{tip}\mathbf J=\operatorname{diag}(\mathbf R^\top,\mathbf R^\top)\,{}^{base}\mathbf J$. Hàm của repo C mặc định `frame="tip"`.
- **Đưa $\dot{\boldsymbol\Phi}$ vào chỗ của $\boldsymbol\omega$**: chỉ đúng khi góc nhỏ.
- **Trừ hai bộ góc Euler để lấy sai số hướng.** Dùng $\log(\mathbf R^*\mathbf R^\top)$.
- **Trộn đơn vị**: hàng m và hàng rad nằm chung một ma trận nên $\|\mathbf J\|$ và số điều kiện phụ thuộc việc dùng m hay mm.

### 02.2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Khớp 1 đóng góp vận tốc gì cho kẹp khi kẹp nằm đúng trên trục $z$ của đế?</summary>

$\mathbf z_1\times(\mathbf p-\mathbf p_1)=\mathbf 0$ vì hai vector song song. Khớp 1 chỉ xoay hướng kẹp. Đây là một điểm kỳ dị của bài toán vị trí.
</details>

<details markdown="1">
<summary markdown="span">2. Tay 5 khớp có đi theo twist 6 chiều bất kỳ được không?</summary>

Không. $\mathbf J$ có 5 cột nên hạng tối đa là 5. Repo C ghi đúng lý do này khi chọn gửi lệnh theo khớp (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/servo.yaml:5-6`).
</details>

## 02.3. Điểm kỳ dị, SVD và độ khéo (manipulability) {#singularity}

### 02.3.1. Tại sao cần

Ở vài tư thế, kẹp không thể chạy theo một hướng nào đó dù khớp quay nhanh đến đâu. Ở **gần** các tư thế đó, một chuyển động nhỏ của kẹp đòi khớp quay rất nhanh, servo không theo kịp và tay văng khỏi đường. Cần một con số báo trước.

### 02.3.2. Hình dung

Cho mọi khớp quay với tổng "nỗ lực" bằng 1. Các vận tốc kẹp đạt được tạo thành một **ellipsoid**. Tròn thì hướng nào cũng dễ. Dẹt thì có một hướng khó. Dẹt hẳn thành đĩa là kỳ dị.

```mermaid
flowchart LR
    B["Quả cầu ‖q̇‖ ≤ 1"] -->|"Vᵀ: xoay"| B2["Quả cầu"]
    B2 -->|"Σ: kéo dài từng trục σ_i"| E["Ellipsoid"]
    E -->|"U: xoay"| V["Vận tốc kẹp<br/>bán trục σ_i u_i"]
```

### 02.3.3. Giải phẫu

**SVD.** Với $m$ là số chiều của nhiệm vụ, mọi ma trận $\mathbf J\in\mathbb R^{m\times n}$ viết được

$$
\mathbf J=\mathbf U\boldsymbol\Sigma\mathbf V^\top=\sum_{i=1}^{m}\sigma_i\,\mathbf u_i\mathbf v_i^\top,\qquad\sigma_1\ge\cdots\ge\sigma_m\ge0
$$

Đọc: quay khớp theo mẫu $\mathbf v_i$ với độ lớn 1 thì kẹp chạy theo hướng $\mathbf u_i$ với tốc độ $\sigma_i$.

**Ellipsoid.** Tập $\{\mathbf J\dot{\mathbf q}:\|\dot{\mathbf q}\|\le1\}$, khi $\mathbf J$ đủ hạng, là $\mathbf v^\top(\mathbf J\mathbf J^\top)^{-1}\mathbf v\le1$: ellipsoid có bán trục $\sigma_i\mathbf u_i$. Từ $\mathbf J\mathbf J^\top=\mathbf U\boldsymbol\Sigma\boldsymbol\Sigma^\top\mathbf U^\top$:

$$
\boxed{w=\sqrt{\det(\mathbf J\mathbf J^\top)}=\prod_{i=1}^m\sigma_i}
$$

$w$ tỉ lệ với thể tích ellipsoid (Yoshikawa). $w=0$ khi và chỉ khi kỳ dị.

**Tốc độ khớp cần thiết.** Nghiệm có chuẩn nhỏ nhất của $\mathbf J\dot{\mathbf q}=\mathbf v$ là $\dot{\mathbf q}=\sum_i\frac{\mathbf u_i^\top\mathbf v}{\sigma_i}\mathbf v_i$. Chuyển động dọc hướng yếu $\mathbf u_m$ bị chia cho $\sigma_{min}$: đó là chỗ nổ. Ngược lại, theo hướng đó tay chịu lực tốt nhất, vì $\boldsymbol\tau=\mathbf J^\top\mathbf f$ có độ lớn $\sigma_{min}\|\mathbf f\|$.

**Ba con số, ba việc:**

| Chỉ số | Trả lời câu hỏi | Nhược điểm |
|---|---|---|
| $w$ | So hai tư thế, tối ưu vị trí đặt robot | Lớn vẫn có thể đang dẹt; phụ thuộc đơn vị |
| $\kappa=\sigma_1/\sigma_m$ | Ellipsoid dẹt bao nhiêu | Không cho biết ellipsoid to hay nhỏ |
| $\sigma_{min}$ | Khớp phải quay nhanh tối đa bao nhiêu | Trả lời trực tiếp nhất cho giới hạn tốc độ |

MoveIt Servo của repo C giảm tốc và dừng theo ngưỡng 17 và 30 (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/servo.yaml:30-31`). Servo tính trên Jacobian riêng của nó, nên không so thẳng với $\kappa$ trong bảng dưới.

### 02.3.4. Ví dụ số

Jacobian vị trí ($m=3$) với các khớp 1, 2, 3, 5; khớp 4 khóa như khi repo C chạy IBVS (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:4`):

| Tư thế | $\sigma_1,\sigma_2,\sigma_3$ (m/rad) | $w$ | $\kappa$ | Hướng yếu |
|---|---|---|---|---|
| Tìm vật | 0.228, 0.158, 0.124 | $4.5\cdot10^{-3}$ | 1.8 | gần $x$ |
| Gắp ở $x=0.22$ m | 0.302, 0.220, 0.112 | $7.4\cdot10^{-3}$ | 2.7 | chéo $xz$ |
| Kẹp cách trục đế 20 mm | 0.275, 0.118, **0.020** | $6.5\cdot10^{-4}$ | 13.7 | $y$ |
| Duỗi ngang | 0.431, 0.350, **0** | 0 | $\infty$ | $x$ |
| Dựng thẳng | 0.431, **0, 0** | 0 | $\infty$ | $y$ và $z$ |

Hai loại kỳ dị: **biên tầm với** (duỗi thẳng, không vươn thêm được) và **bên trong** (kẹp nằm trên trục đế, không chạy ngang được). Loại sau nguy hiểm hơn vì nằm giữa vùng làm việc.

Kiểm dòng thứ ba bằng tay: gần trục đế, chỉ khớp 1 tạo được vận tốc $y$, với cánh tay đòn $\rho=0.02$ m. Nên $\sigma_{min}=\rho$, và chạy ngang $0.1$ m/s cần $\frac{0.1}{0.02}=5$ rad/s, trong khi URDF chỉ cho 1.5 rad/s.

### 02.3.5. Bẫy hay gặp

- **Chỉ nhìn $w$**: so $w$ của hai robot khác kích thước là vô nghĩa.
- **Lấy $\kappa$ của Jacobian 6 hàng**: m và rad lẫn nhau. Tách phần vị trí, hoặc chia hàng dài cho một độ dài đặc trưng.
- **Tay 5 khớp với $\mathbf J$ sáu hàng**: $\det(\mathbf J\mathbf J^\top)=0$ ở **mọi** tư thế. Chỉ xét đúng các chiều của nhiệm vụ.
- **Tránh kỳ dị bằng cách né một điểm**: vùng xấu là cả lân cận, nơi $\sigma_{min}<\frac{\|\mathbf v\|}{\dot q_{max}}$.

### 02.3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Muốn chạy 0.05 m/s theo mọi hướng với khớp tối đa 1.5 rad/s, cần $\sigma_{min}$ bao nhiêu?</summary>

$\sigma_{min}\ge0.05/1.5=0.033$ m/rad là đủ, vì $\|\dot{\mathbf q}\|\le\|\mathbf v\|/\sigma_{min}$ và mỗi khớp không vượt quá chuẩn đó.
</details>

<details markdown="1">
<summary markdown="span">2. Duỗi thẳng tay là kỳ dị. Vì sao người ta vẫn duỗi thẳng tay khi đẩy vật nặng?</summary>

Theo hướng yếu $\sigma\approx0$, lực ở kẹp gần như không cần mô-men khớp: $\tau=\sigma f$. Khung xương chịu lực thay cơ.
</details>

## 02.4. Động học nghịch giải tích {#ik-analytic}

### 02.4.1. Tại sao cần

Đề bài thật luôn là chiều ngược: chai ở $(0.20,\,0.05,\,0.05)$ m, khớp phải quay bao nhiêu? Nếu tay đủ đơn giản, có công thức cho **mọi** nghiệm, không lặp, không phụ thuộc điểm xuất phát.

### 02.4.2. Hình dung

Xoay đế cho tay hướng về phía vật. Từ đó mọi thứ nằm trong một mặt phẳng. Lùi từ kẹp về cổ tay, rồi vai, khuỷu, cổ tay tạo thành **tam giác biết ba cạnh**. Tam giác có thể gập về hai phía: hai nghiệm.

```mermaid
flowchart LR
    P["Đích p, góc kẹp φ"] --> Q1["q1 = atan2(y, x)"]
    Q1 --> W["Điểm cổ tay (w_r, w_z)"]
    W --> C{"cos q3 trong<br/>[−1, 1]?"}
    C -->|không| X["Ngoài tầm với"]
    C -->|có| Q3["q3 = ± arccos"]
    Q3 --> Q2["q2"]
    Q2 --> Q5["q5 = φ − q2 − q3"]
    Q5 --> L["Lọc theo giới hạn khớp"]
```

### 02.4.3. Giải phẫu

Khóa $q_4=0$. Đặt $\varphi$ là góc giữa hướng kẹp và phương thẳng đứng lên; $\varphi=\pi$ là chúc thẳng xuống. Đích $\mathbf p=(x,y,z)$.

1. **Đế.** Mặt phẳng của tay chứa trục $z$ và đích: $q_1=\operatorname{atan2}(y,x)$. Đặt $\rho=\sqrt{x^2+y^2}$.
2. **Lùi về cổ tay** một đoạn $L_3$ ngược hướng kẹp: $w_r=\rho-L_3\sin\varphi$, $w_z=z-H-L_3\cos\varphi$ (tính từ vai).
3. **Khuỷu.** Hai đoạn $L_1$ và $L_2$ lệch nhau góc $q_3$. Bình phương khoảng cách vai đến cổ tay:

    $$
    w_r^2+w_z^2=L_1^2+L_2^2+2L_1L_2\cos q_3\ \Rightarrow\
    \cos q_3=\frac{w_r^2+w_z^2-L_1^2-L_2^2}{2L_1L_2},\qquad q_3=\pm\arccos(\cdot)
    $$

4. **Vai.** Góc của đoạn vai đến cổ tay (đo từ phương đứng) trừ góc trong tam giác:

    $$
    q_2=\operatorname{atan2}(w_r,w_z)-\operatorname{atan2}(L_2\sin q_3,\ L_1+L_2\cos q_3)
    $$

5. **Cổ tay.** Các góc nghiêng cộng dồn: $q_5=\varphi-q_2-q_3$.

$|\cos q_3|>1$ nghĩa là đích ngoài tầm với. Tay có 4 khớp dùng được cho 3 tọa độ nên $\varphi$ là tham số tự do: quét $\varphi$ rồi chọn nghiệm xa giới hạn khớp nhất.

**Khi nào có nghiệm giải tích?** Tay 6 khớp có ba trục liên tiếp cắt nhau tại một điểm (cổ tay cầu) hoặc ba trục liên tiếp song song thì tách được thành các bài toán nhỏ (tiêu chuẩn Pieper). Số nghiệm tối đa của tay 6 khớp quay tổng quát là 16.

```text
function IK_ANALYTIC(p, phi):
    q1 <- atan2(y, x);  (w_r, w_z) <- wrist point;  c <- cos(q3) from the law of cosines
    if |c| > 1: return no solution
    for q3 in { +acos(c), -acos(c) }:  q2, q5 <- closed form;  keep it if inside the joint limits
    return the solution closest to the current q
```

```python title="docs/scripts/manipulator_dls_ik.py"
--8<-- "docs/scripts/manipulator_dls_ik.py:analytic"
```

Repo C không dùng công thức này: phần gắp dùng IK số, MoveIt dùng `pick_ik` chỉ theo vị trí (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/kinematics.yaml:3,9`). Nghiệm giải tích ở đây là `[Đề xuất mới - chưa có trong repo gốc]`. **Độ phức tạp**: $O(1)$ mỗi nghiệm.

### 02.4.4. Ví dụ số

$\mathbf p=(0.20,\ 0.05,\ 0.05)$ m, $\varphi=160°$:

1. $q_1=\operatorname{atan2}(0.05,0.20)=0.2450$, $\rho=0.2062$.
2. $w_r=0.2062-0.1\cdot0.3420=0.1720$; $w_z=0.05-0.0925+0.1\cdot0.9397=0.0515$.
3. $\cos q_3=\frac{0.02957+0.00265-0.0144-0.0169}{0.0312}=0.0294$, $q_3=\pm1.5414$.
4. Khuỷu $+$: $q_2=1.2800-0.8095=0.4704$. Rồi $q_5=2.7925-0.4704-1.5414=0.7807$.

| Nghiệm | $\mathbf q$ (rad) | Trong giới hạn? |
|---|---|---|
| khuỷu $+$ | $(0.245,\ 0.470,\ 1.541,\ 0,\ 0.781)$ | có, khớp 3 chỉ còn cách giới hạn 0.009 rad |
| khuỷu $-$ | $(0.245,\ 2.090,\ -1.541,\ 0,\ 2.244)$ | không, vi phạm ba khớp |

Thay ngược vào động học thuận: sai số dưới $10^{-16}$ m.

### 02.4.5. Bẫy hay gặp

- **Dùng `atan(y/x)` thay `atan2`**: sai góc phần tư và chia cho 0.
- **`arccos` nhận 1.0000001** do làm tròn khi đích ở đúng biên: ra NaN. Kiểm tra trước khi gọi.
- **Chỉ giữ một nghiệm**: tay báo "không với tới" trong khi nghiệm kia dùng được.
- **Nhảy nghiệm giữa đường đi**: chọn nghiệm gần $\mathbf q$ hiện tại nhất, không chọn lại từ đầu ở mỗi điểm.

### 02.4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Với $\varphi=180°$ và $z=0.03$ m, xa nhất là bao nhiêu?</summary>

$w_z=0.03-0.0925+0.1=0.0375$. Cổ tay cách vai tối đa $0.25$ m: $w_r=\sqrt{0.25^2-0.0375^2}=0.2472$ m, và $\rho=w_r$ vì $\sin\varphi=0$. Giới hạn khớp 2 còn làm con số thật nhỏ hơn.
</details>

<details markdown="1">
<summary markdown="span">2. Điều gì xảy ra với $q_1$ khi đích nằm đúng trên trục đế?</summary>

$x=y=0$: `atan2(0, 0)` không có nghĩa hình học, mọi $q_1$ đều đúng. Đây lại là điểm kỳ dị bên trong của mục 02.3.
</details>

## 02.5. Động học nghịch số: từ chuyển vị đến Levenberg-Marquardt {#ik-numeric}

### 02.5.1. Tại sao cần

Nhiều tay không có nghiệm giải tích, hoặc nhiệm vụ không phải một tư thế đầy đủ (chỉ vị trí, chỉ giữ vật ở giữa ảnh). IK số chỉ cần $\mathbf J$ và sai số, đổi nhiệm vụ là đổi vài hàng. Cái giá: phải lặp, có thể kẹt, và phải xử lý kỳ dị.

### 02.5.2. Hình dung

Đứng trên đồi trong sương, muốn xuống đáy. **Transpose** đi theo hướng dốc nhất. **Pseudo-inverse** tin bản đồ phẳng quanh chân và nhảy thẳng tới đáy của bản đồ đó. **DLS** cũng nhảy nhưng buộc dây vào thắt lưng: dây $\lambda$ càng ngắn, bước càng nhỏ. **LM** tự nới dây khi nhảy trúng, tự thu lại khi nhảy hụt.

```mermaid
flowchart TB
    S["q hiện tại"] --> E["e = p* − p(q)"]
    E --> T{"‖e‖ đủ nhỏ?"}
    T -->|có| D["Xong"]
    T -->|không| J["Tính J(q)"]
    J --> M["Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e"]
    M --> L["Giới hạn bước, giới hạn khớp"]
    L --> K{"LM: sai số giảm?"}
    K -->|"có: giảm λ"| S
    K -->|"không: bỏ bước, tăng λ"| J
```

### 02.5.3. Giải phẫu

Khai triển bậc nhất: $\mathbf p(\mathbf q+\Delta\mathbf q)\approx\mathbf p(\mathbf q)+\mathbf J\Delta\mathbf q$. Cần $\mathbf J\Delta\mathbf q\approx\mathbf e$, với $\mathbf e=\mathbf p^*-\mathbf p(\mathbf q)$.

**Jacobian transpose.** Giảm $V=\frac12\|\mathbf e\|^2$. Gradient theo $\mathbf q$ là $-\mathbf J^\top\mathbf e$, nên bước $\Delta\mathbf q=\alpha\mathbf J^\top\mathbf e$ luôn làm $V$ giảm khi $\alpha$ đủ nhỏ:

$$
\Delta V\approx-\alpha\,\|\mathbf J^\top\mathbf e\|^2\le0
$$

$\alpha$ tốt nhất làm $\|\mathbf e-\alpha\mathbf J\mathbf J^\top\mathbf e\|$ nhỏ nhất: $\alpha=\frac{\mathbf e\cdot\mathbf J\mathbf J^\top\mathbf e}{\|\mathbf J\mathbf J^\top\mathbf e\|^2}$. Không cần nghịch đảo ma trận, nhưng hội tụ chậm.

**Pseudo-inverse.** Trong các nghiệm của $\mathbf J\Delta\mathbf q=\mathbf e$, chọn nghiệm ngắn nhất: $\Delta\mathbf q=\mathbf J^\#\mathbf e$. Khi đủ hạng, $\mathbf J^\#=\mathbf J^\top(\mathbf J\mathbf J^\top)^{-1}$. Gần kỳ dị thì nổ như $1/\sigma_{min}$.

**Damped Least Squares.** Phạt cả sai số lẫn độ dài bước:

$$
\min_{\Delta\mathbf q}\ \|\mathbf J\Delta\mathbf q-\mathbf e\|^2+\lambda^2\|\Delta\mathbf q\|^2
$$

1. Đạo hàm bằng 0: $\mathbf J^\top(\mathbf J\Delta\mathbf q-\mathbf e)+\lambda^2\Delta\mathbf q=\mathbf 0$, tức $(\mathbf J^\top\mathbf J+\lambda^2\mathbf I)\Delta\mathbf q=\mathbf J^\top\mathbf e$.
2. Dùng đẳng thức $(\mathbf J^\top\mathbf J+\lambda^2\mathbf I)\mathbf J^\top=\mathbf J^\top(\mathbf J\mathbf J^\top+\lambda^2\mathbf I)$ (khai triển hai vế thấy ngay) để đổi sang ma trận nhỏ $m\times m$:

$$
\boxed{\Delta\mathbf q=\mathbf J^\top(\mathbf J\mathbf J^\top+\lambda^2\mathbf I)^{-1}\mathbf e}
$$

$\lambda$ có cùng đơn vị với $\sigma$ (m/rad). Viết bằng SVD:

$$
\Delta\mathbf q=\sum_i\frac{\sigma_i}{\sigma_i^2+\lambda^2}(\mathbf u_i^\top\mathbf e)\,\mathbf v_i
$$

**Mệnh đề 1.** $\frac{\sigma}{\sigma^2+\lambda^2}\le\frac1{2\lambda}$ với mọi $\sigma\ge0$, nên $\|\Delta\mathbf q\|\le\frac{\|\mathbf e\|}{2\lambda}$.
*Chứng minh.* $(\sigma-\lambda)^2\ge0$ cho $\sigma^2+\lambda^2\ge2\sigma\lambda$. Dấu bằng tại $\sigma=\lambda$. Các $\mathbf v_i$ trực chuẩn nên chặn từng hệ số là chặn được chuẩn. ∎

Ba vùng: $\sigma\gg\lambda$ thì giống pseudo-inverse; $\sigma=\lambda$ thì hệ số lớn nhất; $\sigma\ll\lambda$ thì hệ số tiến về 0, tay **bỏ** hướng đó. Giá phải trả: mỗi bước chỉ sửa được phần $\frac{\sigma^2}{\sigma^2+\lambda^2}$ của sai số.

**Chọn $\lambda$.** Muốn bước không vượt $\Delta q_{max}$ thì $\lambda\ge\frac{\|\mathbf e\|}{2\Delta q_{max}}$. Với điều khiển vận tốc: $\lambda\ge\frac{\|\mathbf v\|}{2\dot q_{max}}$. Có thể chỉ bật damping khi gần kỳ dị (Nakamura, Hanafusa): $\lambda^2=\lambda_{max}^2\big(1-(\sigma_{min}/\sigma_0)^2\big)$ khi $\sigma_{min}<\sigma_0$, ngược lại bằng 0.

**Levenberg-Marquardt** là DLS với $\mu=\lambda^2$ tự chỉnh: thử bước, sai số giảm thì nhận bước và giảm $\mu$; sai số tăng thì bỏ bước và tăng $\mu$. Khi $\mu\to0$ thành Gauss-Newton, khi $\mu$ lớn thành transpose.

### 02.5.4. Mã giả và code

```text
function IK(target, q):
    repeat up to N times:
        e <- target - p(q);  if |e| < tol: return q
        dq <- J^T (J J^T + lambda^2 I)^-1 e
        trial <- clamp(q + clip(dq, step_max), lower, upper)
        if LM: if |e(trial)| < |e|: q <- trial, mu <- 0.3 mu   else: mu <- 4 mu
        else:  q <- trial
    restart from a random pose
```

=== "DLS, giới hạn khớp, null space"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:dls"
    ```

=== "Bốn bộ giải"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:solvers"
    ```

**Độ phức tạp** mỗi vòng: $O(m^2n+m^3)$; $m=3$, $n=4$ nên rất rẻ. **Tham số**: $\lambda$, giới hạn bước, ngưỡng dừng, số lần khởi động lại.

**Repo C** dùng DLS ở hai nơi: `dls_pinv` với `damping: 0.03` cho IBVS (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:102-105`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:9`), và planner với $\lambda^2=10^{-6}$ kèm giới hạn bước 0.1 rad (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:57,64`). $\lambda=10^{-3}$ của planner gần như không giảm chấn; thứ giữ bước nhỏ là phần cắt bước. $\lambda$ của IBVS tính trên Jacobian ảnh nên không so được với các số trong chương này.

### 02.5.5. Ví dụ số

**a) Một bước ở gần kỳ dị.** Kẹp cách trục đế $\rho=20$ mm, cần chạy ngang $0.1$ m/s. Hướng $y$ có $\sigma=0.02$:

- Pseudo-inverse: $\frac{0.1}{0.02}=5$ rad/s.
- DLS $\lambda=0.02$: $\frac{0.02}{0.02^2+0.02^2}\cdot0.1=2.5$ rad/s, đúng bằng cận $\frac{0.1}{2\cdot0.02}$. Kẹp chỉ đi được $\frac{\sigma^2}{\sigma^2+\lambda^2}=50\,\%$ vận tốc yêu cầu.

Tốc độ khớp lớn nhất (rad/s) theo khoảng cách tới trục đế:

| $\rho$ (mm) | Pseudo-inverse | DLS 0.02 | DLS 0.05 |
|---|---|---|---|
| 100 | 1.0 | 0.96 | 0.80 |
| 50 | 2.0 | 1.72 | 1.00 |
| 20 | 5.0 | 2.50 | 0.69 |
| 10 | 10 | 2.00 | 0.38 |
| 1 | 100 | 0.25 | 0.04 |

**b) 150 đích với tới được**, xuất phát từ tư thế tìm vật, dung sai 1 mm, tối đa 200 vòng:

| Phương pháp | Tìm được | Số vòng: trung vị / 95 % |
|---|---|---|
| Transpose | 77.3 % | 32 / 111 |
| Pseudo-inverse | 78.7 % | 5 / 10 |
| DLS, $\lambda=0.02$ | 81.3 % | 6 / 11 |
| DLS, $\lambda=0.1$ | 84.7 % | 13 / 58 |
| LM | 83.3 % | 5 / 15 |
| LM, khởi động lại ngẫu nhiên | **100 %** sau tối đa 3 lần | |

Không phương pháp nào đạt 100 % từ một điểm xuất phát. Phần hỏng là kẹt ở giới hạn khớp, và **khởi động lại** hiệu quả hơn hẳn việc đổi thuật toán.

**c) Đích ngoài tầm với 5 cm**, bước tối đa 0.3 rad:

| Phương pháp | Sai số cuối (tốt nhất có thể: 50 mm) | Khớp còn rung? |
|---|---|---|
| Pseudo-inverse | 76.8 mm | có, 17.2° mỗi vòng |
| DLS 0.02 | 74.2 mm | có, 17.2° mỗi vòng |
| DLS 0.1 | 50.0 mm | không |
| LM | 50.0 mm | không |

Quy tắc chọn $\lambda$ giải thích được: cần $\lambda\ge\frac{0.05}{2\cdot0.3}=0.083$.

### 02.5.6. Bẫy hay gặp

- **Tin DLS giữ được đường đi.** DLS giới hạn tốc độ khớp bằng cách **bỏ bớt chuyển động**. Kẹp phải đi ngang 20 cm trong 2 s, qua điểm cách trục đế 20 mm, khớp tối đa 1.5 rad/s:

    | Cách làm | Sai số lớn nhất | Thời gian |
    |---|---|---|
    | Pseudo-inverse, không giới hạn (khớp đạt 5.26 rad/s) | 0.92 mm | 2.00 s |
    | Pseudo-inverse, cắt từng khớp | 53 mm | 2.00 s |
    | DLS 0.02, cắt từng khớp | 56 mm | 2.00 s |
    | DLS thích nghi, cắt từng khớp | 62 mm | 2.00 s |
    | DLS 0.02, **chậm lại dọc đường** | 13 mm | 2.64 s |
    | Pseudo-inverse, **chậm lại dọc đường** | **0.44 mm** | 2.74 s |

    Khi buộc phải bám đường, hãy đi chậm lại, đừng tăng damping. Đây là cùng một ý với việc nhân cả hai bánh với một hệ số ở [chương 1](01_diff_drive_odometry.md#12-ong-hoc-vi-sai-va-gioi-han-toc-o-banh). Repo C cũng co cả vector khớp thay vì cắt từng khớp (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:69-71`). DLS vẫn cần như lưới an toàn, cho lúc không biết trước đường.

- **Cắt từng khớp riêng** (`np.clip`) đổi hướng chuyển động của kẹp.
- **Damping cố định quá lớn**: hội tụ chậm và còn sai số khi bám đường.
- **Dừng theo $\|\Delta\mathbf q\|$ nhỏ**: ở kỳ dị, DLS cho $\Delta\mathbf q\approx0$ dù chưa tới đích.
- **Dùng $\mathbf J^\#$ tính bằng nghịch đảo thường** ở tư thế dựng thẳng: ma trận suy biến, ra `inf`.

### 02.5.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. $\|\mathbf v\|=0.15$ m/s, khớp tối đa 1.5 rad/s. Chọn $\lambda$ nhỏ nhất đảm bảo không vượt tốc độ?</summary>

$\lambda=\frac{0.15}{2\cdot1.5}=0.05$ m/rad.
</details>

<details markdown="1">
<summary markdown="span">2. Với $\lambda$ đó, ở hướng có $\sigma=0.1$ kẹp đạt bao nhiêu phần vận tốc yêu cầu?</summary>

$\frac{0.01}{0.01+0.0025}=80\,\%$. Damping làm chậm cả những hướng khỏe, nên damping thích nghi mới có ích.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao LM không cần chọn $\lambda$ mà DLS cần?</summary>

LM đo sai số thật sau mỗi bước và tự chỉnh. Đổi lại, nó cần thử bước trước khi nhận, nên hợp với bài toán tính trước; vòng điều khiển thời gian thực không có quyền "thử" trên robot.
</details>

## 02.6. CLIK, giới hạn khớp và không gian rỗng (null space) {#clik}

### 02.6.1. Tại sao cần

Tích phân $\dot{\mathbf q}=\mathbf J^\#\dot{\mathbf p}_d$ theo từng bước thời gian thì sai số cộng dồn, giống odometry trôi. Ngoài ra tay có thừa khớp thì nên dùng phần thừa để tránh giới hạn khớp, không để nó trôi tự do.

### 02.6.2. Hình dung

CLIK là IK có phản hồi: mỗi chu kỳ đo lại sai số và kéo về. Null space là việc khuỷu tay làm được trong khi bàn tay đứng yên: đặt tay lên bàn rồi nhấc khuỷu lên xuống.

```mermaid
flowchart LR
    R["Quỹ đạo p_d, ṗ_d"] --> S(("+"))
    S --> J["J# (ṗ_d + K e)"]
    J --> A(("+"))
    N["Null space:<br/>(I − J# J) q̇₀"] --> A
    A --> L["Giới hạn khớp:<br/>bỏ khớp kẹt, giải lại"]
    L --> I["Tích phân q"]
    I --> F["FK: p(q)"]
    F -->|"e = p_d − p"| S
```

### 02.6.3. Giải phẫu

**CLIK.** Đặt $\mathbf e=\mathbf p_d-\mathbf p(\mathbf q)$ và chọn $\dot{\mathbf q}=\mathbf J^\#(\dot{\mathbf p}_d+K\mathbf e)$. Khi $\mathbf J$ đủ hạng, $\mathbf J\mathbf J^\#=\mathbf I$ nên

$$
\dot{\mathbf e}=\dot{\mathbf p}_d-\mathbf J\dot{\mathbf q}=-K\mathbf e\ \Rightarrow\ \mathbf e(t)=e^{-Kt}\mathbf e(0)
$$

Rời rạc với chu kỳ $\Delta t$: $\mathbf e_{k+1}=(1-K\Delta t)\mathbf e_k$, hội tụ khi và chỉ khi

$$
\boxed{0<K\,\Delta t<2}
$$

và không dao động khi $K\Delta t\le1$. $K$ có đơn vị $\text s^{-1}$.

**Null space.** $n>m$ thì có vô số nghiệm. Với $\mathbf J^\#$ là pseudo-inverse:

$$
\boxed{\dot{\mathbf q}=\mathbf J^\#\mathbf v+(\mathbf I-\mathbf J^\#\mathbf J)\,\dot{\mathbf q}_0}
$$

Kiểm tra: $\mathbf J(\mathbf I-\mathbf J^\#\mathbf J)=\mathbf J-\mathbf J=\mathbf 0$, nên $\dot{\mathbf q}_0$ bất kỳ cũng **không** làm kẹp di chuyển. Chọn $\dot{\mathbf q}_0=-k\nabla h$ để giảm hàm $h$ mong muốn. Để đẩy khớp về giữa khoảng cho phép, $\bar q_i$ là điểm giữa:

$$
h=\frac12\sum_i\Big(\frac{q_i-\bar q_i}{q_{i,max}-q_{i,min}}\Big)^2,\qquad
\dot q_{0,i}=-k\,\frac{q_i-\bar q_i}{(q_{i,max}-q_{i,min})^2}
$$

Nếu thay $\mathbf J^\#$ bằng nghịch đảo có damping thì $\mathbf J(\mathbf I-\mathbf J^*\mathbf J)\ne\mathbf 0$: phần $\frac{\lambda^2}{\sigma^2+\lambda^2}$ **rò** vào kẹp.

**Giới hạn khớp cứng.** Khớp đang chạm giới hạn mà nghiệm vẫn đẩy tiếp: bỏ cột đó khỏi $\mathbf J$ rồi giải lại, để khớp khác gánh. Repo C làm đúng cách này ở `avoid_limits` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs.py:31-48`) và trong planner (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/planner.py:54-63`). Chiếu null space là `[Đề xuất mới - chưa có trong repo gốc]`.

```text
every dt:
    e <- p_d(t) - p(q);  v <- dp_d/dt + K e
    repeat:
        qd <- J# v + (I - J# J) qd0
        drop every joint that sits at a limit and is pushed outwards; stop when none is left
    if max|qd| > qd_max:  slow down along the path, keep the direction
    q <- q + qd dt
```

```python title="docs/scripts/manipulator_dls_ik.py"
--8<-- "docs/scripts/manipulator_dls_ik.py:clik"
```

**Độ phức tạp**: như DLS, thêm tối đa $n$ lần giải lại khi có khớp kẹt. **Tham số**: $K$, $\Delta t$, $k$.

### 02.6.4. Ví dụ số

**a) Trôi.** Kẹp vẽ 5 vòng tròn bán kính 4 cm trong 25 s, $\Delta t=20$ ms:

| $K$ (1/s) | $K\Delta t$ | Sai số sau 5 vòng |
|---|---|---|
| 0 | 0 | 2.19 mm, tăng dần |
| 2 | 0.04 | 0.052 mm |
| 5 | 0.1 | 0.020 mm |
| 20 | 0.4 | 0.005 mm |
| 110 | **2.2** | **286 mm**, mất ổn định |

Dòng cuối khớp với điều kiện $K\Delta t<2$.

**b) Null space.** Giữ kẹp tại $(0.20,\,0,\,0.10)$ m trong 5 s:

| | $q_1,q_2,q_3,q_5$ (độ) | Cách giới hạn gần nhất |
|---|---|---|
| Đầu | 0, 12.0, 87.6, 52.4 | 1.2° |
| Cuối, $k=4$ | 0, 17.3, 78.6, 63.6 | **10.2°** |

Kẹp xê dịch không quá 0.001 mm.

### 02.6.5. Bẫy hay gặp

- **Tăng $K$ để bám chặt hơn trên robot thật.** Độ trễ servo và serial làm giới hạn ổn định thấp hơn nhiều so với $2/\Delta t$. Repo C dùng `gain: 0.5` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml:8`).
- **Chiếu null space bằng $\mathbf J^*$ có damping**: kẹp bị kéo lệch.
- **Tưởng tay 5 khớp luôn thừa khớp.** Nhiệm vụ vị trí ($m=3$) với 4 khớp thừa 1. Thêm yêu cầu góc kẹp $\varphi$ là hết thừa.
- **Không có vòng phản hồi thật**: CLIK chỉ chống trôi của phép tích phân. Tay bị võng thì $\mathbf p(\mathbf q)$ tính ra vẫn đẹp mà kẹp thật vẫn thấp.

### 02.6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vòng IBVS chạy 30 Hz. $K$ lớn nhất về lý thuyết để không dao động?</summary>

$K\Delta t\le1$ nên $K\le30\ \text s^{-1}$. Đó là cận lý tưởng, chưa kể trễ của ảnh.
</details>

<details markdown="1">
<summary markdown="span">2. Tay 6 khớp giữ nguyên tư thế 6 chiều của kẹp. Null space có gì?</summary>

Khi không kỳ dị: không có gì, $n-m=0$. Khuỷu không nhấc được nếu bàn tay phải giữ nguyên cả vị trí lẫn hướng. Đó là lý do tay cobot thường có 7 khớp.
</details>

## 02.7. Động lực học: Euler-Lagrange và Newton-Euler đệ quy {#dynamics}

### 02.7.1. Tại sao cần

Động học không biết khối lượng. Nó không trả lời được vì sao vai võng 2°, servo có nâng nổi chai nước không, hay cần bù mô-men bao nhiêu để tay không giật. Những câu đó cần quan hệ giữa mô-men và gia tốc.

### 02.7.2. Hình dung

$$
\boxed{\underbrace{\mathbf M(\mathbf q)\ddot{\mathbf q}}_{\text{đẩy cho nhanh lên}}+\underbrace{\mathbf C(\mathbf q,\dot{\mathbf q})\dot{\mathbf q}}_{\text{lực do đang quay}}+\underbrace{\mathbf g(\mathbf q)}_{\text{giữ cho khỏi rơi}}=\boldsymbol\tau}
$$

- $\mathbf M$ (kg·m²): "độ ì" nhìn từ khớp. Tay duỗi thì ì hơn tay co. Phần tử chéo $M_{ij}$: khớp $j$ tăng tốc làm khớp $i$ phải gồng.
- $\mathbf C\dot{\mathbf q}$ (N·m): lực ly tâm ($\dot q_i^2$) và Coriolis ($\dot q_i\dot q_j$). Đứng yên thì bằng 0.
- $\mathbf g$ (N·m): mô-men giữ trọng lượng. Có cả khi đứng yên.

```mermaid
flowchart LR
    subgraph F["Lượt đi: gốc → ngọn"]
        direction LR
        A0["ω, α, a của đế"] --> A1["link 1"] --> A2["link 2"] --> A3["link n"]
    end
    subgraph B["Lượt về: ngọn → gốc"]
        direction LR
        B3["lực, mô-men<br/>link n"] --> B2["link 2"] --> B1["link 1"]
    end
    A3 --> B3
    B1 --> T["τ_i = trục khớp · mô-men"]
```

### 02.7.3. Giải phẫu

**Euler-Lagrange tổng quát.** Link $i$ có khối lượng $m_i$ (kg), quán tính quanh trọng tâm $\mathbf I_i$ (kg·m²). Vận tốc trọng tâm và vận tốc góc đều tuyến tính theo $\dot{\mathbf q}$: $\mathbf v_{ci}=\mathbf J_{vi}\dot{\mathbf q}$, $\boldsymbol\omega_i=\mathbf J_{\omega i}\dot{\mathbf q}$. Động năng:

$$
K=\sum_i\tfrac12m_i\|\mathbf v_{ci}\|^2+\tfrac12\boldsymbol\omega_i^\top\mathbf I_i\boldsymbol\omega_i
=\tfrac12\dot{\mathbf q}^\top\underbrace{\Big[\sum_im_i\mathbf J_{vi}^\top\mathbf J_{vi}+\mathbf J_{\omega i}^\top\mathbf I_i\mathbf J_{\omega i}\Big]}_{\mathbf M(\mathbf q)}\dot{\mathbf q}
$$

$\mathbf M$ đối xứng, và xác định dương vì động năng luôn dương khi có chuyển động. Thế năng $P(\mathbf q)=\sum_im_ig_0z_{ci}$, $g_0=9.81$ m/s². Với $\mathcal L=K-P$, phương trình $\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot{\mathbf q}}-\frac{\partial\mathcal L}{\partial\mathbf q}=\boldsymbol\tau$ cho:

1. $\frac{\partial\mathcal L}{\partial\dot{\mathbf q}}=\mathbf M\dot{\mathbf q}$, đạo hàm theo thời gian là $\mathbf M\ddot{\mathbf q}+\dot{\mathbf M}\dot{\mathbf q}$.
2. $\frac{\partial\mathcal L}{\partial\mathbf q}=\frac12\frac{\partial(\dot{\mathbf q}^\top\mathbf M\dot{\mathbf q})}{\partial\mathbf q}-\frac{\partial P}{\partial\mathbf q}$.
3. Gom lại: $\mathbf g=\frac{\partial P}{\partial\mathbf q}$ và $\mathbf C\dot{\mathbf q}=\dot{\mathbf M}\dot{\mathbf q}-\frac12\frac{\partial(\dot{\mathbf q}^\top\mathbf M\dot{\mathbf q})}{\partial\mathbf q}$.

Vậy $\mathbf C$ xuất hiện chỉ vì $\mathbf M$ **thay đổi theo tư thế**. Nhiều ma trận $\mathbf C$ cho cùng $\mathbf C\dot{\mathbf q}$; cách chọn chuẩn là ký hiệu Christoffel:

$$
C_{ij}=\sum_k\frac12\Big(\frac{\partial M_{ij}}{\partial q_k}+\frac{\partial M_{ik}}{\partial q_j}-\frac{\partial M_{jk}}{\partial q_i}\Big)\dot q_k
$$

**Mệnh đề 2.** Với cách chọn này, $\mathbf N=\dot{\mathbf M}-2\mathbf C$ phản đối xứng, và $\frac{d}{dt}(K+P)=\dot{\mathbf q}^\top\boldsymbol\tau$.
*Chứng minh.* Thay $\dot M_{ij}=\sum_k\frac{\partial M_{ij}}{\partial q_k}\dot q_k$ và công thức Christoffel, hai số hạng $\frac{\partial M_{ij}}{\partial q_k}$ triệt tiêu:

$$
N_{ij}=\sum_k\Big(\frac{\partial M_{jk}}{\partial q_i}-\frac{\partial M_{ik}}{\partial q_j}\Big)\dot q_k
$$

Đổi chỗ $i$ và $j$ thì đổi dấu, nên $\mathbf N^\top=-\mathbf N$ và $\dot{\mathbf q}^\top\mathbf N\dot{\mathbf q}=0$. Đạo hàm động năng rồi thay $\mathbf M\ddot{\mathbf q}=\boldsymbol\tau-\mathbf C\dot{\mathbf q}-\mathbf g$:

$$
\dot K=\dot{\mathbf q}^\top\mathbf M\ddot{\mathbf q}+\tfrac12\dot{\mathbf q}^\top\dot{\mathbf M}\dot{\mathbf q}
=\dot{\mathbf q}^\top(\boldsymbol\tau-\mathbf g)+\tfrac12\dot{\mathbf q}^\top\mathbf N\dot{\mathbf q}
=\dot{\mathbf q}^\top\boldsymbol\tau-\dot P
$$

∎ Năng lượng chỉ đổi do mô-men đưa vào; $\mathbf C$ không sinh công. Tính chất này (*passivity*) là nền của chứng minh ổn định cho PD cộng bù trọng lực và Computed Torque ở [chương 05](05_planning_control.md#control). Test tích phân tay 2 khớp thả tự do và thấy năng lượng giữ nguyên.

**Tuyến tính theo khối lượng.** $\boldsymbol\tau$ phi tuyến theo $\mathbf q$ nhưng **tuyến tính** theo khối lượng, tích khối lượng với trọng tâm, và quán tính, vì cả $K$ lẫn $P$ đều vậy. Gom các ẩn vào $\boldsymbol\pi$:

$$
\boxed{\boldsymbol\tau=\mathbf Y(\mathbf q,\dot{\mathbf q},\ddot{\mathbf q})\,\boldsymbol\pi},\qquad
\hat{\boldsymbol\pi}=\arg\min_{\boldsymbol\pi}\sum_t\|\mathbf Y_t\boldsymbol\pi-\boldsymbol\tau_t\|^2
$$

$\mathbf Y$ gọi là *regressor*, chỉ chứa đại lượng đo được. Đo mô-men dọc một quỹ đạo rồi giải bình phương tối thiểu là ra khối lượng, không cần tháo tay ra cân. Điều kiện: $\sum\mathbf Y_t^\top\mathbf Y_t$ phải khả nghịch, tức quỹ đạo phải **kích thích đủ** mọi tham số.

**Tay 2 bậc tự do trong mặt phẳng đứng.** $q_1$ đo từ phương ngang, $q_2$ là góc của link 2 so với link 1. $l_1$: chiều dài link 1; $c_1,c_2$: khoảng cách từ khớp đến trọng tâm; $I_1,I_2$: quán tính quanh trọng tâm.

*Vận tốc trọng tâm.* $\|\mathbf v_{c1}\|^2=c_1^2\dot q_1^2$. Link 2 cộng hai chuyển động lệch nhau góc $q_2$, nên theo định lý cosin:

$$
\|\mathbf v_{c2}\|^2=l_1^2\dot q_1^2+c_2^2(\dot q_1+\dot q_2)^2+2l_1c_2\cos q_2\,\dot q_1(\dot q_1+\dot q_2)
$$

*Đọc $\mathbf M$ ra từ động năng.* Đặt $k=m_2l_1c_2\cos q_2$. Hệ số của $\frac12\dot q_1^2$, $\dot q_1\dot q_2$, $\frac12\dot q_2^2$ lần lượt là:

$$
\begin{aligned}
M_{11}&=I_1+I_2+m_1c_1^2+m_2(l_1^2+c_2^2)+2k\\
M_{12}&=M_{21}=I_2+m_2c_2^2+k\\
M_{22}&=I_2+m_2c_2^2
\end{aligned}
$$

*Christoffel.* Đặt $h=m_2l_1c_2\sin q_2$. Chỉ có $\frac{\partial M_{11}}{\partial q_2}=-2h$ và $\frac{\partial M_{12}}{\partial q_2}=-h$ khác 0:

$$
\mathbf C=\begin{bmatrix}-h\dot q_2&-h(\dot q_1+\dot q_2)\\ h\dot q_1&0\end{bmatrix},\qquad
\mathbf C\dot{\mathbf q}=\begin{bmatrix}-h(2\dot q_1\dot q_2+\dot q_2^2)\\ h\dot q_1^2\end{bmatrix}
$$

$2\dot q_1\dot q_2$ là Coriolis, các số hạng bình phương là ly tâm.

*Trọng lực.* $P=m_1g_0c_1\sin q_1+m_2g_0\big(l_1\sin q_1+c_2\sin(q_1+q_2)\big)$, đạo hàm:

$$
\mathbf g=\begin{bmatrix}(m_1c_1+m_2l_1)g_0\cos q_1+m_2c_2g_0\cos(q_1+q_2)\\ m_2c_2g_0\cos(q_1+q_2)\end{bmatrix}
$$

*Tham số gộp.* Bảy số $m_1,m_2,c_1,c_2,l_1,I_1,I_2$ chỉ xuất hiện qua năm tổ hợp:

$$
\boldsymbol\pi=\big(I_1+m_1c_1^2+m_2l_1^2,\ \ I_2+m_2c_2^2,\ \ m_2l_1c_2,\ \ m_1c_1+m_2l_1,\ \ m_2c_2\big)
$$

Thay vào ba kết quả trên: $M_{11}=\pi_1+\pi_2+2\pi_3\cos q_2$, $M_{12}=\pi_2+\pi_3\cos q_2$, $M_{22}=\pi_2$, $h=\pi_3\sin q_2$, $g_2=\pi_5g_0\cos(q_1+q_2)$. Không phép đo mô-men nào tách riêng được $I_1$ khỏi $m_1c_1^2$, và cũng không cần tách.

**RNEA.** Viết Lagrange cho 5 đến 7 khớp dài hàng trang. Newton-Euler đi thẳng từ định luật Newton cho **từng link**, truyền kết quả sang link kế. Mọi vector của link $i$ viết trong frame của chính nó; $\mathbf R_i$ là hướng của link $i$ trong link cha, $\mathbf o_i$ là gốc khớp trong link cha, $\mathbf a_i$ là trục khớp, $\mathbf c_i$ là trọng tâm.

*Lượt đi* (vận tốc và gia tốc, từ đế ra kẹp), với $\bar{\boldsymbol\omega}=\mathbf R_i^\top\boldsymbol\omega_{i-1}$:

$$
\begin{aligned}
\boldsymbol\omega_i&=\bar{\boldsymbol\omega}+\mathbf a_i\dot q_i\\
\boldsymbol\alpha_i&=\mathbf R_i^\top\boldsymbol\alpha_{i-1}+\bar{\boldsymbol\omega}\times\mathbf a_i\dot q_i+\mathbf a_i\ddot q_i\\
\dot{\mathbf v}_i&=\mathbf R_i^\top\big(\dot{\mathbf v}_{i-1}+\boldsymbol\alpha_{i-1}\times\mathbf o_i+\boldsymbol\omega_{i-1}\times(\boldsymbol\omega_{i-1}\times\mathbf o_i)\big)\\
\dot{\mathbf v}_{ci}&=\dot{\mathbf v}_i+\boldsymbol\alpha_i\times\mathbf c_i+\boldsymbol\omega_i\times(\boldsymbol\omega_i\times\mathbf c_i)
\end{aligned}
$$

*Newton và Euler cho link $i$*: $\mathbf F_i=m_i\dot{\mathbf v}_{ci}$, $\ \mathbf N_i=\mathbf I_i\boldsymbol\alpha_i+\boldsymbol\omega_i\times\mathbf I_i\boldsymbol\omega_i$.

*Lượt về* (lực và mô-men, từ kẹp về đế). Khớp $i$ phải gánh link $i$ và mọi thứ phía sau:

$$
\begin{aligned}
\mathbf f_i&=\mathbf F_i+\mathbf R_{i+1}\mathbf f_{i+1}\\
\mathbf n_i&=\mathbf N_i+\mathbf c_i\times\mathbf F_i+\mathbf R_{i+1}\mathbf n_{i+1}+\mathbf o_{i+1}\times\mathbf R_{i+1}\mathbf f_{i+1}\\
\tau_i&=\mathbf a_i\cdot\mathbf n_i
\end{aligned}
$$

**Mẹo trọng lực**: đặt gia tốc của đế $\dot{\mathbf v}_0=(0,0,+9.81)$. Đứng trong thang máy tăng tốc lên không phân biệt được với trọng lực, nên mọi link tự nhận đúng phần của mình.

### 02.7.4. Mã giả và code

```text
function RNEA(q, qd, qdd):
    w, al <- 0;  a <- -gravity
    for i = 1..n:   propagate w, al, a;  F_i <- m_i * a_ci;  N_i <- I_i al + w x I_i w
    f, n <- external force and moment at the tool
    for i = n..1:   f <- F_i + R f;  n <- N_i + c_i x F_i + R n + o x R f;  tau_i <- axis_i . n
g(q)      = RNEA(q, 0, 0)
C(q,qd)qd = RNEA(q, qd, 0) - g(q)
M(q) e_j  = RNEA(q, 0, e_j) with gravity off
```

=== "RNEA và M(q)"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:rnea"
    ```

=== "Tay 2R dạng đóng"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:planar"
    ```

=== "Regressor tay 2R"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:regressor"
    ```

**Bài toán thuận** (mô phỏng cần): biết $\boldsymbol\tau$, tìm $\ddot{\mathbf q}=\mathbf M^{-1}(\boldsymbol\tau-\mathbf C\dot{\mathbf q}-\mathbf g)$. Lấy $\mathbf M$ và vế phải từ RNEA rồi giải bằng Cholesky, vì $\mathbf M$ đối xứng xác định dương. Tay trên khoảng 10 khớp thì dùng Articulated Body Algorithm, $O(n)$.

**Độ phức tạp**: RNEA $O(n)$; $\mathbf M$ bằng $n$ lần RNEA là $O(n^2)$; khai triển Lagrange trực tiếp là $O(n^4)$. **Tham số**: khối lượng, trọng tâm, quán tính từng link. Sai khối lượng tải ở kẹp ảnh hưởng nhiều nhất.

RNEA khớp dạng đóng của tay 2R, và khớp `mj_inverse` của MuJoCo trên tay 5 khớp, có và không có tải.

### 02.7.5. Ví dụ số

**a) Tay 2R.** Số giả định cỡ tay repo C: $l_1=0.12$, $c_1=0.06$, $c_2=0.09$ m, $m_1=0.095$, $m_2=0.170$ kg, $I_1=1.2\cdot10^{-4}$, $I_2=5\cdot10^{-4}$ kg·m². Trạng thái $\mathbf q=(30°,45°)$, $\dot{\mathbf q}=(1,-0.5)$ rad/s, $\ddot{\mathbf q}=(2,1)$ rad/s².

1. $m_2l_1c_2=0.001836$; $\cos45°=\sin45°$ nên $k=h=0.001298$.
2. $M_{11}=0.00012+0.0005+0.000342+0.003825+0.002597=0.007383$; $M_{12}=0.0005+0.001377+0.001298=0.003175$; $M_{22}=0.001877$.
3. $\mathbf M\ddot{\mathbf q}=(0.007383\cdot2+0.003175,\ 0.003175\cdot2+0.001877)=(0.01794,\ 0.00823)$.
4. $\mathbf C\dot{\mathbf q}=(-0.001298\,(2\cdot1\cdot(-0.5)+0.25),\ 0.001298\cdot1)=(0.00097,\ 0.00130)$.
5. $g_2=0.0153\cdot9.81\cos75°=0.03885$; $g_1=0.0261\cdot9.81\cos30°+0.03885=0.26059$.
6. $\boldsymbol\tau=(0.2795,\ 0.0484)$ N·m. RNEA cho $(0.279501,\ 0.048373)$.

Trọng lực chiếm 93 % mô-men khớp 1. Với tay nhỏ chạy chậm, **bù trọng lực** quan trọng hơn mọi số hạng khác.

**b) Vai của repo C có nâng nổi không?** Tay duỗi ngang (xấu nhất; URDF chặn khớp 2 ở 1.22 rad nên đây là cận trên), khối lượng theo URDF, giới hạn servo MG996R trong URDF là 0.9 N·m (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:46`):

| Tải ở kẹp | $\lvert\tau_2\rvert$ | So với 0.9 N·m |
|---|---|---|
| 0 | 0.387 N·m | 43 % |
| 0.05 kg | 0.559 | 62 % |
| 0.10 kg | 0.731 | 81 % |
| 0.20 kg | 1.074 | **119 %, không giữ nổi** |

Tải tối đa: $m=\frac{0.9-0.387}{9.81\cdot0.35}=0.149$ kg. Ở tư thế gắp $x=0.22$ m không tải, $|\tau_2|=0.290$ N·m. Mô-men này kéo servo RC lệch khỏi lệnh vì servo chỉ sinh lực khi có sai lệch góc, và đó là gốc của hiện tượng võng ở mục 02.2.

**c) Tìm lại khối lượng từ mô-men.** Tay 2R ở câu a, 200 mẫu, mô-men có nhiễu 3 mN·m:

| | $\pi_1$ | $\pi_2$ | $\pi_3$ | $\pi_4$ | $\pi_5$ | Hạng của $\mathbf Y$ |
|---|---|---|---|---|---|---|
| Thật | 0.00291 | 0.00188 | 0.00184 | 0.02610 | 0.01530 | |
| Ước lượng khi tay chuyển động | 0.00292 | 0.00188 | 0.00183 | 0.02607 | 0.01530 | 5 |
| Ước lượng khi tay đứng yên | 0 | 0 | 0 | 0.02607 | 0.01532 | **2** |

Đo tĩnh chỉ thấy hai tham số trọng lực: đủ để bù trọng lực, không đủ cho Computed Torque.

### 02.7.6. Bẫy hay gặp

- **Quán tính tạm trong URDF.** Quán tính các link chính của repo C đều là $10^{-4}$ kg·m². Đủ cho mô-men tĩnh, không đủ cho mô phỏng chuyển động nhanh.
- **Quán tính quanh khớp hay quanh trọng tâm?** URDF dùng trọng tâm. Dời trục phải cộng $m\,d^2$.
- **Bỏ quên quán tính rotor.** Hộp số tỉ số $N$ làm quán tính rotor nhân $N^2$, thường lớn hơn cả $\mathbf M$ của tay nhỏ. Chương này không có số liệu servo nên không tính.
- **Bỏ quên ma sát.** Phương trình ở trên không có ma sát; servo hobby có ma sát khô đáng kể.
- **Đặt sai dấu gia tốc đế** trong mẹo trọng lực: mọi $\mathbf g$ đảo dấu, bù trọng lực thành kéo xuống.
- **Nhận dạng khối lượng bằng một quỹ đạo quá hiền**: $\mathbf Y$ gần thiếu hạng, vài tham số ra số vô lý (thậm chí khối lượng âm) mà sai số khớp vẫn nhỏ. Kiểm tra giá trị kỳ dị của $\mathbf Y$ trước.
- **`effort` trong URDF là mô-men giữ**, không phải mô-men dùng lâu dài. Chừa ít nhất một nửa.

### 02.7.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Tay đứng yên có cần $\mathbf M$ và $\mathbf C$ không?</summary>

Không. $\dot{\mathbf q}=\ddot{\mathbf q}=\mathbf 0$ nên $\boldsymbol\tau=\mathbf g(\mathbf q)$.
</details>

<details markdown="1">
<summary markdown="span">2. Ở tay 2R, tư thế nào làm $M_{11}$ nhỏ nhất, và vì sao điều đó quan trọng khi chỉnh PID?</summary>

$q_2=180°$: $\cos q_2=-1$, tay gập lại. $M_{11}$ thay đổi $4m_2l_1c_2$ giữa duỗi và gập, nên bộ PID chỉnh ở một tư thế có thể dao động hoặc ì ở tư thế khác.
</details>

<details markdown="1">
<summary markdown="span">3. Tải ở kẹp thêm 0.05 kg, tay duỗi ngang. Mô-men vai tăng bao nhiêu?</summary>

$0.05\cdot9.81\cdot0.35=0.172$ N·m. Đúng bằng hiệu hai dòng đầu của bảng.
</details>

## 02.8. Đế di động: vi sai, skid-steer, Ackermann, omni, Mecanum {#bases}

### 02.8.1. Tại sao cần

Tay máy thường đặt trên xe. Mỗi loại đế có công thức riêng trong sách vở, nhưng tất cả đều từ **một** phương trình: mặt lốp không trượt theo hướng nó bám. Nắm phương trình đó thì tự viết được động học cho đế bất kỳ, và biết công thức hỏng khi nào: khi bánh **buộc phải** trượt, như xe skid-steer.

Odometry, hiệu chuẩn và giới hạn tốc độ của xe hai bánh vi sai đã có ở [chương 1](01_diff_drive_odometry.md), không viết lại. Phần sâu hơn: trượt và ICR ở [AMR 1](../amr_research/01_algorithm_upgrades.md), Mecanum từ hình học đến Nav2 ở [AMR 2](../amr_research/02_mecanum_wheel_branch.md). Skid-steer, Ackermann, omni và Mecanum trong mục này là `[Đề xuất mới - chưa có trong repo gốc]`: repo A mang tên "4wd" nhưng thực tế là xe vi sai ba bánh (`_references/esp32-4wd-amr-ros2-humble/README.md:3`), đội xe của repo B cũng là xe vi sai.

### 02.8.2. Hình dung

Tại mỗi thời điểm, xe quay quanh một điểm gọi là **tâm quay tức thời** (ICR). Đi thẳng là quay quanh điểm ở vô cực. Mỗi loại đế khác nhau ở chỗ **ICR được phép nằm đâu**.

```mermaid
flowchart TB
    I["ICR được nằm ở đâu?"]
    I --> D["Vi sai<br/>trên đường nối hai bánh"]
    I --> S["Skid-steer 4 bánh<br/>bánh buộc phải trượt ngang,<br/>ICR của mỗi dãy bánh nằm ngoài xe"]
    I --> A["Ackermann<br/>trên trục sau, ngoài bán kính tối thiểu"]
    I --> M["Mecanum<br/>bất kỳ đâu"]
```

### 02.8.3. Giải phẫu

Hệ trục gắn vào thân xe: $x$ ra trước, $y$ sang trái. Twist của thân $(v_x,v_y,\omega)$ tính bằng m/s, m/s, rad/s. $r$: bán kính bánh (m), $\omega_i$: tốc độ góc của bánh $i$ (rad/s), dương là lăn tới. $L$: khoảng cách hai dãy bánh trái, phải (m). $B$: khoảng cách trục trước, trục sau (m).

**Phương trình của một bánh.** Bánh $i$ ở $(x_i,y_i)$, hướng lăn $\mathbf t_i=(\cos\beta_i,\sin\beta_i)$.

1. Thân xe là vật rắn, nên tâm bánh có vận tốc $\mathbf V_i=(v_x-\omega y_i,\ v_y+\omega x_i)$.
2. Mặt lốp ở chỗ chạm đất chạy lùi so với tâm bánh với tốc độ $r\omega_i$. So với **đất**, nó có vận tốc trượt

    $$
    \mathbf s_i=\mathbf V_i-r\omega_i\,\mathbf t_i
    $$

3. Bánh có con lăn chỉ bám dọc **trục con lăn** $\mathbf a_i=(\cos(\beta_i+\gamma_i),\sin(\beta_i+\gamma_i))$; theo hướng vuông góc thì con lăn quay tự do. Điều kiện không trượt là $\mathbf a_i\cdot\mathbf s_i=0$. Vì $\mathbf a_i\cdot\mathbf t_i=\cos\gamma_i$:

$$
\boxed{\omega_i=\frac{1}{r\cos\gamma_i}\Big[\cos(\beta_i+\gamma_i),\ \ \sin(\beta_i+\gamma_i),\ \ x_i\sin(\beta_i+\gamma_i)-y_i\cos(\beta_i+\gamma_i)\Big]\begin{bmatrix}v_x\\ v_y\\ \omega\end{bmatrix}}
$$

| Loại bánh | $\gamma_i$ | Điều kiện thêm |
|---|---|---|
| Thường | $0$ | Cả hướng ngang cũng bám: $\mathbf n_i\cdot\mathbf V_i=0$, với $\mathbf n_i\perp\mathbf t_i$ |
| Omni (con lăn 90°) | $0$ | Không |
| Mecanum | $\pm45°$ | Không |

Mỗi bánh thường lấy đi một hướng chuyển động của thân. Đó là toàn bộ khác biệt giữa các loại đế.

**Vi sai.** Hai bánh thường ở $(0,\pm\frac L2)$, $\beta=0$. Phương trình trên cho $r\omega_i=v_x-\omega y_i$, đúng công thức của [mục 1.2](01_diff_drive_odometry.md#12-ong-hoc-vi-sai-va-gioi-han-toc-o-banh). Điều kiện ngang cho $v_y=0$. Trong hệ tọa độ thế giới, với xe ở $(x,y,\theta)$:

$$
\dot x\sin\theta-\dot y\cos\theta=0
$$

**Mệnh đề 3 (nonholonomic).** Ràng buộc trên cấm một **hướng đi**, nhưng không cấm một **vị trí** nào.
*Chứng minh.* Hai chuyển động được phép là tiến $\mathbf g_1=(\cos\theta,\sin\theta,0)$ và xoay $\mathbf g_2=(0,0,1)$. Giả sử ràng buộc giữ xe trên một mặt $h(x,y,\theta)=\text{const}$. Khi đó $\nabla h$ vuông góc với cả $\mathbf g_1$ và $\mathbf g_2$. Từ $\mathbf g_2$: $\frac{\partial h}{\partial\theta}=0$, nên $h$ không phụ thuộc $\theta$. Từ $\mathbf g_1$: $\cos\theta\,\frac{\partial h}{\partial x}+\sin\theta\,\frac{\partial h}{\partial y}=0$ với **mọi** $\theta$, nên cả hai đạo hàm bằng 0 và $h$ là hằng số. Không có mặt nào như vậy. ∎

Hướng bị cấm lấy lại được bằng cách ghép chuyển động. Tiến $\epsilon$, xoay $\epsilon$, lùi $\epsilon$, xoay $-\epsilon$ đưa xe dạt ngang $-\epsilon\sin\epsilon\approx-\epsilon^2$. Đó chính là *Lie bracket* của $\mathbf g_1$ và $\mathbf g_2$:

$$
[\mathbf g_1,\mathbf g_2]=\frac{\partial\mathbf g_2}{\partial\mathbf q}\mathbf g_1-\frac{\partial\mathbf g_1}{\partial\mathbf q}\mathbf g_2=(\sin\theta,\ -\cos\theta,\ 0),\qquad \mathbf q=(x,y,\theta)
$$

Ba vector $\mathbf g_1,\mathbf g_2,[\mathbf g_1,\mathbf g_2]$ độc lập, nên mọi pose đều tới được (định lý Chow). Cái giá là $\epsilon^2$: muốn dạt 1 cm bằng các bước 10 cm. Định lý Brockett còn nói không có luật hồi tiếp trơn, không đổi theo thời gian nào đưa xe về đúng một pose; vì vậy bộ điều khiển ở [chương 05](05_planning_control.md#tracking) bám **đường** chứ không bám một điểm.

**Skid-steer: mô hình ICR.** Bốn bánh thường không lái. Khi xe quay, điều kiện ngang của bánh trước đòi $v_y=-\omega\frac B2$, của bánh sau đòi $v_y=+\omega\frac B2$: mâu thuẫn, nên bánh **phải** trượt. Mô hình ICR (Mandow, Martínez và cộng sự) gom độ trượt vào vị trí hai điểm: ICR của dãy bánh trái ở $y_l$, dãy phải ở $y_r$. Tại đó mặt lốp không trượt dọc: $v_x-\omega y_l=r\omega_l$, $v_x-\omega y_r=r\omega_r$. Trừ hai phương trình:

$$
\omega=\frac{r(\omega_r-\omega_l)}{y_l-y_r}
$$

Xe đối xứng có $y_l=-y_r=\frac{\chi L}2$, với $\chi$ là **slip factor**:

$$
\boxed{v=\frac{r(\omega_r+\omega_l)}2,\qquad\omega=\frac{r(\omega_r-\omega_l)}{\chi L},\qquad\chi=\frac{y_l-y_r}{L}\ge1}
$$

$\chi=1$ là đúng công thức của chương 1. Quan hệ với *slip ratio* của bánh khi xoay tại chỗ: $\lambda=\frac{r\omega_r-\omega L/2}{r\omega_r}=1-\frac1\chi$.

**$\chi$ từ đâu ra?** Từ cân bằng lực ma sát. Bánh ở $(\pm a,\pm\frac L2)$, $a=\frac B2$, tải mỗi bánh $N$ (N), hệ số ma sát dọc $\mu_x$, ngang $\mu_y$. Ma sát Coulomb ngược chiều trượt và nằm trên elip ma sát:

$$
\mathbf f_i=-N\,\frac{(\mu_x^2s_{x,i},\ \mu_y^2s_{y,i})}{\sqrt{\mu_x^2s_{x,i}^2+\mu_y^2s_{y,i}^2}}
$$

**Mệnh đề 4.** Xe chạy đều (không gia tốc), bốn bánh tải bằng nhau. Với mọi bán kính quay:

$$
\boxed{\chi=1+\Big(\frac{\mu_y}{\mu_x}\,\frac BL\Big)^2}
$$

*Chứng minh.* Thử nghiệm $v_y=0$, $v_x=\frac{r(\omega_l+\omega_r)}2$. Bánh trước bên phải trượt $s_y=\omega a$, $s_x=v_x+\omega\frac L2-r\omega_r=\frac{\omega L}2-\frac{r(\omega_r-\omega_l)}2=:-\sigma$.

1. Ba bánh kia trượt $(\pm\sigma,\pm\omega a)$ theo tính đối xứng: cùng độ lớn, nên cùng mẫu số. Tổng lực bằng 0.
2. Mô-men của bánh này quanh tâm xe là $x\,f_y-y\,f_x=a f_y+\frac L2f_x$. Bốn bánh đóng góp như nhau, nên mỗi bánh phải bằng 0:

    $$
    a\,\mu_y^2\,\omega a-\frac L2\,\mu_x^2\,\sigma=0\ \Rightarrow\ \sigma=\frac{2a^2\omega}{L}\,\frac{\mu_y^2}{\mu_x^2}
    $$

3. Thay $\sigma$: $\frac{r(\omega_r-\omega_l)}2=\frac{\omega L}2+\sigma$, chia hai vế cho $\frac{\omega L}2$ ra $\chi=1+\frac{4a^2}{L^2}\frac{\mu_y^2}{\mu_x^2}$, với $2a=B$. ∎

Nghiệm này là duy nhất. Tổng công suất ma sát $D=\sum_iN_i\sqrt{\mu_x^2s_{x,i}^2+\mu_y^2s_{y,i}^2}$ là hàm **lồi** của $(v_x,v_y,\omega)$, và đạo hàm của nó đúng bằng tổng lực và mô-men ma sát đổi dấu. Vậy cân bằng lực đồng nghĩa với $D$ nhỏ nhất: *xe tự chọn chuyển động tốn ít ma sát nhất*. Code dưới đây tìm cực tiểu đó cho tải và vị trí bánh bất kỳ.

Ba điều rút ra:

- Ma sát như nhau mọi hướng thì $\chi$ **không phụ thuộc độ trơn của sàn, khối lượng hay tốc độ**, chỉ phụ thuộc $\frac BL$. Đổi sàn làm $\chi$ đổi vì tỉ số $\frac{\mu_y}{\mu_x}$ đổi (gai lốp, thảm, lốp mềm).
- **Tải lệch về một trục làm $\chi$ giảm.** Mỗi bánh trước chịu $N_f$, mỗi bánh sau chịu $N_r$ (N), ma sát đều hướng. Trục sau **ngừng trượt hẳn**, $\chi=1$ và ICR nằm đúng trên trục sau, nếu

    $$
    \frac{N_f}{N_r}\le\frac1{\sqrt{1+4(B/L)^2}}
    $$

    Lý do: bánh trước chỉ còn trượt ngang, lực $\mu N_f$ mỗi bánh. Trục sau phải chịu lại lực ngang $\mu N_f$ và lực dọc $\frac{2\mu N_fB}{L}$ mỗi bánh; hợp lực không vượt $\mu N_r$ thì bánh sau bám được.

- **Động cơ phải thắng ma sát trượt cả khi xoay chậm.** Lực dọc mỗi bánh khi xoay tại chỗ, ma sát đều hướng: $f_x=\mu N\frac{\sigma}{\sqrt{\sigma^2+\omega^2a^2}}=\frac{\mu N\,(B/L)}{\sqrt\chi}$, không phụ thuộc $\omega$.

Mô hình bỏ qua cản lăn, bề rộng lốp, biến dạng lốp và lực ly tâm. Vì vậy dùng công thức làm **giá trị khởi đầu**, rồi đo. Có gyro thì so tốc độ quay từ encoder (tính với $\chi=1$) là $\omega_e$ và từ gyro là $\omega_g$, trên cùng một đoạn quay:

$$
\frac1{\hat\chi}=\frac{\sum_t\omega_{e,t}\,\omega_{g,t}}{\sum_t\omega_{e,t}^2},\qquad
\operatorname{std}\Big(\frac1{\hat\chi}\Big)=\frac{\sigma_g}{\sqrt{\sum_t\omega_{e,t}^2}}
$$

$\sigma_g$ (rad/s) là nhiễu gyro. Không có gyro thì dùng quy trình đo $L$ ở [mục 1.5](01_diff_drive_odometry.md#calibration): kết quả chính là $\chi L$.

**Ackermann.** ICR nằm trên đường kéo dài trục sau, cách giữa xe $R=1/\kappa$ ($\kappa$: độ cong, 1/m). $W$ là khoảng cách hai bánh trước. Bánh trước là bánh thường quay được hướng $\beta$, nên điều kiện ngang đòi nó vuông góc với đường nối tới ICR:

$$
\tan\delta=\kappa B,\qquad
\tan\delta_{l}=\frac{B}{R-W/2},\quad\tan\delta_{r}=\frac{B}{R+W/2}\ \Rightarrow\ \cot\delta_r-\cot\delta_l=\frac WB
$$

(viết cho rẽ trái). $\delta$ là góc của một bánh trước tưởng tượng ở giữa (*bicycle model*): $\omega=\frac{v\tan\delta}{B}$. Vậy $v=0$ thì $\omega=0$: xe **không quay tại chỗ được**, và planner phải tôn trọng bán kính tối thiểu $R_{min}=B/\tan\delta_{max}$.

**Omni ba bánh.** Bánh $i$ ở góc $\alpha_i=60°,180°,300°$, cách tâm $\ell$ (m), lăn theo phương tiếp tuyến $\mathbf t_i=(-\sin\alpha_i,\cos\alpha_i)$. Phương trình bánh cho $r\omega_i=\mathbf t_i\cdot(v_x,v_y)+\ell\omega$. Ba góc cách đều nên $\sum\mathbf t_i=\mathbf 0$ và $\sum\mathbf t_i\mathbf t_i^\top=\frac32\mathbf I$, do đó nghịch đảo viết được ngay:

$$
\begin{bmatrix}v_x\\ v_y\end{bmatrix}=\frac23\sum_ir\omega_i\,\mathbf t_i,\qquad\omega=\frac1{3\ell}\sum_ir\omega_i
$$

Ba bánh, ba bậc tự do: không thừa bánh nào, nên không tự phát hiện được trượt.

**Mecanum.** Bốn bánh ở $(\pm l_x,\pm l_y)$, $\beta=0$, $\gamma=(-45°,+45°,+45°,-45°)$ theo thứ tự trước trái, trước phải, sau trái, sau phải. Đặt $k=l_x+l_y$, phương trình bánh cho:

$$
\begin{bmatrix}\omega_{fl}\\ \omega_{fr}\\ \omega_{rl}\\ \omega_{rr}\end{bmatrix}
=\underbrace{\frac1r\begin{bmatrix}1&-1&-k\\ 1&1&k\\ 1&1&-k\\ 1&-1&k\end{bmatrix}}_{\mathbf A}
\begin{bmatrix}v_x\\ v_y\\ \omega\end{bmatrix}
$$

Ba cột vuông góc nhau: $\mathbf A^\top\mathbf A=\frac4{r^2}\operatorname{diag}(1,1,k^2)$. Nghiệm bình phương tối thiểu của odometry vì thế chỉ là chuyển vị nhân hệ số:

$$
\begin{aligned}
v_x&=\tfrac r4(\omega_{fl}+\omega_{fr}+\omega_{rl}+\omega_{rr})\\
v_y&=\tfrac r4(-\omega_{fl}+\omega_{fr}+\omega_{rl}-\omega_{rr})\\
\omega&=\tfrac r{4k}(-\omega_{fl}+\omega_{fr}-\omega_{rl}+\omega_{rr})
\end{aligned}
$$

Ma trận hạng 3 với 4 bánh. Tổ hợp $e=\omega_{fl}+\omega_{fr}-\omega_{rl}-\omega_{rr}$ phải bằng 0 với **mọi** chuyển động không trượt, nên $|e|$ lớn là dấu hiệu trượt, đo được mà không cần cảm biến nào thêm. Giới hạn tốc độ: mỗi hàng có $|v_x|+|v_y|+k|\omega|\le r\omega_{max}$. Đi chéo 45° chỉ đạt $\frac{r\omega_{max}}{\sqrt2}$, bằng 71 % tốc độ đi thẳng.

**So sánh.** Độ cơ động $\delta_m$ là số chiều của twist mà thân xe thực hiện được ngay:

| Đế | $\delta_m$ | Quay tại chỗ | Đi ngang | Trượt khi quay | Lỗi odometry chính |
|---|---|---|---|---|---|
| Vi sai | 2 | Có | Không | Không, nếu có bánh tự do | $r$, $L$ sai |
| Skid-steer | 2 | Có, tốn mô-men | Không | **Luôn luôn** | $\chi$ đổi theo sàn và tải |
| Ackermann | 1, cộng góc lái | Không | Không | Không | Góc lái lệch, khe hở cơ cấu lái |
| Omni ba bánh | 3 | Có | Có | Ít | Rung do khe giữa các con lăn |
| Mecanum | 3 | Có | Có | Vừa | Con lăn trượt, một bánh hở sàn |

```text
function BASE_ODOMETRY(wheel rates, wheel table):
    A <- one row per wheel from the boxed formula
    twist <- least squares solution of A twist = rates          # exact inverse if 3 wheels
    residual <- rates - A twist                                 # not zero: some wheel slips
    if skid-steer: divide omega by chi
```

=== "Các loại đế"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:bases"
    ```

=== "Cân bằng ma sát skid-steer"

    ```python title="docs/scripts/manipulator_dls_ik.py"
    --8<-- "docs/scripts/manipulator_dls_ik.py:skid"
    ```

**Độ phức tạp**: odometry $O(1)$, chạy được trên mọi MCU. Bộ giải ma sát chỉ dùng lúc thiết kế, không chạy trên xe.

### 02.8.4. Ví dụ số

**a) Skid-steer, tính $\chi$ rồi tính tốc độ quay.** Xe có $B=0.30$, $L=0.40$, $r=0.055$ m, nặng 8 kg, bánh quay $\mp3$ rad/s:

1. $\chi=1+\big(\frac{0.30}{0.40}\big)^2=1.5625$.
2. $\omega=\frac{0.055\cdot6}{1.5625\cdot0.40}=0.528$ rad/s. Trong 2 s quay được 60.5°, odometry dùng $\chi=1$ báo 94.5°.
3. Tải mỗi bánh $N=\frac{8\cdot9.81}4=19.6$ N. Với $\mu=0.8$: $f_x=\frac{0.8\cdot19.6\cdot0.75}{\sqrt{1.5625}}=9.42$ N, tức mỗi động cơ cần $9.42\cdot0.055=0.518$ N·m **chỉ để xoay tại chỗ**.
4. Công suất đổ vào ma sát ở 1 rad/s: $4\cdot9.42\cdot\frac{\chi L}2\cdot1=11.8$ W.

**b) So với mô phỏng MuJoCo**, cùng chiếc xe, bánh chạm đất tại một điểm:

| Tải trên trục trước | $\chi$, mô hình ma sát | $\chi$, MuJoCo | Vị trí ICR, mô hình |
|---|---|---|---|
| 50 % | 1.563 | 1.581 | giữa xe |
| 45 % | 1.517 | 1.535 | lùi 42 mm |
| 40 % | 1.357 | 1.375 | lùi 91 mm |
| 35 % | **1.000** | 1.073 | lùi 150 mm, đúng trục sau |

Ba dòng đầu lệch khoảng 1.2 %, vì bánh trong mô phỏng lún nhẹ nên bán kính lăn nhỏ hơn $r$. Dòng cuối lệch 7 %: ma sát của MuJoCo cho phép trườn chậm thay vì bám tuyệt đối. Ngưỡng để trục sau bám: $\frac{N_f}{N_r}\le\frac1{\sqrt{1+4\cdot0.5625}}=0.555$, tức tải trước dưới 35.7 %. Muốn vậy phải dời **trọng tâm** ra sau $(0.5-0.357)\cdot0.30=4.3$ cm. Đổi chỗ pin rẻ hơn chỉnh phần mềm.

**c) $\chi$ theo hình dáng xe:**

| $B/L$ | 0.5 | 0.75 | 1.0 | 1.5 |
|---|---|---|---|---|
| $\chi$ | 1.25 | 1.56 | 2.00 | 3.25 |

**d) Đo $\chi$ bằng gyro.** Quay tại chỗ 1 s, 100 mẫu, $\omega_e=0.825$ rad/s, nhiễu gyro 0.02 rad/s: $\operatorname{std}(1/\hat\chi)=\frac{0.02}{0.825\sqrt{100}}=0.0024$, tức 0.4 % của $1/\chi=0.64$. Một giây là đủ, miễn đã trừ bias.

**e) Đỗ xe song song bằng xe vi sai**, $\epsilon=0.2$ (tiến 0.2 m, xoay 0.2 rad, lùi 0.2 m, xoay $-0.2$ rad): dạt ngang $-0.2\sin0.2=-0.0397$ m, dạt dọc $0.2(1-\cos0.2)=0.0040$ m, hướng giữ nguyên.

**f) Ackermann**, $B=0.30$, $W=0.20$ m, rẽ trái $R=1$ m: $\delta_l=\arctan\frac{0.3}{0.9}=18.4°$, $\delta_r=\arctan\frac{0.3}{1.1}=15.3°$.

**g) Omni ba bánh**, $r=0.05$, $\ell=0.15$ m, chạy tới $0.3$ m/s. Bánh ở 60°: $\frac{-\sin60°\cdot0.3}{0.05}=-5.20$ rad/s. Bánh ở 180°: 0. Bánh ở 300°: $+5.20$ rad/s. Bánh sau đứng yên và bị kéo ngang trên con lăn.

**h) Mecanum**, $r=0.05$, $l_x=0.15$, $l_y=0.20$ m, đi ngang sang trái $0.3$ m/s: $\frac{0.3}{0.05}(-1,1,1,-1)=(-6,\ 6,\ 6,\ -6)$ rad/s. Kiểm $e=-6+6-6+6=0$. ✓

### 02.8.5. Bẫy hay gặp

- **Dùng $L$ đo bằng thước cho xe skid-steer**: odometry quay luôn thừa $\chi$ lần. Đổi sàn, đổi lốp, đổi chỗ đặt pin cũng phải đo lại.
- **Chọn động cơ xe skid-steer theo lực leo dốc**: mô-men để **xoay tại chỗ** thường lớn hơn. Tính câu a.3 trước khi mua.
- **Đo $\chi$ khi chạy cung rộng rồi dùng cho xoay tại chỗ.** Theo mô hình thì như nhau, nhưng thật thì tải dồn sang bên khi chạy nhanh và lốp biến dạng. Đo ở đúng kiểu chuyển động hay dùng.
- **Hai bánh trước Ackermann cùng một góc**: một bánh luôn trượt, mòn lốp.
- **Lắp nhầm bánh Mecanum**: đi thẳng vẫn được. Nhầm **một** trục thì lệnh đi ngang thành xoay. Nhầm **cả hai** trục thì đi ngang ngược chiều và gần như không xoay được ([AMR 2](../amr_research/02_mecanum_wheel_branch.md#geometry)). Với công thức ở trên, trục của bốn con lăn **chạm đất** tạo thành hình thoi, còn các con lăn phía trên nhìn từ trên xuống tạo thành hình chữ X.
- **Khung xe Mecanum cứng trên sàn không phẳng**: bốn bánh không cùng chạm đất. Nếu mỗi bánh có PID tốc độ thì bánh hở **vẫn quay đúng lệnh** và $e\approx0$, nên $e$ không báo được lỗi này ([AMR 2](../amr_research/02_mecanum_wheel_branch.md#null)). Cần khung mềm hoặc trục trước lắc được.
- **Tin odometry bánh Mecanum**: con lăn trượt nhiều hơn bánh thường, nên cần IMU hoặc [scan matching](03_estimation_localization.md#scan-matching).
- **Dùng planner cho xe vi sai với Ackermann**: planner ra lệnh quay tại chỗ, xe không làm được.

### 02.8.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Xe skid-steer quay thật 5 vòng, odometry ($L=0.40$ m) báo 7 vòng. $\chi$ bằng bao nhiêu? Xe vuông có hợp lý không?</summary>

$\chi=7/5=1.4$, tức $\chi L=0.56$ m, theo công thức của mục 1.5. Xe có $B=L$ và tải đều phải cho $\chi=2$ nếu ma sát đều hướng. Đo được 1.4 nghĩa là tải lệch về một trục, hoặc $\mu_y\approx0.63\mu_x$.
</details>

<details markdown="1">
<summary markdown="span">2. Xe Mecanum hỏng một động cơ. Còn đi ngang được không?</summary>

Ba bánh còn lại cho ba phương trình với ba ẩn, nên về động học vẫn đủ nếu bánh hỏng quay tự do. Bánh hỏng bị khóa cứng thì thành một ràng buộc và mất một bậc tự do.
</details>

<details markdown="1">
<summary markdown="span">3. Thay hai bánh trước của xe skid-steer bằng bánh omni. $\chi$ thay đổi thế nào?</summary>

Bánh omni không cản trượt ngang, nên bánh sau không còn gì để chống lại: xe thành vi sai với trục sau, $\chi=1$ và ICR ở trục sau. Đổi lại bánh trước không giữ được xe trên dốc nghiêng.
</details>

<details markdown="1">
<summary markdown="span">4. Encoder Mecanum báo $(5,5,5,3)$ rad/s. Có trượt không?</summary>

$e=5+5-5-3=2\ne0$: có. Bốn số này không ứng với chuyển động nào của thân. Odometry bình phương tối thiểu chia đều sai lệch cho bốn bánh, mỗi bánh $\pm0.5$ rad/s.
</details>

<details markdown="1">
<summary markdown="span">5. Vì sao xe vi sai đi được tới mọi điểm mà vẫn khó đỗ vào khe hẹp?</summary>

Dạt ngang chỉ có bậc $\epsilon^2$. Trong khe chỉ tiến lùi được 5 cm và xoay được 0.05 rad, mỗi lượt dạt $2.5$ mm; dạt 5 cm cần 20 lượt.
</details>

## 02.9. Bảng chọn thuật toán theo phần cứng {#choose}

**Theo bài toán IK:**

| Tình huống | Phương pháp | Lý do | Cẩn thận |
|---|---|---|---|
| Tay phẳng, tay 6 khớp cổ tay cầu | Giải tích | Mọi nghiệm, $O(1)$ | Phải tự lọc giới hạn khớp, tự chọn nghiệm |
| Một đích, không có công thức | LM, khởi động lại ngẫu nhiên | 100 % số đích trong thí nghiệm 02.5 | Đích ngoài tầm: LM trả điểm gần nhất, phải kiểm tra sai số |
| Vòng điều khiển vận tốc (servo, IBVS) | DLS + giới hạn khớp bằng cách bỏ cột | Bước luôn bị chặn bởi $\frac{\lVert\mathbf v\rVert}{2\lambda}$ | Lệch đường khi gần kỳ dị |
| Bám đường chính xác | CLIK với pseudo-inverse, **chậm lại dọc đường** | 0.44 mm so với 53 đến 62 mm | Tốn thêm thời gian; vẫn cần DLS làm lưới an toàn |
| Thừa khớp | Thêm chiếu null space | Xa giới hạn khớp mà kẹp đứng yên | Chiếu bằng $\mathbf J^\#$, không bằng bản có damping |
| Tay 5 khớp | Chỉ vị trí, thêm góc $\varphi$ nếu còn thừa | Không đạt được tư thế 6 chiều bất kỳ | Đừng đưa đủ 6 hàng vào $\mathbf J$ |
| Vi điều khiển, không có thư viện ma trận | Transpose | Không nghịch đảo ma trận | Chậm: 32 vòng so với 5 |
| Có vật cản | Planner (MoveIt), IK chỉ là bước con | IK không biết vật cản | |

**Theo CPU, tần số và RAM.** Số phép nhân đếm tay cho tay 5 khớp: mỗi khớp 18 phép cho Rodrigues, 36 cho ghép hai phép biến đổi, 15 cho một cột $\mathbf J$; RNEA khoảng 153 phép mỗi khớp. Cột ESP32 là **ước lượng, chưa đo**, cùng giả định với [mục 03.10](03_estimation_localization.md#choose): 10 chu kỳ máy mỗi phép nhân `float32`, 240 MHz. Cột Python đo trên Xeon 2.8 GHz với code của chương.

| Thuật toán | Phép nhân | ESP32 (ước lượng) | Python, đo | RAM `float32` | Tần số hợp lý | Nơi chạy |
|---|---|---|---|---|---|---|
| Odometry mọi loại đế | dưới 20 | dưới 1 µs | | dưới 100 B | 50-1000 Hz | MCU bất kỳ |
| IK giải tích | khoảng 20, thêm 6 hàm lượng giác | khoảng 10 µs | 8 µs | dưới 100 B | đến 1 kHz | MCU có FPU |
| FK và $\mathbf J$ | 345 | 14 µs | 263 µs | 0.4 kB | đến 1 kHz | MCU có FPU, PC |
| Một bước DLS | 400 | 17 µs | 280 µs | 0.5 kB | 50-500 Hz | MCU có FPU, PC |
| Transpose, 32 vòng (trung vị) | 12 800 | 0.5 ms | | 0.5 kB | 10-100 Hz | MCU không có thư viện ma trận |
| LM, 15 vòng (95 %) | 8 700 | 0.4 ms | 1.8 ms cho 3 vòng | 0.6 kB | theo yêu cầu | PC; MCU nếu chấp nhận thời gian không cố định |
| SVD của $\mathbf J$ ($3\times4$) | khoảng 1000 | 40 µs | 7 µs (LAPACK) | 0.3 kB | giám sát 10 Hz | PC |
| RNEA | 765 | 32 µs | 1.5 ms | 1 kB | 100-1000 Hz | PC realtime, MCU có FPU |
| $\mathbf M(\mathbf q)$ và giải bài toán thuận | 3900 | 0.16 ms | 7.1 ms | 1.2 kB | 1 kHz trong mô phỏng | PC |

Thư viện C nhanh hơn numpy hàng trăm lần: `mj_inverse` của MuJoCo tính cùng bài toán RNEA này trong 3.2 µs. Python đủ cho IBVS 30 Hz, không đủ cho Computed Torque từ 500 Hz.

**Theo môi trường:**

| Hoàn cảnh | Chọn | Tránh |
|---|---|---|
| Tay nhỏ, servo RC, lệnh góc 50 Hz như repo C | IK trên PC, gửi góc; bù trọng lực tĩnh ($\pi_4,\pi_5$) | Computed Torque: servo RC không nhận lệnh mô-men |
| Cobot có cảm biến mô-men, 1 kHz | RNEA bằng C++ trên PC realtime, nhận dạng $\boldsymbol\pi$ bằng quỹ đạo kích thích | Quán tính lấy từ CAD chưa kiểm |
| Trong nhà, sàn phẳng, lối đi rộng | Đế vi sai | Skid-steer: hao pin, hỏng sàn |
| Khe hẹp, cần đi ngang | Mecanum hoặc omni, thêm IMU | Sàn có rãnh, bụi, dốc |
| Ngoài trời, sàn gồ ghề | Skid-steer, $B/L$ nhỏ, trọng tâm lệch về một trục, gyro để đo $\chi$ | Tin góc quay từ encoder |
| Quãng dài, tốc độ cao | Ackermann | Planner cho phép quay tại chỗ |

## Nguồn

- Code và số liệu của các repo: đường dẫn ghi tại chỗ trích.
- S. R. Buss, [*Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods*](https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/iksurvey.pdf): transpose, DLS và phân tích bằng SVD. Chỉ đọc qua kết quả tìm kiếm; công thức trong chương được dẫn xuất và test lại.
- A. Mandow và cộng sự, "Experimental kinematics for wheeled skid-steer mobile robots", *IROS*, 2007, trang 1222-1227; J. L. Martínez và cộng sự, ["Approximating Kinematics for Tracked Mobile Robots"](https://journals.sagepub.com/doi/abs/10.1177/0278364905058239), *IJRR* 24, 2005, trang 867-878: mô hình ICR. Chỉ đọc phần tóm tắt.
- K. M. Lynch, F. C. Park, *Modern Robotics*, Cambridge University Press, 2017: PoE, Jacobian, động lực học. Sách đó xếp twist theo $(\boldsymbol\omega,\mathbf v)$.
- B. Siciliano và cộng sự, *Robotics: Modelling, Planning and Control*, Springer, 2009: DH, CLIK, Lagrange, Newton-Euler.
- G. Campion, G. Bastin, B. d'Andréa-Novel, "Structural properties and classification of kinematic and dynamic models of wheeled mobile robots", *IEEE T-RA* 12(1), 1996: phân loại đế theo độ cơ động. R. W. Brockett, "Asymptotic Stability and Feedback Stabilization", 1983. Nhắc theo kiến thức chung, chưa đọc lại bản gốc trong phiên này.
- Mệnh đề 4 về $\chi$ và ngưỡng tải được dẫn xuất trong chương này và kiểm bằng MuJoCo 4.2.0, không trích từ bài báo nào.
- T. Yoshikawa, "Manipulability of Robotic Mechanisms", *IJRR* 4(2), 1985; Y. Nakamura, H. Hanafusa, "Inverse Kinematic Solutions With Singularity Robustness for Robot Manipulator Control", *ASME JDSMC*, 1986: chỉ số manipulability và damping thích nghi.
