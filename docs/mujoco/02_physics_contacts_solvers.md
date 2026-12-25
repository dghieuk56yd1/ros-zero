# MuJoCo 02. Vật lý, tiếp xúc và bộ giải

!!! abstract "Bước 14/21 · Tầng 4: Mô phỏng"
    - **Cần có trước**: [Bước 13](01_mjcf_modeling_urdf2mjcf.md), phương trình bánh xe ([mục 02.8](../book/02_kinematics_dynamics.md#bases)).
    - **Học xong làm được**: chọn tiếp xúc, ma sát, bộ giải; biết vật trôi khỏi tay kẹp vì đâu.
    - **Nối sang bước sau**: robot đã đúng **vật lý**. Bước 15 nối nó vào ROS 2.

Một khối hộp nằm yên trên sàn MuJoCo thật ra đang lún 0.37 mm. Kẹp chặt nó bằng lực gấp 16 lần mức cần thiết, nó vẫn trôi xuống 17 mm mỗi giây. Cả hai đều không phải lỗi, chúng là hệ quả tính được của mô hình tiếp xúc mềm. Trang này dẫn ra các công thức đó, kiểm lại bằng mô phỏng, rồi dùng chúng để cấu hình tay kẹp, xe 4 bánh và bánh Mecanum.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi con số lấy từ [`mujoco_contact_lab.py`](../scripts/mujoco_contact_lab.py), 18 test, trên MuJoCo 3.17.0 và 4.2.0 cho cùng kết quả. Bộ giải Newton và PGS tự viết khớp `qacc` của MuJoCo tới $10^{-14}$. Thí nghiệm nghiêng khay chạy trên file MJCF **gốc** của repo B.
    - **Chỉ đọc**: tài liệu MuJoCo 4.2.0, tài liệu Gazebo, PhysX, DART.
    - **Chưa làm**: so độ trượt, độ nảy với vật thật.

```bash
python3 docs/scripts/mujoco_contact_lab.py      # khoảng 5 giây; từng mục: maximal integrators contact solver cone grip skid mecanum belt
python3 -m pytest -q docs/scripts/test_mujoco_contact_lab.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [Tay máy, mục 02.7](../book/02_kinematics_dynamics.md#dynamics) | $\mathbf M\dot{\mathbf v}+\mathbf C\mathbf v+\mathbf g=\boldsymbol\tau$ | Thêm lực tiếp xúc $\mathbf J^\top\mathbf f$ và cách tìm $\mathbf f$ |
| [Đế di động, mục 02.8](../book/02_kinematics_dynamics.md#bases) | Hệ số $\chi$ của skid-steer, động học Mecanum | Vì sao mô phỏng cho $\chi$ sai, ba cách làm bánh Mecanum |
| [MJCF, mục 01.7](01_mjcf_modeling_urdf2mjcf.md#loops) | Độ hở của `connect` | Chứng minh công thức |

**Ký hiệu chung**: $h$ là `timestep` (s), $\mathbf M$ ma trận khối lượng, $\mathbf v$ vận tốc suy rộng, $\mathbf a=\dot{\mathbf v}$, $\mathbf J$ Jacobian của ràng buộc, $\mathbf f$ lực ràng buộc (N), $r$ độ vi phạm (m, âm khi xuyên vào nhau), $\mu$ hệ số ma sát (không đơn vị). Trọng lực $g=9.81$ m/s².

## 02.1. Tọa độ suy rộng và tọa độ cực đại {#coordinates}

### 02.1.1. Tại sao cần

Hai trường phái mô tả cùng một cánh tay. Chọn trường phái nào quyết định khớp có bị "rời ra" khi chịu tải không, và tốn bao nhiêu phép tính. Đây là khác biệt gốc rễ giữa MuJoCo và ODE, không phải chuyện nhanh chậm của code.

### 02.1.2. Hình dung

- **Suy rộng** (generalized, reduced): cánh tay là một **danh sách góc**. Khớp không thể rời vì không có con số nào diễn tả việc nó rời.
- **Cực đại** (maximal): mỗi khâu là một vật bay tự do, khớp là **sợi dây chun** kéo chúng lại. Sai số nằm ở sợi dây.

```mermaid
flowchart TB
    subgraph S["Suy rộng"]
      direction LR
      Q["q1 … q5<br/>5 số"] --> F["FK"] --> P1["pose mọi khâu,<br/>luôn dính nhau"]
    end
    subgraph X["Cực đại"]
      direction LR
      P2["5 khâu × 6 số<br/>= 30 số"] --> C["25 phương trình<br/>giữ khớp"] --> E["sai số phải sửa<br/>mỗi bước"]
    end
```

### 02.1.3. Giải phẫu

Con lắc điểm khối lượng $m$ trên thanh dài $\ell$:

- Suy rộng: một biến $q$, $m\ell^2\ddot q=-mg\ell\cos q$. Vị trí $\mathbf p=\ell(\cos q,-\sin q)$ **luôn** cách tâm đúng $\ell$.
- Cực đại: hai biến $\mathbf p=(x,y)$ và ràng buộc $c(\mathbf p)=\tfrac12(\mathbf p^\top\mathbf p-\ell^2)=0$. Đạo hàm: $\dot c=\mathbf p^\top\dot{\mathbf p}=\mathbf J\dot{\mathbf p}$. Mỗi bước tìm lực căng $\lambda$ để $\mathbf J\mathbf v^+=0$.

$\mathbf J\mathbf v^+=0$ chỉ cấm **vận tốc** dọc thanh. Bước vị trí $\mathbf p^+=\mathbf p+h\mathbf v^+$ đi theo tiếp tuyến, nên

$$
\lVert\mathbf p^+\rVert^2=\lVert\mathbf p\rVert^2+h^2\lVert\mathbf v^+\rVert^2>\lVert\mathbf p\rVert^2
$$

Thanh **chỉ dài ra**, không bao giờ co lại. Baumgarte chữa bằng cách đòi $\mathbf J\mathbf v^+=-\frac\beta hc$, tức mỗi bước sửa một phần $\beta$ của sai số, đổi lại bơm thêm chút năng lượng.

| Công cụ | Khớp của robot | Ghi chú |
|---|---|---|
| MuJoCo | suy rộng | vòng kín và tiếp xúc là ràng buộc mềm |
| Gazebo Classic với ODE (mặc định) | cực đại | `erp`, `cfm` chính là Baumgarte và độ mềm |
| Gazebo Sim với DART (mặc định) | suy rộng | bản đi kèm Humble là Fortress |
| Bullet | cả hai: `btRigidBody` cực đại, `btMultiBody` suy rộng (Featherstone) | tùy cách nạp URDF |
| PhysX, Isaac Sim | articulation: suy rộng; joint nối vật rời: cực đại | tài liệu PhysX ghi articulation "không có sai số khớp" |

Với $n$ khâu nối tiếp, suy rộng có $n$ ẩn, cực đại có $6n$ ẩn và $5n$ phương trình khớp. Đổi lại, cực đại xử lý vòng kín và vật gãy rời tự nhiên hơn.

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:maximal"
```

### 02.1.4. Ví dụ số

Con lắc dài 1 m thả từ phương ngang, chạy 10 s:

| $h$ | Cực đại, chỉ ép vận tốc | Cực đại, Baumgarte $\beta=0.2$ | Suy rộng (MuJoCo) |
|---|---|---|---|
| 1 ms | 1.0427 m | 1.0000 m | 1 m, sai dưới $10^{-14}$ |
| 5 ms | **1.1852 m** | 1.0011 m | 1 m, sai dưới $10^{-14}$ |

### 02.1.5. Bẫy hay gặp

- **"MuJoCo không có sai số ràng buộc"** chỉ đúng với khớp trong cây. `equality`, giới hạn khớp, tiếp xúc đều mềm.
- **So Gazebo với MuJoCo mà quên hỏi engine nào.** Gazebo Classic + ODE và Gazebo Sim + DART khác nhau nhiều hơn DART khác MuJoCo.
- **Chuỗi rất dài** (cáp 100 đốt): ma trận suy rộng dày dần theo chiều dài chuỗi, tọa độ cực đại có thể nhanh hơn.

### 02.1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Cánh tay repo C có 5 khớp tay và 1 khớp kẹp. Mỗi trường phái cần bao nhiêu ẩn vị trí và phương trình khớp?</summary>

Suy rộng: 6 ẩn, 0 phương trình. Cực đại: $6\cdot6=36$ ẩn, $5\cdot6=30$ phương trình. Hiệu đúng bằng 6 bậc tự do.
</details>

## 02.2. Bộ tích phân: `Euler`, `implicit`, `implicitfast`, `RK4`, `discrete` {#integrators}

### 02.2.1. Tại sao cần

Tăng `kp` của servo lên một chút, cánh tay rung rồi bay khỏi màn hình với `Nan, Inf or huge value in QACC`. Phần lớn trường hợp không phải do vật lý, mà do $h$ vượt giới hạn ổn định của bộ tích phân. Giới hạn đó tính được bằng tay.

### 02.2.2. Hình dung

Lái xe nhìn qua kính chiếu hậu mỗi 2 giây một lần. Đường thẳng thì ổn, đường ngoằn ngoèo (lò xo cứng) thì lao xuống mương. Euler hiện dùng lực ở **đầu** bước, phương pháp ẩn dùng lực dự đoán ở **cuối** bước.

```mermaid
flowchart TB
    F{"Lực nào cứng nhất?"} -->|"không có, cần giữ năng lượng"| R["RK4"]
    F -->|"cản: kv, damping, chất lỏng"| I["implicitfast"]
    F -->|"lò xo: kp cao, tay kẹp, vật mềm"| D["discrete<br/>(từ 3.17)"]
    F -->|"con quay quay nhanh, chuỗi dài"| M["implicit"]
```

### 02.2.3. Giải phẫu

Cập nhật chung của MuJoCo, trừ RK4:

$$
\mathbf v^+=\mathbf v+h\,\hat{\mathbf M}^{-1}\mathbf M\,\mathbf a,\qquad \mathbf q^+=\mathbf q\oplus h\,\mathbf v^+
$$

$\oplus$ là phép cộng của [mục 01.1](01_mjcf_modeling_urdf2mjcf.md#model-data). Các bộ tích phân chỉ khác nhau ở $\hat{\mathbf M}$:

| `integrator` | $\hat{\mathbf M}$ | Xử lý ẩn |
|---|---|---|
| `Euler` | $\mathbf M+h\,\mathbf D_\text{joint}$ | chỉ `joint damping` |
| `implicitfast` | $\mathbf M+h\,\mathbf D$, đối xứng hóa | mọi lực phụ thuộc vận tốc trừ Coriolis |
| `implicit` | $\mathbf M+h\,\mathbf D$, đủ Coriolis | tất cả, tốn hơn (LU) |
| `discrete` | $\mathbf M+h\mathbf D+h^2\mathbf K$ | thêm độ cứng của lò xo và `kp` |

với $\mathbf D=-\partial\boldsymbol\tau/\partial\mathbf v$, $\mathbf K=-\partial\boldsymbol\tau/\partial\mathbf q$.

**Giới hạn ổn định, dẫn từ một khớp.** Khớp quán tính $I$, servo $\tau=-k_pq-k_vv$. Đặt $\omega=\sqrt{k_p/I}$ (rad/s).

*a) Chỉ có cản, tính hiện:* $v^+=\left(1-\frac{hk_v}I\right)v$. Ổn định khi $\left\lvert1-\frac{hk_v}I\right\rvert<1$, tức $h<\dfrac{2I}{k_v}$. Tính ẩn: $v^+=\dfrac v{1+hk_v/I}$, luôn co lại, ổn định với **mọi** $h$.

*b) Chỉ có lò xo:* $v^+=v-h\omega^2q$, $q^+=q+hv^+$. Ma trận chuyển có định thức $\det=1$ và vết $\operatorname{tr}=2-h^2\omega^2$. Trị riêng nằm trên đường tròn đơn vị khi $\lvert\operatorname{tr}\rvert<2$, vậy $h<\dfrac2\omega$. Mọi bộ tích phân tính lò xo hiện đều vướng giới hạn này. RK4 rộng hơn: $h<2\sqrt2/\omega$.

*c) Lò xo và cản tới hạn* ($k_v=2I\omega$). Đặt $x=h\omega$ và dùng điều kiện Jury $1+\operatorname{tr}+\det>0$:

- cản hiện: $\det=1-2x$, $\operatorname{tr}=2-2x-x^2$, điều kiện $x^2+4x-4<0$, tức $x<2(\sqrt2-1)=0.828$.
- cản ẩn: $\det=\dfrac1{1+2x}$, $\operatorname{tr}=1+\dfrac{1-x^2}{1+2x}$, điều kiện $x^2-4x-4<0$, tức $x<2(\sqrt2+1)=4.83$.

Thêm cản đúng mức vào servo làm `Euler` **kém** ổn định đi, còn `implicitfast` tốt lên gần 6 lần. ∎

**Tiếp xúc cũng là lò xo**, với $\omega=\dfrac1{\tau\zeta}$ từ `solref` ([mục 02.3](#contact)). MuJoCo tự bảo vệ bằng cách nâng $\tau$ lên ít nhất $2h$ (cờ `refsafe`).

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:integrators"
```

### 02.2.4. Ví dụ số

**a) Bước lớn nhất còn ổn định**, khâu $I=10^{-4}$ kg·m² (cỡ khâu cổ tay repo C), tìm bằng chia đôi trên MuJoCo:

| Lực | Công thức | `Euler` | `implicitfast` | `RK4` | `discrete` |
|---|---|---|---|---|---|
| `kv` 0.01 | $2I/k_v=20$ ms | 19.99 ms | mọi $h$ | 27.9 ms | mọi $h$ |
| `kp` 10 | $\omega=316$, $2/\omega=6.32$ ms | 6.31 ms | 6.31 ms | 8.90 ms | mọi $h$ |
| `kp` 10, `kv` 0.0632 | 2.62 ms và 15.3 ms | **2.61 ms** | 15.3 ms | 8.80 ms | mọi $h$ |

Thêm `armature` $2\cdot10^{-3}$ kg·m² vào dòng giữa: $\omega=\sqrt{10/2.1\cdot10^{-3}}=69$ rad/s, giới hạn thành 29 ms, rộng hơn 4.6 lần. Đây là lý do `armature` đúng thực tế thường tự chữa được bệnh nổ mô phỏng.

**b) Giữ năng lượng.** Con lắc đôi không ma sát, 10 s, sai số năng lượng so với động năng lớn nhất:

| $h$ | `Euler`, `implicitfast`, `discrete` | `implicit` | `RK4` |
|---|---|---|---|
| 1 ms | $-6.2\,\%$ | $+19.3\,\%$ | $-0.000\,\%$ |
| 2 ms | $-26.5\,\%$ | $-3.6\,\%$ | $-0.000\,\%$ |
| 5 ms | $-73.5\,\%$ | $+41.6\,\%$ | $-0.009\,\%$ |

RK4 thắng tuyệt đối ở hệ **trơn**. Khi có tiếp xúc, lực nhảy bậc làm bậc 4 không còn ý nghĩa, mà vẫn tốn gấp 4.

### 02.2.5. Bẫy hay gặp

- **`discrete` ổn định không có nghĩa là đúng.** Bước 50 ms với $\omega=316$ rad/s cho kết quả êm nhưng servo mềm hơn thật nhiều lần.
- **Giảm $h$ để chữa mọi thứ**: mô phỏng chậm đi tương ứng. Kiểm tra `armature`, quán tính suy biến và `kp` vô lý trước.
- **`RK4` cho robot có bánh xe hoặc tay kẹp**: tốn gấp 4, không lợi gì.
- **Cảnh báo `BADQACC` rồi mô hình tự về tư thế đầu**: MuJoCo tự `reset` khi nổ. Đọc `data.warning`, nếu không bạn sẽ tưởng robot tự nhảy về nhà.

### 02.2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Repo B chạy bánh xe bằng `velocity kv="10"`, chế độ nhanh có `timestep` 0.004. Vì sao không nổ với quán tính bánh cỡ 0.01 kg·m²?</summary>

Với cản hiện, giới hạn là $2\cdot0.0107/10=2.1$ ms, nhỏ hơn 4 ms: `Euler` sẽ nổ khi bánh nhấc khỏi sàn. File kho hàng của repo B đặt `integrator="implicitfast"` (`_references/sorting-robot-sim/models/world/warehouse.xml:3`), nên cản này được tính ẩn và ổn định với mọi $h$.
</details>

<details markdown="1">
<summary markdown="span">Servo `kp=50`, khâu có tổng quán tính $I=2\cdot10^{-3}$ kg·m², `implicitfast`, không cản. $h=2$ ms có ổn không? Còn 20 ms?</summary>

$\omega=\sqrt{50/0.002}=158$ rad/s, giới hạn $2/158=12.6$ ms. 2 ms ổn, 20 ms nổ. Đặt `dampratio="1"` thì giới hạn thành $4.83/158=30.5$ ms, lúc đó 20 ms cũng ổn.
</details>

## 02.3. Tiếp xúc mềm: `solref` và `solimp` {#contact}

### 02.3.1. Tại sao cần

Va chạm cứng tuyệt đối đòi giải bài toán bù (complementarity), không lồi và có thể vô nghiệm. MuJoCo đổi lấy một bài toán **lồi, luôn có nghiệm duy nhất**, bằng cách cho phép vật lún một chút. Hai bộ số `solref`, `solimp` nói lún bao nhiêu và hồi lại nhanh thế nào.

### 02.3.2. Hình dung

Sàn là tấm nệm. `solref` là lò xo và giảm chấn bên trong nệm. `solimp` là **độ rắn** của nệm: 1 là đá, 0 là không khí, và nệm rắn dần khi lún sâu.

```mermaid
flowchart LR
    R["độ lún r"] --> I["solimp:<br/>d(r) từ d0 tới dw"]
    R --> K["solref:<br/>a_ref = −b·v − k·r"]
    I --> C["a_c = (1−d)·a_u + d·a_ref"]
    K --> C
    U["a_u: gia tốc<br/>khi không có tiếp xúc"] --> C
    C --> F["lực f"]
```

### 02.3.3. Giải phẫu

**Phương trình chính.** Xét một ràng buộc đơn, $a_u$ là gia tốc tương đối nếu không có ràng buộc, $a_c$ là gia tốc khi có. Bộ giải đặt lực

$$
f=\frac{a_\text{ref}-a_c}R,\qquad a_\text{ref}=-b\,\dot r-k\,r,\qquad R=\frac{1-d}d\,A
$$

- $A$ (kg⁻¹): lực 1 N làm ràng buộc tăng tốc bao nhiêu, tức nghịch đảo khối lượng hiệu dụng. MuJoCo dùng xấp xỉ $\hat A$ tính một lần lúc biên dịch.
- $R$: độ "xốp". $d\in(0,1)$ là **trở kháng** (impedance).

**Mệnh đề.** $a_c=(1-d)\,a_u+d\,a_\text{ref}$.

*Chứng minh.* Định luật Newton: $a_c=a_u+Af$. Thay $f$: $a_c=a_u+\frac d{1-d}(a_\text{ref}-a_c)$. Nhân hai vế với $(1-d)$: $(1-d)a_c+d\,a_c=(1-d)a_u+d\,a_\text{ref}$. ∎

Vậy $d$ đúng là **tỉ lệ pha trộn**: $d\to1$ thì ràng buộc quyết định tất cả, $d\to0$ thì ràng buộc biến mất.

**`solref="τ ζ"`** (hằng số thời gian s, tỉ số cản). MuJoCo đặt

$$
b=\frac2{d_w\tau},\qquad k=\frac{d(r)}{d_w^2\tau^2\zeta^2}
$$

*Vì sao có $d_w$.* Thay vào mệnh đề trên khi đã lún đủ sâu ($d=d_w$): $\ddot r+\frac2\tau\dot r+\frac1{\tau^2\zeta^2}r=(1-d)a_u$. Đó là dao động tử có tần số riêng $\frac1{\tau\zeta}$ và tỉ số cản đúng bằng $\zeta$. Các hệ số $d_w$ được chọn để $\tau,\zeta$ giữ nguyên ý nghĩa.

**`solref="−K −B"`** (hai số âm): đặt thẳng độ cứng và cản, $k=K\,d(r)/d_w^2$, $b=B/d_w$. Dùng khi khớp với phép đo, hoặc khi cần vật **nảy**.

**`solimp="d0 dw width midpoint power"`**: $d(r)$ đi từ $d_0$ (vừa chạm) lên $d_w$ (lún quá `width` mét) theo đường chữ S. Với $x=\lvert r\rvert/\text{width}$, `midpoint` $=m$, `power` $=p$:

$$
d(r)=d_0+y\,(d_w-d_0),\qquad y=\begin{cases}x^p/m^{p-1}&x\le m\\1-(1-x)^p/(1-m)^{p-1}&m<x<1\\1&x\ge1\end{cases}
$$

**Độ lún khi đứng yên.** Cho $a_c=0$, $\dot r=0$, $a_u=-g$: $d\,k\lvert r\rvert=(1-d)g$, thay $k$ vào:

$$
\boxed{\ \lvert r\rvert=\frac{(1-d)\,d_w^2\,\tau^2\zeta^2}{d^2}\,g\ }
$$

**Khối lượng biến mất.** Viên bi và cái xe lún như nhau, khác hẳn lò xo thật. Đó là hệ quả của việc $R$ tỉ lệ với $A$. Với ràng buộc chịu lực $f$ biết trước, thay $g$ bằng $f\hat A$ thì ra công thức độ hở ở [mục 01.7](01_mjcf_modeling_urdf2mjcf.md#loops).

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:impedance"
```

### 02.3.4. Ví dụ số

**a) Tính tay độ lún với giá trị mặc định** ($\tau=0.02$, $\zeta=1$, $d_0=0.9$, $d_w=0.95$, `width` 1 mm):

1. Đoán $d=0.9$: $\lvert r\rvert=\frac{0.1\cdot0.9025\cdot4\cdot10^{-4}}{0.81}\cdot9.81=0.437$ mm.
2. Cập nhật $d$: $x=0.437$, $y=x^2/0.5=0.382$, $d=0.919$. Tính lại: 0.339 mm.
3. Lặp tới khi đứng yên: $x=0.367$, $d=0.9135$, $\lvert r\rvert=0.367$ mm.

**b) So với MuJoCo** (bi 0.1 kg, `condim=1`):

| `solref` | $d_0$ | Công thức | MuJoCo |
|---|---|---|---|
| `0.02 1` | 0.9 | 367.2 µm | 367.2 µm |
| `0.01 1` | 0.9 | 107.8 µm | 107.8 µm |
| `0.004 1` | 0.9 | 17.5 µm | 17.5 µm |
| `0.02 1` | 0.95 | 196.2 µm | 196.2 µm |
| `-100000 -632` | 0.9 | 10.9 µm | 10.9 µm |

Giảm $\tau$ 5 lần bớt lún 21 lần. Tăng $d_0$ từ 0.9 lên 0.95 chỉ bớt 1.9 lần.

**c) Độ nảy**, thả từ 20 cm:

| `solref` | `0.02 1` | `0.02 0.2` | `-10000 -200` | `-10000 -20` | `-10000 0` |
|---|---|---|---|---|---|
| nảy lại | 0 % | 32 % | 0 % | 54 % | 100 % |

MuJoCo không có tham số restitution. Muốn nảy thì giảm cản, và nên dùng dạng số âm vì khi đó độ cứng không đổi theo.

### 02.3.5. Bẫy hay gặp

- **Tăng `dampratio` để "cản nhiều hơn"**: với $\tau$ cố định, $k\propto1/\zeta^2$, nên thực tế bạn đang làm nệm **mềm** đi.
- **`solimp="0.99 0.99 …"` cho mọi thứ**: $R\to0$, bài toán gần suy biến, Newton cần nhiều vòng lặp hơn và vật rung.
- **Nhầm hai bộ số**: `solimp="0.02 1"` đặt $d_0=0.02$, gần như tắt tiếp xúc. Vật rơi xuyên sàn.
- **Trộn hai geom**: mặc định `solref`, `solimp` lấy **trung bình**. Làm cứng một bên chỉ được một nửa. Đặt `priority="1"` cho bên muốn quyết định.

### 02.3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Vừa chạm sàn với $r=0$, $\dot r=0$, sàn đỡ được bao nhiêu phần trăm trọng lượng?</summary>

$a_\text{ref}=0$ nên $a_c=(1-d_0)a_u=-0.1g$. Lực là $f=m(a_c-a_u)=0.9mg$: 90 %. Vật tiếp tục rơi với gia tốc $0.98$ m/s² cho tới khi lò xo đủ căng.
</details>

<details markdown="1">
<summary markdown="span">Với `timestep` 0.004, đặt `solref="0.004 1"`. Độ lún là bao nhiêu?</summary>

`refsafe` nâng $\tau$ lên $2h=0.008$. Độ lún theo $\tau=0.008$: khoảng $0.437\cdot0.16=0.07$ mm, gấp 4 lần con số bạn tưởng.
</details>

## 02.4. Bộ giải: Newton, CG, PGS {#solver}

### 02.4.1. Bài toán

Có $n_v$ gia tốc chưa biết và $n_c$ ràng buộc bất đẳng thức (tiếp xúc chỉ **đẩy**, không kéo). Phải tìm $\mathbf a$ và $\mathbf f\ge0$ cùng lúc: lực phụ thuộc gia tốc, gia tốc phụ thuộc lực. Bộ giải là phần tốn thời gian nhất của một bước mô phỏng có tiếp xúc.

**Hình dung.** Đổ bi vào một cái bát trơn. Hình cái bát do quán tính, trọng lực và mọi tiếp xúc nặn thành. Bát **lồi** nên chỉ có một đáy, và bi luôn lăn tới đúng chỗ đó. Newton nhìn độ cong rồi nhảy thẳng tới đáy. PGS mỗi lần chỉ đi dọc một trục tọa độ, như leo cầu thang trong thung lũng hẹp.

```mermaid
flowchart LR
    P["Chi phí lồi<br/>theo gia tốc a"] --> N["Newton<br/>dùng độ cong đầy đủ"]
    P --> C["CG<br/>dùng độ dốc"]
    P -->|"đối ngẫu"| D["Chi phí theo lực f ≥ 0"] --> G["PGS<br/>từng lực một"]
```

### 02.4.2. Mô hình toán và chứng minh

Bài toán gốc (primal) MuJoCo giải:

$$
\min_{\mathbf a}\ \tfrac12(\mathbf a-\mathbf a_u)^\top\mathbf M(\mathbf a-\mathbf a_u)+\sum_{i=1}^{n_c}s_i(\mathbf J_i\mathbf a-a_{\text{ref},i}),\qquad s_i(x)=\begin{cases}\dfrac{x^2}{2R_i}&x<0\\0&x\ge0\end{cases}
$$

Số hạng đầu là nguyên lý Gauss: gia tốc thật là gia tốc **gần** gia tốc tự do $\mathbf a_u$ nhất theo thước đo $\mathbf M$. Số hạng sau phạt khi ràng buộc tăng tốc chậm hơn $a_\text{ref}$.

**Mệnh đề.** Bài toán có nghiệm duy nhất, và tại nghiệm $\mathbf M\mathbf a=\mathbf M\mathbf a_u+\mathbf J^\top\mathbf f$ với $f_i=\max\left(0,\ \dfrac{a_{\text{ref},i}-\mathbf J_i\mathbf a}{R_i}\right)$.

*Chứng minh.* $\mathbf M$ xác định dương nên số hạng đầu lồi chặt. $s_i$ lồi và có đạo hàm liên tục. Tổng lồi chặt và tiến ra vô cùng, nên có đúng một cực tiểu, tại đó gradient bằng 0: $\mathbf M(\mathbf a-\mathbf a_u)+\sum_i\mathbf J_i^\top s_i'=0$. Đặt $f_i=-s_i'(\mathbf J_i\mathbf a-a_{\text{ref},i})$ thì được đúng hai công thức trên. Dòng thứ nhất là định luật Newton, dòng thứ hai là luật tiếp xúc mềm ở [mục 02.3](#contact), và $f_i\ge0$ tự động. ∎

**Newton.** Trên tập ràng buộc đang hoạt động $\mathcal A=\{i:\mathbf J_i\mathbf a<a_{\text{ref},i}\}$, chi phí là hàm bậc hai với Hessian $\mathbf H=\mathbf M+\mathbf J_\mathcal A^\top\mathbf R_\mathcal A^{-1}\mathbf J_\mathcal A$. Đoán đúng $\mathcal A$ thì **một** bước là tới đáy. Số vòng lặp vì thế là số lần đổi tập $\mathcal A$, thường 2 đến 3.

**PGS** giải bài toán đối ngẫu $\min_{\mathbf f\ge0}\tfrac12\mathbf f^\top(\mathbf A+\mathbf R)\mathbf f+\mathbf f^\top(\mathbf J\mathbf a_u-\mathbf a_\text{ref})$, $\mathbf A=\mathbf J\mathbf M^{-1}\mathbf J^\top$, bằng cách tối ưu lần lượt từng $f_i$ rồi cắt về 0.

### 02.4.3. Mã giả

$$
\begin{array}{l}
\textbf{Newton}(\mathbf M,\mathbf a_u,\mathbf J,\mathbf a_\text{ref},\mathbf R):\\
\quad \mathbf a\leftarrow\mathbf a_u\ \text{(or warm start)}\\
\quad \textbf{repeat}\\
\qquad \mathcal A\leftarrow\{i:\mathbf J_i\mathbf a<a_{\text{ref},i}\},\quad \mathbf f_\mathcal A\leftarrow\mathbf R_\mathcal A^{-1}(\mathbf a_{\text{ref}}-\mathbf J\mathbf a)_\mathcal A\\
\qquad \mathbf g\leftarrow\mathbf M(\mathbf a-\mathbf a_u)-\mathbf J_\mathcal A^\top\mathbf f_\mathcal A;\quad \textbf{if }\lVert\mathbf g\rVert<\varepsilon\ \textbf{return }\mathbf a\\
\qquad \mathbf p\leftarrow-(\mathbf M+\mathbf J_\mathcal A^\top\mathbf R_\mathcal A^{-1}\mathbf J_\mathcal A)^{-1}\mathbf g\\
\qquad \mathbf a\leftarrow\mathbf a+\alpha\,\mathbf p,\quad \alpha=\arg\min\ \text{along }\mathbf p\\[4pt]
\textbf{PGS}: \textbf{for each sweep, for } i=1..n_c:\ f_i\leftarrow\max\left(0,\ f_i-\dfrac{[(\mathbf A+\mathbf R)\mathbf f]_i+b_i}{A_{ii}+R_i}\right)
\end{array}
$$

### 02.4.4. Code chạy được

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:solver"
```

Mảng `efc_J`, `efc_aref`, `efc_R` của `mjData` là đúng $\mathbf J,\mathbf a_\text{ref},\mathbf R$ ở trên, nên có thể lấy bài toán thật ra giải lại và so.

### 02.4.5. Phân tích

| | Newton | CG | PGS |
|---|---|---|---|
| Mỗi vòng | $O(n_cn_v^2+n_v^3)$, ít hơn nhiều nhờ ma trận thưa | $O(n_cn_v)$ | $O(n_c^2)$ |
| Số vòng | 2–5 | 10–100 | 50 đến hàng nghìn |
| Hợp với | gần như mọi robot | nghìn vật rời | ít tiếp xúc, nhiều khớp |
| Yếu ở | $n_v$ rất lớn | điều kiện xấu | **tỉ lệ khối lượng lớn** |

- **Tham số**: `iterations` (100) là trần, hiếm khi chạm. `tolerance` ($10^{-8}$) quyết định lúc dừng. Muốn nhanh thì hạ `iterations` xuống 4–10.
- **Điều kiện thất bại**: Newton không phân kỳ vì có tìm bước theo tia, nhưng nghiệm đúng của bài toán **mềm** vẫn có thể là thứ bạn không muốn (trượt chậm, lún). Đừng chữa bằng cách tăng `iterations`.
- Theo dõi `data.solver_niter`: tăng vọt là dấu hiệu `solimp` quá cứng hoặc mô hình thừa ràng buộc.

### 02.4.6. Ví dụ tính số

**a) Một viên bi, một ràng buộc.** $m=1$ kg, $a_u=-9.81$, vừa chạm nên $a_\text{ref}=0$, $d=0.9$: $R=\frac{0.1}{0.9}\cdot\frac1m=0.111$.

1. $\mathcal A$: $a_u=-9.81<0$, đang hoạt động.
2. $\mathbf H=m+\frac1R=1+9=10$. Gradient tại $a_u$: $-\frac{0-(-9.81)}{0.111}=-88.3$.
3. Bước: $a=-9.81+88.3/10=-0.981$ m/s². Lực $f=\frac{0.981}{0.111}=8.83$ N. Đúng bằng $(1-d)a_u$ và $0.9mg$.

**b) Hai hộp chồng nhau**, hộp 5 kg đè lên hộp 0.5 kg, đẩy ngang 8 N: 8 điểm chạm, nón pyramidal, 32 ràng buộc, 12 ẩn.

| Bộ giải | Vòng | Sai số gia tốc so với `qacc` |
|---|---|---|
| Newton tự viết | 2 | $1.4\cdot10^{-14}$ |
| PGS | 10 | 19 m/s² |
| PGS | 100 | 1.6 m/s² |
| PGS | 1000 | $9\cdot10^{-10}$ |

Vật nặng đè vật nhẹ là ca khó kinh điển của PGS. Tay kẹp nhẹ gắp vật nặng cũng thuộc loại này.

<details markdown="1">
<summary markdown="span">Tự kiểm tra: vì sao tay kẹp chạy ổn với PGS 50 vòng trong engine khác lại "rơi" vật khi đổi vật nặng gấp 10?</summary>

PGS dừng trước khi lực truyền hết qua chuỗi tiếp xúc, tổng lực còn thiếu so với trọng lượng. Thí nghiệm trên: sau 10 vòng tổng lực mới 60 N, trong khi nghiệm là 69 N. Vật nặng hơn cần nhiều vòng hơn. Newton không có hiện tượng này.
</details>

## 02.5. Nón ma sát và `condim` {#friction}

### 02.5.1. Tại sao cần

Cùng $\mu=0.5$, đẩy vật theo trục $x$ cần 4.9 N, đẩy chéo 45° chỉ cần 3.5 N: đó là MuJoCo với cấu hình **mặc định**. Và một ngón kẹp bi cầu kẹp vật rồi để nó quay như con quay, vì tiếp xúc điểm không cản xoay.

### 02.5.2. Hình dung

Nón ma sát: cây bút dựng trên bàn, nghiêng quá góc $\arctan\mu$ thì trượt. `elliptic` là cái nón thật, `pyramidal` là kim tự tháp bốn cạnh nội tiếp trong nón. `condim` là số "tay nắm" của một điểm chạm: chỉ đẩy, thêm chống trượt, thêm chống xoay, thêm chống lăn.

```mermaid
flowchart LR
    C1["condim 1<br/>chỉ pháp tuyến"] --> C3["condim 3<br/>+ trượt 2 hướng"] --> C4["condim 4<br/>+ xoắn quanh pháp tuyến"] --> C6["condim 6<br/>+ lăn 2 hướng"]
```

### 02.5.3. Giải phẫu

Lực tiếp xúc $(f_n,f_1,f_2,\dots)$ phải thỏa:

$$
\text{elliptic: }\ \sqrt{\sum_j\frac{f_j^2}{\mu_j^2}}\le f_n\qquad\qquad \text{pyramidal: }\ \sum_j\frac{\lvert f_j\rvert}{\mu_j}\le f_n
$$

*Đẩy theo góc $\theta$ so với trục tiếp tuyến, nón pyramidal, $\mu_1=\mu_2=\mu$*: $\lvert f\rvert(\lvert\cos\theta\rvert+\lvert\sin\theta\rvert)\le\mu f_n$, nên lực tối đa là $\dfrac{\mu f_n}{\lvert\cos\theta\rvert+\lvert\sin\theta\rvert}$, nhỏ nhất ở 45° và bằng $\mu f_n/\sqrt2$.

| `condim` | Lực thêm vào | Số ràng buộc elliptic / pyramidal | Dùng cho |
|---|---|---|---|
| 1 | – | 1 / 1 | bi đỡ, mặt trơn |
| 3 | trượt $\mu_s$ | 3 / 4 | mặc định, hộp trên sàn |
| 4 | xoắn $\mu_t$ | 4 / 6 | ngón kẹp mềm |
| 6 | lăn $\mu_r$ | 6 / 10 | bi, chai lăn phải dừng |

**`friction="μs μt μr"`**: số đầu không đơn vị, **hai số sau có đơn vị mét**. Mô-men xoắn tối đa là $\mu_tf_n$ (N·m).

*Chọn $\mu_t$ từ kích thước vết chạm.* Vết tròn bán kính $c$, áp suất đều $p=\frac{f_n}{\pi c^2}$, ma sát $\mu$ ở mọi điểm:

$$
\tau_\text{max}=\int_0^c\mu p\,\rho\cdot2\pi\rho\,d\rho=\tfrac23\mu c\,f_n\quad\Rightarrow\quad\mu_t=\tfrac23\mu c
$$

Đầu ngón silicon có vết chạm bán kính 6 mm, $\mu=1$: $\mu_t=0.004$ m, sát giá trị mặc định 0.005.

**Hai geom khác ma sát thì lấy giá trị nào?** Theo thứ tự: bên có `priority` cao hơn quyết định hết. Bằng nhau thì lấy **max từng phần tử**. Từ 4.1 có `fricmix` để đổi thành `min` hoặc `geometric`.

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:cone"
```

### 02.5.4. Ví dụ số

**a) Lực đẩy tối thiểu**, tính theo $\mu mg$:

| Hướng đẩy | 0° | 22.5° | 45° |
|---|---|---|---|
| pyramidal, công thức | 1 | 0.765 | 0.707 |
| pyramidal, đo | 1.01 | 0.78 | 0.72 |
| elliptic, đo | 1.01 | 1.01 | 1.01 |

**b) Bi 0.1 kg, bán kính 5 cm, sau 1 s**, $\mu_t=0.005$ m, $\mu_r=0.002$ m:

- Xoay tại chỗ 10 rad/s: mô-men cản $0.005\cdot0.981=4.9\cdot10^{-3}$ N·m, $I=\frac25mr^2=10^{-4}$, giảm 49 rad/s², dừng sau 0.2 s. `condim` 1 và 3: vẫn 10 rad/s mãi mãi.
- Lăn 10 rad/s: giảm $\frac{0.002\cdot0.981}{I+mr^2}=5.6$ rad/s², còn $10-5.6=4.4$ rad/s. MuJoCo `condim=6`: 4.39. `condim` 1, 3, 4: vẫn 10.

**c) Khay của repo B không trơn như tác giả tưởng.** Khay ghi `friction="0.5"` (`_references/sorting-robot-sim/models/robot/robot.xml:68`), kiện hàng được tạo **không** ghi ma sát (`_references/sorting-robot-sim/sim/conveyor.py:27-28`), nên mang mặc định 1.0. Không bên nào có `priority`, MuJoCo lấy max: ma sát thật trong mô phỏng là **1.0**. Báo cáo của repo lập luận với $\mu\approx0.5$ và góc ma sát 26.6° (`_references/sorting-robot-sim/docs/bao_cao/main.tex:271,285`).

Nghiêng khay của file gốc thật chậm (5°/s) với kiện 2 kg:

| | $\mu$ tiếp xúc | Kiện trôi được 2 cm khi |
|---|---|---|
| như repo | 1.0 | 38.4°, và khay dừng ở 40° **kiện vẫn nằm trên khay** |
| thêm `priority="1"` cho geom `tray` | 0.5 | 28.4°, rồi trượt hẳn |

Trong repo kiện vẫn rơi được vì khay hất lên trong nửa giây. Tức mô phỏng đổ hàng nhờ **quán tính**, còn báo cáo giải thích bằng **trọng lực**. Trên khay thật nghiêng từ từ, hai cách hiểu này cho hai kết quả khác nhau. Sửa một thuộc tính là khớp, máng trượt của chính repo đã làm vậy (`_references/sorting-robot-sim/tools/gen_world.py:296`). `[Đề xuất mới - chưa có trong repo gốc]`

### 02.5.5. Bẫy hay gặp

- **Đặt ma sát thấp ở một bên** rồi thắc mắc sao vẫn bám: quy tắc max. In `data.contact[i].friction` ra xem số thật.
- **`condim` cũng lấy max** giữa hai geom, trừ khi có `priority`.
- **`friction="0"` thay cho `condim="1"`**: MuJoCo nâng ma sát lên một sàn rất nhỏ, bài toán xấu đi. Muốn không ma sát thì dùng `condim="1"` kèm `priority`.
- **Cộng dồn xoắn**: vật chạm bằng một mặt có 4 điểm chạm đã tự cản xoay nhờ cánh tay đòn. Thêm `condim=4` là tính hai lần.

### 02.5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Xe đi thẳng theo hướng 45° của thế giới, `cone="pyramidal"`. Lực kéo tối đa của bánh có đổi không?</summary>

Có. Tiếp tuyến của tiếp xúc trụ hoặc cầu với sàn nằm theo trục **thế giới**, nên đi chéo mất 29 % lực bám. Thêm một lý do dùng `elliptic` cho xe.
</details>

<details markdown="1">
<summary markdown="span">Kẹp vật bằng hai ngón phẳng, mỗi ngón 4 điểm chạm. `condim` 3 đủ chưa?</summary>

Đủ, nếu vết chạm rộng và bộ va chạm trả về nhiều điểm. Kiểm tra `data.ncon`. Ngón tròn hoặc ngón là mesh chỉ cho 1 điểm thì cần 4.
</details>

## 02.6. Vật trôi trong tay kẹp: `impratio` và `noslip` {#slip}

### 02.6.1. Tại sao cần

Bài gắp và thả: kẹp 4 N, vật 50 g, $\mu=1$. Lực cần chỉ $\frac{0.05\cdot9.81}2=0.25$ N mỗi ngón. Dư 16 lần mà vật vẫn trôi ra khỏi tay. Tăng lực kẹp hay ma sát đều vô ích, vì bệnh không nằm ở nón ma sát.

### 02.6.2. Hình dung

Ma sát của MuJoCo là **mật ong rất đặc**, không phải keo. Nó cản vận tốc, nên muốn sinh ra lực thì phải có vận tốc, dù rất nhỏ. Vật treo trong mật ong luôn chìm.

```mermaid
flowchart LR
    W["trọng lượng"] --> V["trôi với vận tốc v"]
    V --> F["lực ma sát = b·v / R_t"]
    F -->|"cân bằng khi"| W
    I["impratio ↑"] -->|"R_t ↓"| F
    N["noslip"] -->|"giải lại với R_t = 0"| F
```

### 02.6.3. Giải phẫu

Hàng ma sát không có độ vi phạm vị trí: $r\equiv0$, nên $k\,r=0$ và $a_\text{ref}=-b\,v$. Khi trôi đều, $a_c=0$, thay vào $f=(a_\text{ref}-a_c)/R$:

$$
v=\frac{R_t\,f_t}b,\qquad R_t=\frac{R_n}{\text{impratio}},\qquad R_n=\frac{1-d}d\hat A,\qquad b=\frac2{d_w\tau}
$$

$$
\boxed{\ v_\text{creep}=\frac{f_t\,\hat A\,(1-d)\,d_w\,\tau}{2\,d\cdot\text{impratio}}\ }
$$

- $f_t$ (N): lực tiếp tuyến mỗi điểm chạm phải gánh.
- $\hat A$ (kg⁻¹): `body_invweight0` của hai vật cộng lại.
- $d$: trở kháng ở độ lún **pháp tuyến** hiện tại.
- Không có $\mu$, và **không có lực kẹp** (nó chỉ đổi nhẹ $d$).

Công thức này đúng cho `elliptic`. Với `pyramidal`, mỗi cạnh kim tự tháp trộn cả pháp tuyến lẫn tiếp tuyến, trôi nhanh gấp đôi và `impratio` lớn làm bài toán xấu đi.

**`noslip_iterations`**: sau khi giải xong, quét lại **chỉ các hàng ma sát** bằng PGS với $R=0$, giữ nguyên lực pháp tuyến. Hết mật ong, thành keo. Giá phải trả: thêm thời gian, động lực học ngược (`mj_inverse`) không còn chính xác, và nghiệm không còn là cực tiểu của một bài toán lồi duy nhất nên có thể rung.

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:grip"
```

### 02.6.4. Ví dụ số

**a) Tính tay cho cấu hình `elliptic`, còn lại mặc định.** Vật 50 g, ngón 20 g, kẹp 4 N:

1. $f_t=\frac{0.05\cdot9.81}2=0.2453$ N.
2. $\hat A=\frac1{0.05}+\frac1{0.02}=70$ kg⁻¹.
3. Lún quá 1 mm nên $d=0.95$: $R_n=\frac{0.05}{0.95}\cdot70=3.684$.
4. $b=\frac2{0.95\cdot0.02}=105.3$ s⁻¹.
5. $v=\frac{0.2453\cdot3.684}{105.3}=8.584$ mm/s. MuJoCo: **8.584 mm/s**.

**b) Các cách chữa**, đo trên cùng tay kẹp:

| Cấu hình | Trôi (mm/s) |
|---|---|
| mặc định (`pyramidal`) | 17.2 |
| `pyramidal`, `solref` 0.004 | 6.5 |
| `elliptic` | 8.58 |
| `elliptic`, `impratio` 10 | 0.858 |
| `elliptic`, `impratio` 10, `solref` 0.004 | 0.298 |
| `elliptic`, `impratio` 100, `solref` 0.004 | 0.030 |
| `elliptic`, `noslip` 3 | dưới 0.07, thời gian mỗi bước thêm khoảng 40 % |

Giảm $\tau$ 5 lần chỉ bớt trôi 2.9 lần, vì tiếp xúc cứng hơn lún ít hơn, $d$ tụt từ 0.95 về 0.916 và $R_n$ tăng.

**c) Kẹp lệch tâm 8 mm**, `elliptic`, `impratio` 10:

| | Trôi (mm/s) | Xoay (°/s) |
|---|---|---|
| `condim` 3 | 6.1 | vật lật và đung đưa |
| `condim` 4 | 2.8 | 15.0 |
| `condim` 4, `noslip` 3 | dưới 0.06 | 0.2 |

Mô-men trọng lực $0.05\cdot9.81\cdot0.008=3.9\cdot10^{-3}$ N·m, sức xoắn tối đa $2\cdot0.005\cdot4=0.04$ N·m, dư 10 lần mà vẫn xoay 15°/s. MuJoCo chia độ xốp cho $(\mu_j/\mu_s)^2$: hàng xoắn có $\mu_t=0.005$ nên xốp hơn hàng trượt rất nhiều. Đây là chỗ `noslip` đáng tiền nhất.

### 02.6.5. Bẫy hay gặp

- **Tăng `friction` lên 5 để vật khỏi rơi**: công thức không có $\mu$. Chỉ có tác dụng khi lực thật sự nằm ngoài nón.
- **`impratio` 100 với `pyramidal`**: tài liệu MuJoCo khuyên tránh. Đổi sang `elliptic` trước.
- **`noslip` cho cả cảnh lớn**: nó giải trên mọi tiếp xúc. Chỉ bật cho cảnh gắp, hoặc dùng `weld` để dính vật khi bài toán không nghiên cứu ma sát.
- **`mj_inverse` để kiểm mô-men khi đang bật `noslip`**: kết quả không khớp với `qfrc_actuator`, và đó không phải lỗi của bạn.

### 02.6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Giữ vật trong 5 s khi tay di chuyển, cho phép trôi 1 mm. Cấu hình `elliptic`, `solref` 0.02 cần `impratio` bao nhiêu?</summary>

Cho phép 0.2 mm/s. $8.58/0.2=43$. Hoặc hạ `solref` còn 0.004 và `impratio` 15: $0.298\cdot10/15=0.2$ mm/s.
</details>

<details markdown="1">
<summary markdown="span">Vật thật có trôi kiểu này không?</summary>

Cao su có trườn (creep), nhưng nhỏ hơn nhiều bậc và phụ thuộc tải khác hẳn. Trôi trong MuJoCo là sản phẩm của mô hình mềm. Đừng khớp tham số để nó giống trườn thật.
</details>

## 02.7. Bánh xe: 4WD skid-steer, Mecanum và băng tải {#wheels}

### 02.7.1. Tại sao cần

Bánh xe là bài kiểm tra khó nhất của mô hình tiếp xúc: vừa lăn vừa trượt, tải chia trên 4 điểm cứng. Xe 4WD mặc định trong MuJoCo quay chậm hơn lý thuyết 27 % vì **nảy**. Bánh Mecanum làm theo cách hay gặp trên mạng thì **không chạy được chút nào**.

### 02.7.2. Hình dung

- Xe 4 bánh cứng trên sàn cứng là **cái bàn 4 chân kê không đều**: lúc nào cũng có một chân hở, và nó gõ lộc cộc. Lốp mềm là miếng nỉ dán dưới chân bàn.
- Bánh Mecanum là giày trượt đặt chéo 45°: dọc theo trục con lăn thì bám, vuông góc với nó thì trôi.

```mermaid
flowchart TB
    W{"Loại bánh"} -->|"thường, 4WD"| T["cylinder hoặc ellipsoid<br/>+ tiếp xúc mềm như lốp"]
    W -->|"Mecanum, cần đúng rung"| R["đủ con lăn<br/>8–16 mỗi bánh"]
    W -->|"Mecanum, cần nhanh"| S["con lăn ảo:<br/>capsule nghiêng 45° + surfacevel"]
    W -->|"băng tải"| B["surfacevel hằng số"]
```

### 02.7.3. Giải phẫu

**a) Skid-steer.** Lý thuyết ở [mục 02.8](../book/02_kinematics_dynamics.md#bases): hệ số $\chi=1+(B/L)^2$, với $B$ khoảng cách trục, $L$ bề rộng vệt bánh. Nó giả định cả 4 bánh **luôn** chạm đất. Đo thêm một chỉ số sức khỏe: số bánh trung bình đang chạm sàn.

**b) Tiếp tuyến của tiếp xúc nằm ở đâu?** `contact.frame` có hàng đầu là pháp tuyến, hai hàng sau là hai tiếp tuyến. Đọc nó ra ở nhiều góc hướng:

| Geom trên sàn | Tiếp tuyến thứ nhất |
|---|---|
| `sphere`, `ellipsoid`, `cylinder` | **trục $y$ của thế giới**, không đổi khi vật xoay |
| `capsule` | dọc theo trục capsule, **xoay theo vật** |

Ma sát dị hướng `<pair friction="μ1 μ2 …">` áp $\mu_1$ lên tiếp tuyến thứ nhất. Đặt nó lên bánh hình cầu là đặt hướng bám theo thế giới, không theo bánh.

**c) Con lăn ảo.** Đặt một capsule rất ngắn **gắn vào khung xe** tại chỗ bánh chạm đất, trục capsule trùng trục con lăn. Ma sát dị hướng: $\mu$ dọc trục, gần 0 ngang trục. Bề mặt capsule được cho "chạy" bằng `geom_surfacevel`, đúng bằng vận tốc của vành bánh so với khung xe:

$$
\boldsymbol\sigma_i=(-\dot\phi_iR_w,\ 0,\ 0)^\top\quad\text{trong frame khung xe}
$$

với $\dot\phi_i$ (rad/s) là tốc độ bánh, $R_w$ (m) bán kính. Phản lực trả lại động cơ: $\tau_i=-R_w\,\mathbf f_i\cdot\hat{\mathbf x}$. Mỗi bước mô phỏng cập nhật 4 vector này.

**d) Đủ con lăn.** Mỗi bánh có $n$ ellipsoid quay tự do quanh trục nghiêng $\pm45°$. Con lăn phải có `contype="0" conaffinity="1"`: chúng là anh em cùng cha, **không** được lọc va chạm tự động như cha–con, nên sẽ kẹt vào nhau.

**e) Băng tải.** `surfacevel="0.3 0 0 0 0 0"` trên geom mặt băng. Kiện được ma sát kéo theo, mất $t=\frac v{\mu g}$ để bắt kịp.

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:skid"
```

```python title="docs/scripts/mujoco_contact_lab.py"
--8<-- "docs/scripts/mujoco_contact_lab.py:mecanum"
```

### 02.7.4. Ví dụ số

**a) Xe 4WD 8 kg quay tại chỗ**, $B=0.30$, $L=0.40$ m, lý thuyết $\chi=1.5625$:

| Bánh | Tiếp xúc | `armature` | $\chi$ đo | Số bánh chạm sàn |
|---|---|---|---|---|
| `sphere` | mặc định | $10^{-3}$ | **2.15** | 2.67 |
| `sphere` | mặc định | $10^{-2}$ | 1.74 | 2.50 |
| `cylinder` | mặc định | $10^{-3}$ | 2.66 | 2.87 |
| `sphere` | mềm như lốp | $10^{-3}$ | 1.575 | 4.00 |
| `cylinder` | mềm như lốp | $10^{-3}$ | 1.578 | 4.00 |

"Mềm như lốp" là `solref="0.04 1" solimp="0.5 0.95 0.002"`. Nó lún hơn 1 mm, cỡ lốp cao su nhỏ, và nhờ vậy cả 4 bánh cùng chạm. Phần lệch còn lại (0.8 %) do bán kính lăn nhỏ đi vì lún.

**b) Bánh Mecanum**, xe 8 kg, lệnh 0.3 m/s hoặc 1 rad/s, tốc độ bánh tính theo [mục 02.8](../book/02_kinematics_dynamics.md#bases):

| Cách làm | Đi thẳng | Đi ngang | Quay | Rung dọc | Mỗi bước |
|---|---|---|---|---|---|
| 10 con lăn mỗi bánh | 0.296 | 0.291 | 0.979 | 0.32 mm | khoảng 80 µs |
| hình cầu + `pair` dị hướng | **0.015** | **0.000** | **0.000** | – | khoảng 20 µs |
| con lăn ảo (capsule + `surfacevel`) | 0.300 | 0.300 | 1.000 | 0.02 mm | khoảng 135 µs, phần lớn là vòng lặp Python |

Dòng giữa hỏng đúng như phần b của mục trước dự đoán: hướng bám nằm theo trục $y$ thế giới, không phải 45° theo bánh.

**c) Số con lăn**, đi ngang 0.3 m/s:

| Con lăn mỗi bánh | 6 | 8 | 10 | 12 | 16 |
|---|---|---|---|---|---|
| tốc độ đạt được (m/s) | 0.279 | 0.287 | 0.291 | 0.293 | 0.295 |
| rung dọc (mm) | 1.02 | 0.54 | 0.32 | 0.20 | 0.09 |

Rung này **có thật** trên bánh Mecanum, và là thứ làm nhiễu IMU và camera. Muốn nghiên cứu nó thì phải có đủ con lăn. Muốn nghiên cứu Nav2 thì dùng con lăn ảo.

**d) Băng tải** 0.3 m/s, $\mu=0.5$: lý thuyết đạt 95 % sau $\frac{0.95\cdot0.3}{0.5\cdot9.81}=58$ ms, mô phỏng 65 ms (thêm thời gian kiện lún ổn định).

Repo B kéo kiện bằng cách ghi thẳng vận tốc vào kiện, với lý do "MuJoCo không có băng tải sẵn" (`_references/sorting-robot-sim/sim/conveyor.py:3`). Điều đó đúng với bản tối thiểu `mujoco>=3.2` mà repo khai báo (`_references/sorting-robot-sim/requirements.txt`). Từ 3.11 đã có `surfacevel`: kiện kẹt vào gờ sẽ trượt trên băng thay vì bị ép chạy. `[Đề xuất mới - chưa có trong repo gốc]`

### 02.7.5. Bẫy hay gặp

- **Bánh `cylinder` quét ngang** có hai điểm chạm ở hai mép, tạo mô-men cản xoay thêm mà bánh lốp bo tròn không có. `ellipsoid` cho một điểm chạm và không bị kẹt mép.
- **Bỏ quên `armature` bánh**: vòng tốc độ cứng trên bánh nhẹ dao động dính–trượt, xe rung.
- **Đo $\chi$ trong mô phỏng cứng rồi đem hiệu chỉnh odometry thật**: bạn đang hiệu chỉnh theo độ nảy của mô phỏng.
- **`flg_surfacevel`** được tính lúc biên dịch. Đặt vận tốc lúc chạy mà lúc biên dịch mọi `surfacevel` bằng 0 thì phải tự bật `model.flg_surfacevel = 1`, như trong code.
- **Bánh xe xuyên sàn trong Gazebo rồi chép tham số sang**: `mu1`, `mu2`, `slip1`, `slip2`, `kp`, `kd` của ODE không có phép đổi 1–1 sang `solref`, `solimp`.

### 02.7.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Repo A có 2 bánh chủ động và một bi đỡ. Có bị nảy như xe 4 bánh không?</summary>

Không. Ba điểm chạm luôn xác định một mặt phẳng, nên cả ba cùng chạm dù tiếp xúc cứng. Bệnh "bàn 4 chân" chỉ có từ 4 điểm trở lên. AGV repo B có 2 bánh và 2 bi đỡ, tức 4 điểm, nên vẫn cần kiểm tra.
</details>

<details markdown="1">
<summary markdown="span">Vì sao con lăn ảo dùng capsule mà không dùng một hộp nhỏ nghiêng 45°?</summary>

Vì chỉ `capsule` có tiếp tuyến chạy theo trục của nó. Với hộp phải đọc `contact.frame` để kiểm tra, và hộp còn cho tới 4 điểm chạm.
</details>

## 02.8. Cấu hình khởi điểm cho ba robot {#presets}

| | Repo A, xe 2 bánh | Repo B, AGV và kho | Repo C, tay kẹp |
|---|---|---|---|
| `integrator` | `implicitfast` | `implicitfast` (đã có) | `implicitfast`, `discrete` nếu `kp` cao |
| `timestep` | 0.002 | 0.002, nhanh 0.004 | 0.001–0.002 |
| `cone`, `impratio` | `elliptic`, 10 | `elliptic`, 10 | `elliptic`, 10–100 |
| Bánh, bi đỡ | lốp mềm, bi `condim=1` | như A | – |
| Khay, ngón | – | `priority=1` cho `tray` | `condim=4`, `solref` 0.004 |
| `noslip_iterations` | 0 | 0 | 3 khi gắp |

Đây là điểm bắt đầu, không phải đáp án. Con số cuối cùng phải đến từ phép đo, xem [trang 04](04_sim_to_real_sysid.md).

## Nguồn

- MuJoCo 4.2.0, tài liệu [Computation](https://mujoco.readthedocs.io/en/stable/computation/index.html) và [Modeling](https://mujoco.readthedocs.io/en/stable/modeling.html) (mục *Solver parameters*, *Preventing slip*, *Model tuning*), đọc từ mã nguồn tại tag `4.2.0`.
- E. Todorov. *Convex and analytically-invertible dynamics with contacts and constraints: Theory and implementation in MuJoCo*. ICRA 2014.
- [Gazebo Sim: Physics engines](https://gazebosim.org/api/sim/7/physics.html): DART là engine mặc định. [Gazebo Classic](https://classic.gazebosim.org/blog/four_physics): ODE là mặc định.
- [DART README](https://github.com/dartsim/dart): tọa độ suy rộng, thuật toán Featherstone.
- [PhysX 5: Articulations](https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/Articulations.html): tọa độ rút gọn, không có sai số khớp.
- J. Baumgarte. *Stabilization of constraints and integrals of motion in dynamical systems*. 1972.
- File MJCF, code và báo cáo của repo B, đường dẫn ghi tại chỗ.
