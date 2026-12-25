# MuJoCo 01. Mô hình MJCF và chuyển đổi URDF

!!! abstract "Bước 14/22 · Tầng 4: Mô phỏng"
    - **Cần có trước**: URDF ([mục 01.7](../book/01_architecture_dds_tf2.md#urdf)), ma trận khối lượng ([mục 02.7](../book/02_kinematics_dynamics.md#dynamics)). Nên xong khóa Udemy về [TF và URDF](../roadmap.md#udemy).
    - **Học xong làm được**: chuyển URDF của repo A và C sang MJCF mà quán tính vẫn đúng.
    - **Nối sang bước sau**: robot đã đúng **hình**. Bước 15 làm cho nó chạm đất đúng.

Một mô phỏng sai thường không sai ở bộ giải, mà ở file mô hình: một link nặng 33 g mang quán tính của khối hộp 13 cm, một cái khay bị bọc kín bằng bao lồi, một robot di động quên khớp tự do nên bị hàn chặt vào thế giới. Trang này đi từ con số 0 đến một file MJCF đúng cho ba robot trong `_references/`.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: mọi con số trong ví dụ lấy từ [`mujoco_urdf2mjcf.py`](../scripts/mujoco_urdf2mjcf.py), 18 test, trên MuJoCo 3.17.0 và 4.2.0. Test chuyển đổi URDF **thật** của repo A và C (qua `xacro`) và nạp MJCF thật của repo B.
    - **Chỉ đọc**: tài liệu MuJoCo 4.2.0, công cụ `make_mjcf_from_robot_description.py` của `mujoco_ros2_control`.
    - **Giả định**: các giá trị `armature`, `damping`, `frictionloss`, `kp` của servo trong ví dụ. Cách đo chúng ở [trang 04](04_sim_to_real_sysid.md).
    - **Chưa làm**: so với robot thật.

```bash
pip install mujoco numpy          # thêm coacd nếu muốn chạy ví dụ tách mesh
python3 docs/scripts/mujoco_urdf2mjcf.py          # khoảng 3 giây; từng mục: raw audit convert spaces coast mimic loop hull actuators sensors
python3 -m pytest -q docs/scripts/test_mujoco_urdf2mjcf.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Trang này thêm gì |
|---|---|---|
| [Kiến trúc, mục 01.5](../book/01_architecture_dds_tf2.md#geometry) | $SE(3)$, quaternion, RPY | Thứ tự `w x y z` của MJCF, camera nhìn theo $-z$ |
| [Tay máy, mục 02.1](../book/02_kinematics_dynamics.md#fk) | Động học thuận từ URDF của repo C | Dùng nó để kiểm tra file đã chuyển đổi |
| [Tay máy, mục 02.7](../book/02_kinematics_dynamics.md#dynamics) | Ma trận khối lượng $\mathbf M(\mathbf q)$, RNEA | `armature` làm gì với $\mathbf M$ |
| [PID, mục 2.2](../book/02_wheel_speed_pid.md#identify) | Mô hình động cơ và hộp số | Ánh xạ sang `<actuator>` |

**Ký hiệu chung**: $\mathbf q$ là vị trí khớp (rad hoặc m), $\mathbf v$ là vận tốc suy rộng (rad/s hoặc m/s), $m$ khối lượng (kg), $\mathbf I$ tensor quán tính tại trọng tâm (kg·m²), $\tau$ mô-men (N·m). Frame thế giới $w$ có trục $z$ hướng lên.

## 01.1. `mjModel`, `mjData` và cây động học {#model-data}

### 01.1.1. Tại sao cần

Trong Gazebo, robot là một đống đối tượng C++ có trạng thái bên trong. MuJoCo chỉ có **hai khối dữ liệu phẳng**: `mjModel` không đổi khi chạy, `mjData` chứa mọi thứ thay đổi. Hiểu ranh giới này là hiểu cách chạy 1000 bản mô phỏng song song (một model, 1000 data), cách tua lại thời gian (chép lại vài mảng), và vì sao sửa khối lượng giữa chừng phải cẩn thận.

### 01.1.2. Hình dung

`mjModel` là **bản vẽ** ngôi nhà, `mjData` là **ảnh chụp** căn nhà lúc 14 giờ 05. MJCF là bản phác thảo bằng chữ, trình biên dịch vẽ nó thành bản vẽ kỹ thuật.

```mermaid
flowchart LR
    U["URDF<br/>(xacro)"] --> S
    X["MJCF<br/>(XML)"] --> S["mjSpec<br/>sửa được bằng code"]
    S -->|"compile()"| M["mjModel<br/>hằng số: khối lượng,<br/>kích thước, giới hạn"]
    M -->|"MjData(model)"| D["mjData<br/>qpos, qvel, act, time,<br/>lực, tiếp xúc, cảm biến"]
    D -->|"mj_step(model, data)"| D
    C["ctrl"] --> D
```

### 01.1.3. Giải phẫu

| Mảng | Nằm ở | Cỡ | Ý nghĩa, đơn vị |
|---|---|---|---|
| `qpos` | data | `nq` | $\mathbf q$: rad (hinge), m (slide), 7 số cho freejoint |
| `qvel`, `qacc` | data | `nv` | $\mathbf v$, $\dot{\mathbf v}$: rad/s, m/s và rad/s², m/s² |
| `act` | data | `na` | trạng thái bên trong của actuator (ví dụ lực đang tăng dần) |
| `ctrl` | data | `nu` | lệnh điều khiển, đơn vị tùy loại actuator |
| `body_mass`, `body_inertia` | model | `nbody`, `nbody × 3` | kg, kg·m² trong frame quán tính chính |
| `xpos`, `xquat` | data | `nbody × 3`, `× 4` | pose của body trong frame thế giới, **tính lại** từ `qpos` |

**Vì sao `nq` khác `nv`.** Vật bay tự do có 6 bậc tự do, nhưng hướng của nó lưu bằng quaternion đơn vị 4 số. Vậy `freejoint` góp 7 số vào `qpos` và 6 số vào `qvel`. Không thể viết $\mathbf q+h\mathbf v$: hai vector khác cỡ, và cộng thẳng vào quaternion làm nó hết là đơn vị. Bước tích phân đúng của phần quay là nhân quaternion:

$$
\mathbf q_\text{quat}(t+h)=\mathbf q_\text{quat}(t)\otimes\begin{bmatrix}\cos\frac{\lVert\boldsymbol\omega\rVert h}2\\ \frac{\boldsymbol\omega}{\lVert\boldsymbol\omega\rVert}\sin\frac{\lVert\boldsymbol\omega\rVert h}2\end{bmatrix}
$$

với $\boldsymbol\omega$ (rad/s) là ba số cuối của `qvel` ở freejoint, viết trong **frame của vật**. Ba số đầu là vận tốc của gốc vật viết trong **frame thế giới**. Hàm làm đúng việc này là `mj_integratePos`, hàm ngược là `mj_differentiatePos`.

**Địa chỉ của khớp.** Khớp thứ $j$ bắt đầu ở `qpos[jnt_qposadr[j]]` và `qvel[jnt_dofadr[j]]`. Hai số này lệch nhau ngay khi có một freejoint đứng trước.

**Cây động học.** Mỗi body có đúng một cha. Body không có khớp là body hàn chặt vào cha. Vòng kín (như xi lanh nâng khay của repo B) không biểu diễn được bằng cây, phải cắt ở một chỗ rồi nối lại bằng ràng buộc, xem [mục 01.7](#loops).

**Đơn vị.** MuJoCo không có đơn vị, nhưng mọi giá trị mặc định (trọng lực 9.81, khối lượng riêng 1000) giả định SI: m, kg, s, N, rad. Ngoại lệ duy nhất là góc **trong file MJCF**, mặc định là độ.

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:spaces"
```

### 01.1.4. Ví dụ số

**a) Cộng thẳng vào quaternion.** Vật quay quanh trục $x$ của nó, $\omega=2$ rad/s, bước $h=0.5$ s, tức quay 1 rad:

1. `mj_integratePos`: $(\cos0.5,\ \sin0.5,\ 0,\ 0)=(0.8776,\ 0.4794,\ 0,\ 0)$, độ dài 1.
2. Cộng như vector: $(1,\ 0+0.5\cdot2,\ 0,\ 0)=(1,1,0,0)$, độ dài $\sqrt2$. Chuẩn hóa lại thì thành góc quay 90° thay vì 57.3°.

**b) Kích thước trạng thái của AGV repo B** (`_references/sorting-robot-sim/models/robot/robot.xml:12,54,59,66,81,89`):

| Khớp | Loại | Số trong `qpos` | `jnt_qposadr` | `jnt_dofadr` |
|---|---|---|---|---|
| `root` | free | 7 | 0 | 0 |
| `wheel_l`, `wheel_r` | hinge | 1 + 1 | 7, 8 | 6, 7 |
| `tilt`, `cyl_base` | hinge | 1 + 1 | 9, 10 | 8, 9 |
| `cyl` | slide | 1 | 11 | 10 |

Tổng: `nq = 12`, `nv = 11`, `na = 1` (áp suất trong xi lanh), khối lượng 35.55 kg. Đọc góc bánh trái bằng `qpos[6]` sẽ ra thành phần $z$ của quaternion thân xe.

### 01.1.5. Bẫy hay gặp

- **Đọc `xpos` sau khi ghi `qpos`**: `xpos` vẫn là giá trị cũ. Phải gọi `mj_forward` (hoặc `mj_kinematics`) trước.
- **`data.xpos[i]` là view, không phải bản sao.** Lưu lịch sử thì phải `.copy()`, nếu không mọi phần tử đều bằng giá trị cuối cùng.
- **Quaternion là `w x y z`**, còn `geometry_msgs` là `x y z w`. Repo B đổi thứ tự đúng chỗ ở `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:150`.
- **Sửa `model.body_mass` lúc chạy** không cập nhật các hằng số suy ra từ nó (`dof_M0`, `body_subtreemass`…). Phải gọi `mj_setConst(model, data)`, xem [trang 04](04_sim_to_real_sysid.md#randomization).

### 01.1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Hai luồng cùng gọi `mj_step` với một `model` chung và hai `data` riêng. Có an toàn không?</summary>

Có, vì `mj_step` chỉ đọc `model`. Đây là cách chạy song song chuẩn. Nó hết an toàn khi một luồng sửa `model` (ví dụ đổi khối lượng để randomize): lúc đó mỗi luồng cần bản `model` riêng.
</details>

<details markdown="1">
<summary markdown="span">Muốn lưu lại một thời điểm để tua về, cần lưu những gì?</summary>

`time`, `qpos`, `qvel`, `act`, thêm `history` nếu có bộ đệm trễ, và `qacc_warmstart` nếu cần tái lập **đúng từng bit**. Phần còn lại tính lại được. `mj_getState` với cờ `mjSTATE_INTEGRATION` gom đủ các mảng đó.
</details>

## 01.2. Khung của file MJCF: `compiler`, `option`, `default` {#skeleton}

### 01.2.1. Tại sao cần

Ba thẻ này không vẽ ra vật thể nào nhưng quyết định cách **đọc** toàn bộ phần còn lại. Hai dòng sai ở đây đủ làm mọi góc lệch 57 lần hoặc mọi lớp vỏ trang trí biến thành vật va chạm.

### 01.2.2. Hình dung

`compiler` là quy ước đọc bản vẽ (độ hay radian, mesh ở đâu). `option` là các núm của bộ giải. `default` là style trong CSS: đặt một lần, mọi phần tử con thừa hưởng, phần tử nào cần khác thì ghi đè.

```mermaid
flowchart TB
    M["mujoco"] --> C["compiler<br/>angle, meshdir, eulerseq"]
    M --> O["option<br/>timestep, integrator, cone"]
    M --> D["default<br/>lớp: visual, collision, wheel"]
    M --> A["asset<br/>mesh, texture, material"]
    M --> W["worldbody<br/>cây body"]
    M --> R["contact, equality, tendon"]
    M --> K["actuator, sensor, keyframe"]
    D -. "class=…" .-> W
    A -. "mesh=…" .-> W
    W -. "joint=…, site=…" .-> K
    W -. "body1=…, body2=…" .-> R
```

### 01.2.3. Giải phẫu

**`<compiler>`**, chỉ có tác dụng lúc biên dịch:

| Thuộc tính | Mặc định | Khi nào đổi |
|---|---|---|
| `angle` | `degree` trong MJCF. URDF luôn là radian | Đặt `radian` để khỏi phải nhớ |
| `eulerseq` | `xyz` (quay nối tiếp quanh trục **mới**) | RPY của URDF tương ứng `XYZ` (trục cố định) |
| `autolimits` | `true`: có `range` thì tự bật giới hạn | Giữ nguyên |
| `meshdir`, `strippath` | thư mục của file, `false` | Mesh nằm chỗ khác, xem [mục 01.8](#urdf) |
| `inertiafromgeom` | `auto`: có `<inertial>` thì dùng, không thì suy từ geom | `true` để bỏ quán tính sai của URDF |
| `inertiagrouprange` | `0 5` | Chỉ suy quán tính từ geom va chạm |
| `fusestatic` | `false` trong MJCF, `true` với URDF | `false` khi cần giữ frame `tool0`, `camera_link` |
| `discardvisual` | `false` trong MJCF, `true` với URDF | `false` khi cần ảnh camera |
| `boundmass`, `boundinertia`, `balanceinertia` | 0, 0, `false` | Vá URDF hỏng, xem [mục 01.8](#urdf) |

**`<option>`**, đổi được cả lúc chạy qua `model.opt`:

```xml
<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
```

Ý nghĩa và cách chọn từng số ở [trang 02](02_physics_contacts_solvers.md). Mặc định của MuJoCo (`Euler`, `pyramidal`) được giữ vì tương thích ngược, chính tài liệu khuyên mô hình mới nên đổi.

**`<default>`** lồng nhau thành cây lớp. Giá trị cuối cùng của một thuộc tính tìm theo thứ tự: ghi trực tiếp trên phần tử, rồi `class` của phần tử, rồi `childclass` của body gần nhất, rồi lớp cha, rồi mặc định của MuJoCo. Repo B có đúng một lớp như vậy (`_references/sorting-robot-sim/models/robot/robot.xml:4-8`):

```xml
<default class="visual">
  <geom contype="0" conaffinity="0" group="1" density="0"/>
</default>
```

Bốn thuộc tính, bốn việc: hai số đầu tắt va chạm, `group="1"` để bật tắt lớp vỏ trong viewer, `density="0"` để lớp vỏ **không góp khối lượng**. Thiếu số cuối, mỗi tấm trang trí thành một khối đặc 1000 kg/m³.

### 01.2.4. Ví dụ số

**a) Độ và radian.** Khớp `joint1` của repo C giới hạn ±1.45 rad. Chép số đó vào một file MJCF không ghi `angle`: MuJoCo hiểu là ±1.45°, tức ±0.0253 rad, hẹp hơn 57.3 lần. Cánh tay đứng yên và không có báo lỗi nào.

**b) Lớp vỏ có khối lượng.** Tấm nắp trang trí của AGV có nửa cạnh $0.23\times0.20\times0.004$ m (`_references/sorting-robot-sim/models/robot/robot.xml:14`). Thể tích $8\cdot0.23\cdot0.20\cdot0.004=1.47\cdot10^{-3}$ m³, với khối lượng riêng mặc định thành 1.47 kg ma. Cả lớp vỏ có hơn 30 geom như vậy.

### 01.2.5. Bẫy hay gặp

- **Kích thước là nửa cạnh.** `size` của `box` là nửa cạnh, `cylinder` và `capsule` là bán kính rồi **nửa** chiều dài. URDF ghi cả cạnh và cả chiều dài.
- **`capsule` dài hơn `cylinder`** cùng số: hai chỏm cầu cộng thêm $2r$.
- **`class` khác `childclass`**: `class` cho chính phần tử, `childclass` trên body cho mọi thứ bên trong.
- **`option` trong file được `include` hoặc `attach`** có thể bị file cha bỏ qua. In `model.opt` ra kiểm tra thay vì tin vào XML.

### 01.2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Lớp `visual` đặt `density="0"`, nhưng ống xi lanh của repo B ghi `mass="0.5" density="1000"` trên chính geom đó. Khối lượng là bao nhiêu?</summary>

0.5 kg. `mass` luôn thắng `density`. Ghi trực tiếp trên phần tử thắng lớp mặc định, nên body `cyl_barrel` có khối lượng dù mọi geom của nó thuộc lớp `visual` (`_references/sorting-robot-sim/models/robot/robot.xml:82`).
</details>

<details markdown="1">
<summary markdown="span">Vì sao không đặt luôn `contype="0"` cho lớp gốc rồi bật ở từng geom va chạm?</summary>

Làm vậy cũng được và nhiều mô hình lớn làm thế. Đổi lại, quên bật ở một geom thì vật rơi xuyên sàn, dễ thấy. Cách ngược lại quên tắt thì vỏ trang trí va chạm ngầm, khó thấy hơn nhiều.
</details>

## 01.3. `worldbody`: `body`, `joint`, `geom`, `site`, `camera` {#worldbody}

### 01.3.1. Tại sao cần

URDF có link và joint ngang hàng nhau, nối bằng tên. MJCF lồng body trong body: vị trí của một body luôn viết trong frame của cha. Năm phần tử dưới đây đủ mô tả 90 % một robot, và mỗi phần tử có một thuộc tính mà URDF không có chỗ ghi.

### 01.3.2. Hình dung

Body là cái **xương** (chỉ có khối lượng và frame), geom là **thịt** (hình dạng, va chạm), joint là **bản lề gắn trên xương con** cho phép nó cử động so với xương cha, site là **chấm mực** đánh dấu một chỗ, camera là con mắt.

```mermaid
flowchart TB
    W["world"] --> A["body agv<br/>freejoint"]
    A --> G1["geom chassis (va chạm)"]
    A --> G2["geom vỏ (class visual)"]
    A --> S1["site imu"]
    A --> C1["camera qr_cam"]
    A --> B1["body wheel_l<br/>joint hinge, trục y"]
    A --> B3["body tray<br/>joint tilt"]
    B1 --> G3["geom cylinder"]
```

### 01.3.3. Giải phẫu

**`joint`** nằm **bên trong body con**. Không có khớp là hàn cứng. Bốn loại: `hinge` (1 số), `slide` (1 số), `ball` (quaternion), `free` (chỉ ở con trực tiếp của world, viết tắt `<freejoint/>`). Phương trình của một khớp quay đơn:

$$
(I+I_a)\,\dot v=\tau_\text{act}-b\,v-\underbrace{f\operatorname{sign}(v)}_{\lvert\cdot\rvert\le f}-k\,(q-q_\text{ref})+\tau_\text{ext}
$$

| Ký hiệu | Thuộc tính MJCF | Đơn vị (hinge) | Bản chất |
|---|---|---|---|
| $I_a$ | `armature` | kg·m² | quán tính rotor nhìn từ trục ra: $J_r N^2$ với hộp số tỉ số $N$ |
| $b$ | `damping` | N·m·s/rad | nhớt, tỉ lệ vận tốc |
| $f$ | `frictionloss` | N·m | ma sát khô, độ lớn không đổi, giữ được khớp đứng yên |
| $k$, $q_\text{ref}$ | `stiffness`, `springref` | N·m/rad, rad | lò xo |

$I_a$ được **cộng thẳng vào đường chéo** của $\mathbf M$, đó là lý do nó giúp mô phỏng ổn định. URDF chỉ có `<dynamics damping friction>`, ứng với $b$ và $f$, và **không có chỗ nào ghi $I_a$**.

**`geom`**: `type` là `plane`, `sphere`, `capsule`, `ellipsoid`, `cylinder`, `box`, `mesh`, `hfield`, `sdf`. Va chạm chỉ xét khi hai geom hợp nhau: `(contype1 & conaffinity2) || (contype2 & conaffinity1)` khác 0. Các thuộc tính tiếp xúc ở [trang 02](02_physics_contacts_solvers.md#contact).

**`site`**: điểm không khối lượng, không va chạm. Mọi cảm biến lực, IMU, rangefinder gắn vào site. Link rỗng kiểu `tool0` của URDF nên thành site.

**`camera`** nhìn theo $-z$, trục $y$ hướng lên, trục $x$ sang phải. Frame quang học của ROS (REP 103) nhìn theo $+z$, trục $y$ hướng xuống. Hai frame lệch nhau nửa vòng quanh $x$:

$$
\mathbf R_{w,\text{optical}}=\mathbf R_{w,\text{mj}}\operatorname{diag}(1,-1,-1)
$$

`fovy` là góc nhìn **dọc**, tính từ ma trận nội tham: $\text{fovy}=2\arctan\dfrac{H}{2f_y}$, với $H$ là chiều cao ảnh (px), $f_y$ là tiêu cự (px).

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:coast"
```

### 01.3.4. Ví dụ số

**a) Ba kiểu cản, một cú búng.** Đĩa $I=10^{-3}$ kg·m², búng cho quay 10 rad/s rồi thả:

| Khớp | Lời giải tay | 0.05 s | 0.10 s | 0.20 s |
|---|---|---|---|---|
| không cản | $v=10$ | 10.00 | 10.00 | 10.00 |
| `damping` 0.01 | $10e^{-t\,b/I}=10e^{-10t}$ | 6.07 | 3.69 | 1.36 |
| `frictionloss` 0.05 | $10-\frac fI t=10-50t$ | 7.50 | 5.00 | 0.19 |
| `damping` 0.01, `armature` $10^{-3}$ | $10e^{-5t}$ | 7.79 | 6.07 | 3.68 |

Nhớt giảm theo hàm mũ và không bao giờ dừng hẳn. Ma sát khô giảm theo đường thẳng rồi **dừng**. Hình dạng đường cong lúc thả trôi là cách phân biệt hai loại trên robot thật, dùng ở [trang 04](04_sim_to_real_sysid.md#joint-id). Lời giải tay cho 0 ở 0.20 s, mô phỏng còn 0.19 vì ma sát khô của MuJoCo là ràng buộc mềm.

**b) `armature` của một servo.** Rotor $J_r=5\cdot10^{-8}$ kg·m², hộp số 1:200: $I_a=5\cdot10^{-8}\cdot200^2=2\cdot10^{-3}$ kg·m². Khâu `link3` của repo C chỉ có quán tính cỡ $10^{-5}$. **Động cơ nặng hơn khâu nó quay 200 lần**, bỏ qua `armature` là mô phỏng một cánh tay khác.

**c) `fovy` của camera repo C.** Ảnh cao 480 px. Với $f=600$ px tạm trong file (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/wrist_camera.yaml:8`): $2\arctan\frac{240}{600}=43.6°$. Với $f\approx764$ px đo được (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:195`): $2\arctan\frac{240}{764}=34.9°$.

### 01.3.5. Bẫy hay gặp

- **`damping` của khớp giúp ổn định, `kv` của actuator cũng là cản** nhưng chỉ được tích phân ẩn với `implicitfast` trở lên. Đừng tính một lượng cản hai lần.
- **`frictionloss` của MuJoCo cùng độ lớn khi đứng và khi trượt**: không có hiện tượng stick-slip do ma sát tĩnh lớn hơn ma sát động.
- **`pos` của geom là tâm hình**, không phải đáy. Trụ URDF cũng vậy, nhưng `fromto` tiện hơn khi vẽ tay.
- **Quên `freejoint`** cho đế di động: xe dính vào thế giới, bánh quay tại chỗ, không có lỗi nào.

### 01.3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Khớp có `frictionloss="0.05"` N·m chịu mô-men trọng lực 0.04 N·m, không có động cơ. Nó có rơi không?</summary>

Về lý thuyết là không, vì $0.04<0.05$. Trong MuJoCo nó **trườn rất chậm**, vì ràng buộc mềm chỉ cản được vận tốc chứ không nhớ vị trí ban đầu. Cơ chế này giải thích ở [trang 02](02_physics_contacts_solvers.md#slip).
</details>

<details markdown="1">
<summary markdown="span">Vì sao nên để `tool0` là site thay vì một body rỗng?</summary>

Body thêm một nút vào cây, làm mỗi bước chậm hơn một chút, và body rỗng nằm cuối một khớp sẽ làm $\mathbf M$ suy biến. Site chỉ được tính vị trí, vẫn có `site_xpos`, `site_xmat` và Jacobian qua `mj_jacSite`.
</details>

## 01.4. `<actuator>`: `motor`, `position`, `velocity`, `general` {#actuators}

### 01.4.1. Tại sao cần

URDF chỉ ghi "effort tối đa 0.9". MuJoCo cần biết **lệnh biến thành lực thế nào**. Chọn sai loại thì servo vị trí hành xử như động cơ thả nổi, hoặc vòng PID của bạn bị chồng lên một vòng PD có sẵn.

### 01.4.2. Hình dung

Mọi actuator là một công thức bậc nhất duy nhất. `motor`, `position`, `velocity`, `cylinder` chỉ là các cách điền sẵn hệ số, như các nút preset trên lò vi sóng.

```mermaid
flowchart LR
    U["ctrl"] -->|"cắt theo ctrlrange"| Dy["động học<br/>(none, filter, integrator)"]
    Dy -->|"w"| G["p = gain·w + bias(l, l̇)"]
    G -->|"cắt theo forcerange"| P["actuator_force"]
    P -->|"nhân gear"| T["lực khớp<br/>qfrc_actuator"]
    J["qpos, qvel"] -->|"l = gear·q"| G
```

### 01.4.3. Giải phẫu

$$
p=g\,w+b_0+b_1\,l+b_2\,\dot l,\qquad l=\gamma q,\qquad \tau=\gamma\,p
$$

- $w$: lệnh `ctrl`, hoặc trạng thái `act` nếu actuator có động học.
- $l,\dot l$: chiều dài và vận tốc của bộ truyền, với khớp quay là $\gamma q$, $\gamma v$.
- $\gamma$: `gear` (không đơn vị). $p$: `actuator_force`. $\tau$: lực đưa vào khớp.

| Preset | $g$ | $b_1$ | $b_2$ | `ctrl` là |
|---|---|---|---|---|
| `motor` | 1 | 0 | 0 | lực hoặc mô-men trước hộp số |
| `position` | $k_p$ | $-k_p$ | $-k_v$ | góc đặt, $p=k_p(u-l)-k_v\dot l$ |
| `velocity` | $k_v$ | 0 | $-k_v$ | tốc độ đặt, $p=k_v(u-\dot l)$ |
| `cylinder` | diện tích | 0 | 0 | áp suất, qua bộ lọc bậc nhất `timeconst` |
| `general` | tự điền | tự điền | tự điền | tùy |

`dampratio="1"` để MuJoCo tự tính $k_v=2\zeta\sqrt{k_p\,m_\text{refl}}$ từ quán tính quy đổi ở tư thế gốc. Hai chỗ giới hạn lực: `forcerange` cắt $p$ **trước** `gear`, còn `actuatorfrcrange` của khớp cắt tổng $\tau$ **sau** `gear`. URDF `<limit effort>` được chuyển thành cái thứ hai.

Bản mới có thêm `intvelocity` (tích phân lệnh vận tốc thành góc đặt) và `dcmotor` (mô hình điện áp, sức phản điện động). Dùng `dcmotor` khi đã có $R$, $K_t$, $K_e$ từ [PID, mục 2.2](../book/02_wheel_speed_pid.md#identify).

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:actuator"
```

### 01.4.4. Ví dụ số

**a) Bốn loại, cùng trạng thái** $q=0.3$ rad, $v=0.5$ rad/s, $u=0.4$:

1. `motor gear=20`: $p=0.4$, lực khớp $20\cdot0.4=8$ N·m.
2. `position kp=10 kv=0.3`: $10(0.4-0.3)-0.3\cdot0.5=0.85$ N·m.
3. `velocity kv=0.3`: $0.3(0.4-0.5)=-0.03$ N·m.
4. `general gainprm=10 biasprm="0 -10 -0.3"`: 0.85 N·m, đúng bằng dòng 2.

**b) Servo võng bao nhiêu.** Tải 0.2 kg ở cách trục 0.15 m, giữ ngang: mô-men $0.2\cdot9.81\cdot0.15=0.294$ N·m. Cân bằng khi $k_p e=0.294\cos e$:

| $k_p$ (N·m/rad) | 2 | 10 | 50 |
|---|---|---|---|
| võng | 8.34° | 1.69° | 0.34° |

Servo thật MG996R cũng võng, vì bên trong nó là bộ điều khiển P. Đo độ võng dưới tải biết trước là cách rẻ nhất để ước lượng $k_p$.

**c) Xi lanh khí của repo B**: diện tích $4.9087\cdot10^{-4}$ m² (đường kính 25 mm), áp suất 600 kPa: lực $294.5$ N, đạt 63 % sau 0.08 s (`_references/sorting-robot-sim/models/robot/robot.xml:103`).

### 01.4.5. Bẫy hay gặp

- **`gear` nhân cả vị trí đặt.** Với `position` và `gear="20"`, $l=20q$: lệnh `ctrl=1` đưa khớp tới 0.05 rad. Muốn mô phỏng hộp số bằng `position` thì để `gear=1` và quy mọi thứ về trục ra.
- **Không đặt `forcerange`**: servo 0.18 N·m thành servo vô hạn, nâng được mọi thứ trong mô phỏng.
- **`velocity` không giữ được vị trí**: nó chỉ là cản có điểm đặt. AGV của repo B đứng trên dốc sẽ trôi chậm.
- **Vòng PID bên ngoài chồng lên `position`**: hai vòng P nối tiếp. Muốn tự điều khiển thì dùng `motor`.

### 01.4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Firmware repo C nhận góc và tự đi tới góc đó. Nên chọn actuator nào, và thiếu gì?</summary>

`position` với `forcerange` ±0.9 hoặc ±0.18 N·m. Còn thiếu giới hạn tốc độ của firmware (rate limit, `_references/esp32-eye-in-hand-arm-ros2-humble/firmware/esp32_arm_controller/include/config.h:34`): phải làm trong lớp gửi lệnh, vì `position` nhảy thẳng tới góc đặt với lực tối đa.
</details>

<details markdown="1">
<summary markdown="span">Bánh xe của repo B dùng `velocity kv="10" forcerange="-12 12"`. Sai số tốc độ bao nhiêu thì bão hòa lực?</summary>

$12/10=1.2$ rad/s, tức 0.102 m/s ở vành bánh bán kính 0.085 m. Lệch hơn mức đó thì bánh chạy ở mô-men tối đa 12 N·m, không còn là vòng tốc độ tuyến tính.
</details>

## 01.5. `<sensor>`: con số cảm biến trả về là gì {#sensors}

### 01.5.1. Tại sao cần

Cảm biến MuJoCo là **sự thật** tính từ trạng thái, gom vào một mảng `sensordata`. Nó sạch, đúng giờ và không lệch, tức là không giống cảm biến thật. Phần này nói chính xác mỗi con số đo gì và trong frame nào, phần làm bẩn nó ở [trang 04](04_sim_to_real_sysid.md#noise).

### 01.5.2. Hình dung

Một bảng đồng hồ dán lên các site. Mỗi lần gọi `mj_forward` hoặc `mj_step`, kim được cập nhật. Đọc đồng hồ bằng tên, đừng nhớ số thứ tự.

```mermaid
flowchart LR
    S["qpos, qvel, act"] --> P1["pha vị trí<br/>jointpos, framepos, rangefinder"]
    P1 --> P2["pha vận tốc<br/>jointvel, gyro"]
    P2 --> P3["pha gia tốc<br/>accelerometer, force, torque, touch"]
    P3 --> D["sensordata"]
```

### 01.5.3. Giải phẫu

| Thẻ | Số | Đơn vị | Đo gì, trong frame nào |
|---|---|---|---|
| `jointpos`, `jointvel` | 1 | rad, rad/s | trạng thái khớp, chưa lượng tử hóa |
| `gyro` | 3 | rad/s | vận tốc góc trong **frame của site** |
| `accelerometer` | 3 | m/s² | **lực riêng** $\mathbf R^\top(\mathbf a-\mathbf g)$: đứng yên đọc $+9.81$ theo trục hướng lên |
| `framepos`, `framequat` | 3, 4 | m, – | pose của body, geom, site hoặc camera trong thế giới (hoặc `reftype`) |
| `force`, `torque` | 3 + 3 | N, N·m | lực tương tác giữa body chứa site và body cha, trong frame của site |
| `rangefinder` | 1 | m | khoảng cách theo $+z$ của site, $-1$ nếu không trúng gì |
| `touch` | 1 | N | tổng lực pháp tuyến của các tiếp xúc trong thể tích site |

`noise="0.01"` trên một cảm biến **không tự thêm nhiễu** ở các bản hiện nay, nó chỉ là con số mang theo cho chương trình đọc. `cutoff` thì cắt giá trị thật sự.

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:sensors"
```

### 01.5.4. Ví dụ số

Xe đẩy 2 kg mang cột 0.5 kg cao 0.2 m, trọng tâm cột cách đế 0.1 m, đẩy bằng 5 N, tổng 2.5 kg nên $a=2$ m/s²:

1. `accelerometer`: đứng yên $(0,0,9.81)$, lúc đẩy $(2.0,\ 0,\ 9.81)$. Đúng $\mathbf a-\mathbf g$ với $\mathbf g=(0,0,-9.81)$.
2. `force` ở chân cột: $x$: $0.5\cdot2=1.0$ N, $z$: $0.5\cdot9.81=4.905$ N. Dấu dương theo $z$ tức là lực **đế đỡ cột**, không phải lực cột đè xuống.
3. `torque` ở chân cột: $1.0\ \text{N}\cdot0.1\ \text{m}=0.1$ N·m quanh $y$.
4. `rangefinder`: site ở $x=0.1$, tường ở $x=1.0$: đọc 0.9 m.

### 01.5.5. Bẫy hay gặp

- **`rangefinder` bỏ qua body mang nó, nhưng không bỏ qua body khác của chính robot.** Bánh xe hay cáp nằm trước tia sẽ bị đo, giống LiDAR thật.
- **Đọc cảm biến gia tốc sau khi đổi `qpos` mà chỉ gọi `mj_kinematics`**: pha gia tốc chưa chạy, số cũ còn nguyên.
- **`sensordata` sau `mj_step` là của đầu bước**, trễ hơn `qpos` một `timestep`. Cần đúng thời điểm thì gọi thêm `mj_forward`, tốn thêm gần một bước tính.
- **`framepos` là sự thật tuyệt đối.** Dùng nó làm odometry là gian lận. TF của repo B lấy kiểu này, xem [trang 03](03_python_cpp_ros2_bridge.md#bridge).

### 01.5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Thả rơi tự do một hộp có accelerometer. Nó đọc bao nhiêu?</summary>

$(0,0,0)$, vì $\mathbf a=\mathbf g$. Đúng như IMU thật. Nếu mô phỏng của bạn đọc $-9.81$ khi rơi thì ai đó đã cộng trọng lực hai lần.
</details>

<details markdown="1">
<summary markdown="span">Repo B có 8 rangefinder và tắt chúng bằng cờ của `option` trong một chế độ. Vì sao?</summary>

Mỗi rangefinder là một phép dò tia qua **toàn bộ** geom của kho hàng. Khi chạy nhanh nhiều xe, `sim/scene.py` tắt cờ `sensor` (`_references/sorting-robot-sim/sim/scene.py:40`) để bỏ hẳn pha cảm biến. Đổi lại mọi `sensordata` đứng yên.
</details>

## 01.6. `<asset>`: mesh, bao lồi và CoACD {#mesh}

### 01.6.1. Tại sao cần

Bộ va chạm của MuJoCo chỉ làm việc với khối **lồi**. Đưa vào một cái thùng, nó lẳng lặng thay bằng bao lồi: miệng thùng bị bịt kín. Với bài toán phân loại hàng, đó là khác biệt giữa "hàng rơi vào máng" và "hàng nằm trên không khí".

### 01.6.2. Hình dung

Bọc vật bằng màng co rồi thổi nóng: màng phủ thẳng qua mọi chỗ lõm. Muốn giữ chỗ lõm thì cắt vật thành nhiều miếng lồi rồi bọc từng miếng.

```mermaid
flowchart LR
    A["mesh STL/OBJ<br/>(có thể lõm)"] --> B{"va chạm<br/>hay chỉ để nhìn?"}
    B -->|"nhìn"| C["geom class visual<br/>giữ nguyên lưới"]
    B -->|"va chạm, gần giống khối cơ bản"| D["box, cylinder, capsule"]
    B -->|"va chạm, lồi"| E["một mesh<br/>= bao lồi"]
    B -->|"va chạm, lõm"| F["CoACD hoặc cắt tay<br/>= nhiều mesh lồi"]
```

### 01.6.3. Giải phẫu

- `<mesh name file scale refpos refquat maxhullvert inertia/>`: đọc STL nhị phân, OBJ, MSH. **Không đọc DAE**. `scale="0.001 0.001 0.001"` khi CAD xuất ra mm.
- Trình biên dịch dời gốc mesh về trọng tâm và xoay theo trục quán tính chính, rồi bù lại vào pose của geom. Vì vậy `model.geom_pos` không trùng số trong XML.
- **Thể tích của lưới kín** theo định lý divergence, cộng các tứ diện có dấu nối gốc tọa độ với từng tam giác $(\mathbf a,\mathbf b,\mathbf c)$:

$$
V=\frac16\sum_\text{faces}\mathbf a\cdot(\mathbf b\times\mathbf c)
$$

- Thuộc tính `inertia` chọn cách tính khối lượng: `convex` (theo bao lồi), `exact` (đúng thể tích, đòi lưới kín), `legacy` (mặc định, đếm dư với vật lõm), `shell` (vỏ mỏng).
- **CoACD** (Wei và cộng sự, 2022) cắt đệ quy lưới bằng mặt phẳng cho tới khi độ lõm của từng miếng dưới ngưỡng $\varepsilon$. Độ lõm đo bằng khoảng cách Hausdorff giữa miếng và bao lồi của nó, cả bề mặt lẫn bên trong. $\varepsilon$ nhỏ thì sát hình hơn và nhiều miếng hơn. Mỗi miếng thêm một geom phải xét va chạm.

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:hull"
```

### 01.6.4. Ví dụ số

Thùng $20\times20\times10$ cm, thành dày 1 cm, khối lượng riêng 1000 kg/m³. Thả một quả bóng bán kính 2 cm vào giữa.

1. Thể tích thật: $0.2\cdot0.2\cdot0.1-0.18\cdot0.18\cdot0.09=4.000\cdot10^{-3}-2.916\cdot10^{-3}=1.084\cdot10^{-3}$ m³, tức 1.084 kg.
2. Bao lồi: khối hộp đặc $4\cdot10^{-3}$ m³, tức 4 kg.

| Mô hình thùng | Bóng dừng ở độ cao | Khối lượng thùng |
|---|---|---|
| một mesh, `inertia="legacy"` | 0.120 m: **nằm trên miệng thùng** | 5.71 kg |
| một mesh, `inertia="convex"` | 0.120 m | 4.00 kg |
| một mesh, `inertia="exact"` | 0.120 m | 1.08 kg |
| 5 hộp cắt tay | 0.030 m: nằm dưới đáy | 1.08 kg |
| CoACD, ngưỡng 0.05: 11 miếng | 0.030 m | 1.10 kg |

`inertia="exact"` sửa khối lượng nhưng **không** sửa va chạm. Hai việc độc lập nhau.

### 01.6.5. Bẫy hay gặp

- **Dùng mesh hiển thị làm mesh va chạm.** Mesh khung xe của repo A có 11 576 mặt. Repo A làm đúng: mesh chỉ nằm trong `<visual>`, va chạm dùng hộp và trụ (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:239-251`).
- **Bánh xe là mesh**: bao lồi của một bánh nhiều cạnh tạo tiếp xúc nhảy từ đỉnh này sang đỉnh khác, xe rung. Dùng `cylinder`, `ellipsoid` hoặc `sphere`.
- **Miếng CoACD sát nhau** tạo gờ ảo, vật trượt qua chỗ nối có thể vấp. Với hình đơn giản, vài khối hộp đặt tay luôn tốt hơn.

### 01.6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Mở viewer thấy cái thùng rỗng rõ ràng, sao bóng vẫn không rơi vào?</summary>

Viewer vẽ lưới gốc, bộ va chạm dùng bao lồi. Bật hiển thị *Convex Hull* trong viewer sẽ thấy cái nắp vô hình.
</details>

<details markdown="1">
<summary markdown="span">Ngàm kẹp của repo C là khối hộp. Có cần CoACD không?</summary>

Không. Hộp đã lồi. Chỉ cần tách khi tay kẹp có hốc ôm vật, ví dụ ngàm chữ V.
</details>

## 01.7. `<tendon>`, `<equality>`, `<contact>` {#loops}

### 01.7.1. Tại sao cần

Cây động học không vẽ được ba thứ rất phổ biến: vòng kín (xi lanh đẩy khay của repo B), hai ngón kẹp chạy đối xứng (`mimic` của URDF), và cặp vật **không được** hoặc **phải** va chạm theo cách riêng.

### 01.7.2. Hình dung

- `equality` là **đinh ốc mềm**: ép hai điểm trùng nhau bằng một lò xo rất cứng có cản, không phải tuyệt đối.
- `tendon` là **sợi cáp** nối nhiều khớp: kéo cáp thì tổng dịch chuyển đổi, còn chia cho khớp nào là việc của tải.
- `contact/exclude` là danh sách miễn va chạm, `contact/pair` là hợp đồng riêng cho đúng một cặp geom.

```mermaid
flowchart LR
    subgraph Cây["Cây động học"]
      A["agv"] --> T["tray (tilt)"]
      A --> B["cyl_barrel (cyl_base)"]
      B --> R["cyl_rod (cyl)"]
    end
    R -. "equality connect<br/>3 phương trình" .- T
```

### 01.7.3. Giải phẫu

**`equality`**: `connect` ghim một điểm (3 phương trình), `weld` hàn cả hướng (6), `joint` ép $q_2=c_0+c_1q_1+\dots+c_4q_1^4$ (1), `tendon` tương tự cho gân. Số bậc tự do còn lại:

$$
n_\text{dof}=n_v-\operatorname{rank}\mathbf J_\text{eq}
$$

Khay của repo B chuyển động trong mặt phẳng: 3 khớp (`tilt`, `cyl_base`, `cyl`), `connect` góp 3 phương trình nhưng phương trình theo trục $x$ luôn thỏa, nên hạng là 2 và còn đúng 1 bậc tự do.

**Độ hở của đinh ốc mềm.** Ở trạng thái cân bằng, lực $f$ (N) trên một phương trình làm nó lệch

$$
r=\frac{f\,\hat A\,(1-d)\,d_w^2\,\tau^2\zeta^2}{d^2}
$$

với $\hat A$ (kg⁻¹) là nghịch đảo khối lượng hiệu dụng, $(\tau,\zeta)$ là `solref`, $d$ và $d_w$ là trở kháng trong `solimp` (chứng minh ở [trang 02](02_physics_contacts_solvers.md#contact)). Điều cần nhớ ở đây: **độ hở tỉ lệ với $\tau^2$**.

**`tendon`**: `fixed` là tổ hợp tuyến tính $l=\sum_i c_iq_i$, `spatial` là cáp thật đi qua các site và quấn quanh geom. Actuator gắn vào gân truyền lực về khớp theo $\tau_i=c_i\,p$.

**`contact`**: MuJoCo tự bỏ qua cặp cha–con (trừ khi cha là world) và cặp hàn cứng với nhau. `exclude body1 body2` bỏ thêm một cặp. `pair geom1 geom2` bỏ qua mọi bộ lọc, đặt tham số riêng, và là **chỗ duy nhất** nhận ma sát dị hướng 5 số, dùng cho Mecanum ở [trang 02](02_physics_contacts_solvers.md#wheels).

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:mimic"
```

### 01.7.4. Ví dụ số

**a) Kẹp hai ngón, một động cơ.** Lệnh đóng 20 mm, đẩy ngón trái ngược lại bằng 2 N:

| Cách ghép | Trái | Phải | Nhận xét |
|---|---|---|---|
| chỉ `tendon fixed` | $-1.85$ mm | 40.31 mm | gân chỉ giữ **trung bình**, ngón phải chạy hết hành trình |
| thêm `equality joint` | 14.91 mm | 15.09 mm | đối xứng, cả bộ lùi 5 mm vì $k_p$ hữu hạn |

Kiểu thứ nhất là kẹp tự lựa (underactuated), kiểu thứ hai là kẹp có bánh răng ăn khớp. Chọn theo cơ khí thật, không theo cái nào chạy êm hơn.

**b) Vòng kín của khay.** Bản sao thu gọn của khay repo B, xi lanh đẩy 300 N tới khi khay chạm cữ 40°:

| `solref` | Độ hở lúc yên | Độ hở lớn nhất | Lực trên chốt |
|---|---|---|---|
| `0.02 1` (mặc định) | 11.64 mm | 17.63 mm | 229 N |
| `0.004 1` | 0.65 mm | 1.93 mm | 299 N |

Kiểm tra tỉ lệ: $\left(\frac{0.004}{0.02}\right)^2\cdot\frac{299}{229}=0.052$, và $\frac{0.65}{11.64}=0.056$. Dòng đầu, chốt hở tới mức cần xi lanh chạm cữ hành trình của chính nó và gánh hộ 71 N.

Trên **file gốc** của repo B, áp suất 600 kPa: độ hở lúc yên là 11.7 mm, vì `connect` ở `_references/sorting-robot-sim/models/robot/robot.xml:97` không đặt `solref`. Thêm `solref="0.008 1"` còn 2.4 mm. `[Đề xuất mới - chưa có trong repo gốc]`

### 01.7.5. Bẫy hay gặp

- **Hai đầu của `connect` chưa trùng nhau ở tư thế gốc**: bộ giải kéo chúng lại ngay bước đầu bằng lực rất lớn. Tính `anchor` ở `qpos0` trước.
- **`solref` nhỏ hơn hai lần `timestep`** bị âm thầm nâng lên (cờ `refsafe`). Với `timestep` 0.004 của repo B (`_references/sorting-robot-sim/sim/scene.py:15`), dưới 0.008 là vô ích.
- **`exclude` che lỗi**: hai khâu chồng nhau vì đặt sai gốc cũng hết rung khi `exclude`. Vẽ tiếp xúc lên xem trước.
- **`mimic` của URDF** được MuJoCo tự đổi thành `equality joint` (đã thử trên 3.17.0 và 4.2.0). Bản cũ hơn có thể bỏ qua: in `model.neq` ra kiểm tra.

### 01.7.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Cánh tay repo C có cần `exclude` cặp nào không?</summary>

Không. Lấy ngẫu nhiên 5000 tư thế trong giới hạn khớp, các hình va chạm của URDF không chạm nhau lần nào, còn các cặp cha–con đã được lọc sẵn. Phải kiểm tra lại nếu thay trụ đơn giản bằng mesh thật.
</details>

<details markdown="1">
<summary markdown="span">Có thể bỏ xi lanh, lái thẳng khớp `tilt` bằng một `position` không?</summary>

Được, và nhanh hơn. Mất đi là lực nâng thay đổi theo góc, giới hạn hành trình và áp suất. Nếu câu hỏi là "khay nghiêng 40° thì kiện có trượt không" thì bỏ được, nếu là "xi lanh 25 mm có nâng nổi 5 kg không" thì phải giữ.
</details>

## 01.8. Quy trình chuyển đổi URDF/Xacro sang MJCF {#urdf}

### 01.8.1. Bài toán

**Vào**: file xacro đang dùng cho RViz và `ros2_control`. **Ra**: file MJCF có cùng động học, cùng tên khớp và frame, quán tính hợp lý, có actuator và cảm biến. **Yêu cầu**: tự động chạy lại được khi URDF đổi, và có phép kiểm tra chứng minh không mất gì.

**Tại sao cần quy trình**: `MjModel.from_xml_path("robot.urdf")` **chạy được ngay**, và đó là cái bẫy. Với cánh tay repo C, kết quả có 0 actuator, mất `base_link`, `tool0` và cả ba frame cảm biến, khối lượng còn 0.340 trong 0.640 kg. Với xe repo A còn tệ hơn: toàn bộ thân xe bị nhập vào thế giới, còn lại hai bánh xe 52 g quay lơ lửng, `nq = 2`.

### 01.8.2. Hình dung

```mermaid
flowchart TB
    X["robot.urdf.xacro"] -->|"xacro"| U["URDF phẳng"]
    U --> A{"audit quán tính"}
    A -->|"hỏng"| R["sửa trong xacro<br/>hoặc repair_inertia"]
    R --> U
    A -->|"đạt"| T["thêm thẻ mujoco/compiler<br/>fusestatic, discardvisual,<br/>meshdir, strippath"]
    T --> S["MjSpec"]
    S --> E["freejoint, frame thành site,<br/>armature, actuator, sensor"]
    E --> M["mjModel + robot.xml"]
    M --> K{"FK khớp URDF?<br/>đủ frame? đủ kg?"}
    K -->|"không"| T
    K -->|"có"| O["dùng"]
```

### 01.8.3. Mô hình toán: quán tính nào là hợp lệ

Gọi $A\le B\le C$ là ba mô-men quán tính chính (trị riêng của $\mathbf I$).

**Mệnh đề.** Mọi vật thật có $A>0$ (trừ thanh lý tưởng) và $A+B\ge C$.

*Chứng minh.* Trong frame chính, $A=\int(y^2+z^2)\,dm$, $B=\int(x^2+z^2)\,dm$, $C=\int(x^2+y^2)\,dm$. Vậy

$$
A+B-C=2\int z^2\,dm\ \ge\ 0
$$

Hai hoán vị kia tương tự. Dấu bằng chỉ khi mọi chất điểm nằm trong mặt phẳng $z=0$, tức tấm phẳng. ∎

Ba tầng "suy biến", từ dễ thấy đến khó thấy:

1. **Không xác định dương** ($A\le0$): trình biên dịch từ chối.
2. **Phạm bất đẳng thức tam giác**: trình biên dịch báo `inertia must satisfy A + B >= C`. Đặt `balanceinertia="true"` thì nó im lặng thay cả ba số bằng trung bình cộng, `boundinertia` nâng mọi số lên một sàn. Cả hai đều là băng dán, không phải thuốc.
3. **Hợp lệ nhưng vô lý**: qua mọi bộ kiểm tra. Đây là trường hợp của repo C, mọi khâu đều ghi $10^{-4}$ (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:78`).

Để bắt tầng 3, đổi quán tính thành **khối hộp tương đương**. Hộp đặc cạnh $s_x,s_y,s_z$ có $A=\frac m{12}(s_y^2+s_z^2)$, hai số kia tương tự. Cộng hai phương trình rồi trừ phương trình còn lại:

$$
s_x=\sqrt{\frac{6(B+C-A)}m},\qquad s_y=\sqrt{\frac{6(A+C-B)}m},\qquad s_z=\sqrt{\frac{6(A+B-C)}m}
$$

Hộp to hơn hẳn khâu thật thì con số bịa. Viewer vẽ được hộp này (*Inertia*).

**Quán tính sai thì sao?** Hộp số giấu nó rất kỹ: mô-men trọng lực chỉ phụ thuộc khối lượng và trọng tâm, còn quán tính lộ ra khi chuyển động nhanh hoặc khi khâu nhẹ va chạm. Số điều kiện của $\mathbf M$ cho biết bộ giải phải vật lộn thế nào, và `armature` là thứ cứu nó.

### 01.8.4. Mã giả

$$
\begin{array}{l}
\textbf{Input: } \text{URDF } U,\ \text{joint table } P,\ \text{flag } \textit{free}\\
\textbf{for each } \text{link with mass: check } A>0,\ A+B\ge C,\ 0.2<C/C_{\text{shape}}<5\\
U'\leftarrow U+\texttt{<mujoco><compiler fusestatic="false" .../></mujoco>}\\
S\leftarrow\texttt{MjSpec}(U')\\
\textbf{if } \textit{free}:\ \text{add freejoint to the root body}\\
\textbf{for each } \text{body without joint, geom, mass, children (leaves first)}:\ \text{replace by a site on its parent}\\
\textbf{for each } (j,p)\in P:\ \text{set armature, damping, frictionloss; add actuator with force limit}\\
M\leftarrow\texttt{compile}(S)\\
\textbf{assert } \text{every link name exists in } M\ \text{and}\ \max_{\mathbf q}\lVert FK_U(\mathbf q)-FK_M(\mathbf q)\rVert<10^{-9}
\end{array}
$$

### 01.8.5. Code chạy được

Kiểm tra quán tính:

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:shape"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:audit"
```

Thẻ mở rộng `<mujoco>`, chèn lúc chạy nên xacro gốc không phải sửa:

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:tag"
```

Chuyển đổi và bổ sung những gì URDF không nói được:

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:convert"
```

Kiểm tra bằng một phép động học thuận viết **độc lập** với MuJoCo:

```python title="docs/scripts/mujoco_urdf2mjcf.py"
--8<-- "docs/scripts/mujoco_urdf2mjcf.py:check"
```

Dùng cho robot của bạn:

```bash
xacro robot.urdf.xacro > robot.urdf
```

```bash
python3 docs/scripts/mujoco_urdf2mjcf.py --urdf robot.urdf --free --meshdir path/to/meshes --out robot.xml
```

**Viết thẻ mở rộng ngay trong xacro** (cách thứ hai, khi muốn một nguồn duy nhất). RViz, `robot_state_publisher` và `check_urdf` bỏ qua thẻ lạ này:

```xml
<robot name="amr" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <mujoco>
    <compiler meshdir="../meshes" strippath="true" fusestatic="false" discardvisual="false"/>
    <option integrator="implicitfast" cone="elliptic" impratio="10"/>
  </mujoco>
  ...
```

Chỉ ba thẻ con được nhận: `compiler`, `option`, `size`. Actuator, sensor, equality phải thêm sau khi nạp.

### 01.8.6. Phân tích

**Độ phức tạp**: $O(n)$ theo số link cho phép chuyển, mỗi phép kiểm FK $O(n)$. Cả quy trình dưới 1 giây, nên chạy trong CI mỗi khi URDF đổi.

**Bảng dịch URDF sang MJCF:**

| URDF | MJCF | Lưu ý |
|---|---|---|
| `<collision>` | geom, group 0 | giữ khối đơn giản |
| `<visual>` | geom, group 1, không va chạm | chỉ có khi `discardvisual="false"` |
| `<inertial><origin rpy>` | `inertial quat` + `diaginertia` | MuJoCo tự chéo hóa |
| `<dynamics damping>` | `joint damping` | cùng đơn vị |
| `<dynamics friction>` | `joint frictionloss` | cùng đơn vị |
| không có | `joint armature` | phải tự thêm |
| `<limit effort>` | `joint actuatorfrcrange` | không sinh ra actuator |
| `<limit velocity>` | không có tương đương | mất, phải giới hạn ở lớp điều khiển |
| `<joint type="continuous">` | hinge không `range` | |
| `package://pkg/meshes/a.stl` | `meshdir` + `strippath="true"` | xem dưới |
| `ros2_control`, `gazebo`, `transmission` | bỏ qua | |

**Hành vi của đường dẫn mesh**, thử trên URDF thật của repo A với `use_meshes:=true`:

| Thẻ `<compiler>` | Kết quả |
|---|---|
| `discardvisual="false"` | lỗi: không mở được `package:/amr_description/meshes/…` |
| thêm `meshdir="…/meshes"` | vẫn lỗi như trên |
| thêm cả `strippath="true"` | được, 3 mesh |
| gõ nhầm `meshdr="…"` | lỗi "không mở được `wheel.stl`", **không** báo thuộc tính lạ |

Dòng cuối là đặc sản của URDF: MJCF được kiểm tra theo schema, còn thẻ `<mujoco>` trong URDF thì không.

**Điều kiện thất bại**: khớp `planar` và `floating` của URDF, mesh DAE (phải đổi sang OBJ trước), `mimic` nhiều tầng, xacro cần `$(find …)` khi chưa source workspace.

**Công cụ có sẵn**: `mujoco_ros2_control` kèm `robot_description_to_mjcf.sh`, làm cả việc đổi DAE sang OBJ và chạy CoACD cho mesh va chạm. Nên dùng nó khi robot có nhiều mesh. Script trong sách nhỏ hơn để bạn thấy từng bước, và có phần kiểm tra mà công cụ kia không có trong tài liệu.

### 01.8.7. Ví dụ số

**a) Kiểm tra `link3` của repo C** ($m=0.0334$ kg, trụ $r=0.02$, $h=0.04$ m, quán tính ghi $10^{-4}$):

1. Quán tính của trụ: $\frac{0.0334(3\cdot0.02^2+0.04^2)}{12}=\frac{0.0334\cdot0.0028}{12}=7.79\cdot10^{-6}$ kg·m².
2. Tỉ số: $10^{-4}/7.79\cdot10^{-6}=12.8$ lần.
3. Khối hộp tương đương: $s=\sqrt{6\cdot10^{-4}/0.0334}=0.134$ m. Khâu thật dài 4 cm.

Kiểm tra cả cánh tay ra 3 khâu: `link3` 12.8 lần, `link5` 9.5 lần, `base_link` 0.2 lần (vô hại, vì nó đứng yên). URDF của repo A **không có lỗi nào**, vì tác giả viết macro tính quán tính theo hình (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:68-99`). Đó là cách nên theo.

**b) Tác dụng của `armature`** lên ma trận khối lượng ở tư thế thẳng đứng:

| Quán tính | `armature` | $M_{44}$ (kg·m²) | $M_{55}$ (kg·m²) | $\operatorname{cond}(\mathbf M)$ |
|---|---|---|---|---|
| như URDF | 0 | $2.15\cdot10^{-4}$ | $1.63\cdot10^{-4}$ | 1103 |
| như URDF | có | $5.14\cdot10^{-4}$ | $4.63\cdot10^{-4}$ | 42 |
| đã sửa | 0 | $1.21\cdot10^{-4}$ | $7.39\cdot10^{-5}$ | 1069 |
| đã sửa | có | $4.21\cdot10^{-4}$ | $3.74\cdot10^{-4}$ | 41 |

Sửa quán tính đổi $M_{55}$ hơn 2 lần khi chưa có `armature`, và chỉ còn 24 % khi có. Hai kết luận: thêm `armature` quan trọng hơn sửa quán tính của khâu nhẹ, và số điều kiện giảm 26 lần là quà tặng kèm.

**c) Kiểm tra đầu ra**, 100 bộ góc ngẫu nhiên: sai số vị trí lớn nhất $2.2\cdot10^{-16}$ m, sai số hướng $1.7\cdot10^{-15}$, không mất frame nào. Khối lượng xe repo A: 1.234 kg trước và sau.

Phép kiểm "đủ frame" không thừa: bản nháp đầu của script này đổi `camera_optical_frame` thành site của `camera_link`, rồi xóa `camera_link` kéo theo luôn site đó. FK vẫn báo đúng, vì nó chỉ so những frame còn lại.

### 01.8.8. Bẫy hay gặp

- **`inertiafromgeom="true"` khi còn geom hiển thị**: geom hiển thị cũng được tính khối lượng. Kèm `inertiagrouprange="0 0"` để chỉ dùng geom va chạm.
- **`balanceinertia="true"` chép từ ví dụ trên mạng**: nó biến lỗi rõ ràng thành số sai im lặng. Chỉ bật khi đã biết khâu nào hỏng.
- **`fusestatic="true"` với robot di động**: cả thân xe nhập vào world khi chưa kịp thêm freejoint. Thêm freejoint **trước**, hoặc tắt `fusestatic`.
- **Tên khớp bị đổi khi sửa tay MJCF**: `ros2_control` khớp theo tên. Giữ MJCF là file sinh ra, đừng sửa tay.
- **Trục `z` của bánh xe**: `cylinder` của URDF và MJCF đều dọc theo $z$, bánh xe cần xoay 90° quanh $x$. Phép xoay nằm trong `<collision><origin rpy>`, đừng bỏ khi chép.

### 01.8.9. Tự kiểm tra

<details markdown="1">
<summary markdown="span">Một link có `mass=0.5` và quán tính chính $(1, 1, 3)\cdot10^{-3}$. Trình biên dịch nói gì, và `balanceinertia` cho ra gì?</summary>

$1+1<3$ nên bị từ chối. Với `balanceinertia="true"`, cả ba thành $\frac{1+1+3}3\cdot10^{-3}=1.67\cdot10^{-3}$. Vật thật có $C=3\cdot10^{-3}$ thì $A$ và $B$ phải cộng lại ít nhất bằng 3, nên nhiều khả năng số sai là $A$, $B$ chứ không phải $C$: phép lấy trung bình không khôi phục được gì.
</details>

<details markdown="1">
<summary markdown="span">Vì sao phép kiểm FK dùng code tự viết thay vì so với `mj_kinematics` của bản nạp thẳng?</summary>

Bản nạp thẳng dùng cùng bộ đọc URDF, nên cùng sai nếu bộ đọc hiểu nhầm RPY hay đường trục. Phép kiểm chỉ có giá trị khi hai bên độc lập.
</details>

<details markdown="1">
<summary markdown="span">Repo A đặt `damping="0.01"` và `friction="0.0"` cho bánh. Mang sang MuJoCo có đủ chưa?</summary>

Chưa. Thiếu `armature` của motor giảm tốc (thường lớn hơn quán tính bánh 50 g), thiếu ma sát khô của hộp số, và thiếu actuator. Con số 0.01 cũng chưa có nguồn đo. Cách đo ở [trang 04](04_sim_to_real_sysid.md#joint-id).
</details>

## 01.9. Ba robot trong `_references/`: xuất phát từ đâu {#robots}

| | Repo A, xe vi sai ESP32 | Repo B, AGV phân loại | Repo C, tay 5 khớp ESP32 |
|---|---|---|---|
| Có sẵn | xacro, 3 STL | **MJCF** sinh từ `config/robot.yaml` | xacro, không mesh |
| Việc phải làm | freejoint, `strippath`, actuator bánh, `armature` | chỉnh `solref` của `connect`, `integrator` | sửa quán tính, `armature`, actuator, tay kẹp thứ hai |
| Lệnh chuyển | `--free --meshdir …/meshes` | không cần | mặc định |
| Loại actuator | `velocity` hoặc `dcmotor` | `velocity`, `cylinder` (có sẵn) | `position` + `forcerange` |
| Chỗ dễ sai nhất | tên repo ghi 4WD nhưng URDF là 2 bánh chủ động và một bi đỡ | chốt khay hở 11.7 mm khi đẩy hết áp | quán tính $10^{-4}$ dùng chung cho mọi khâu |

Bi đỡ của repo A là hình cầu bán kính 16 mm hàn vào thân. Trong MuJoCo nó cần `condim="1" priority="1"` như repo B làm (`_references/sorting-robot-sim/models/robot/robot.xml:20-21`), nếu không nó kéo lê trên sàn như một cục phanh.

## Nguồn

- MuJoCo 4.2.0, tài liệu [XML Reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html) và [Modeling](https://mujoco.readthedocs.io/en/stable/modeling.html), đọc từ mã nguồn tại tag `4.2.0`.
- X. Wei, M. Liu, Z. Ling, H. Su. *Approximate Convex Decomposition for 3D Meshes with Collision-Aware Concavity and Tree Search*. ACM TOG 41(4), 2022. [CoACD](https://github.com/SarahWeiii/CoACD).
- [`ros-controls/mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control), `docs/tools.rst`, commit `1a86b19`.
- [REP 103](https://www.ros.org/reps/rep-0103.html): quy ước trục của frame quang học.
- URDF, xacro và MJCF của ba repo, đường dẫn ghi tại chỗ.
