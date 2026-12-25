# Tự viết node ROS 2 từ số 0

!!! abstract "Bước 3/22 · Tầng 1: Công cụ và nền ROS 2"
    - **Cần có trước**: [Bước 2](02_ros2_cli_from_zero.md): workspace, topic, service, action nhìn từ dòng lệnh. Python cơ bản: hàm, class, `self`.
    - **Học xong làm được**: viết, chạy, test và đóng gói node của riêng bạn. Sản phẩm là một **cổng an toàn** đứng trước bánh xe và một action "đi thẳng d mét".
    - **Nối sang bước sau**: ở đây bạn chọn QoS và số thread theo mẫu có sẵn. Bước 4 giải thích vì sao mẫu đó đúng.
    - **Đọc lần đầu**: V1 đến V5 là bắt buộc. V6 (action) và V9 (C++) để lượt hai cũng được.

Bước 2 cho bạn nhìn robot từ bên ngoài. Trang này đi vào bên trong: từ một node tối giản tới một package hoàn chỉnh, thử trên robot giả, không cần phần cứng.

!!! info "Mức kiểm chứng"
    - **Đã chạy** trên ROS 2 Humble (`rclpy` 3.3.22, bản dựng RoboStack, không phải gói `apt` của Ubuntu 22.04): build bằng `colcon`, 18 test logic và 8 test chạy node thật. Mọi output trong trang là output thật, cắt bớt dòng thừa.
    - **Robot giả**: [`fake_esp32_base.py`](scripts/fake_esp32_base.py) làm theo lệnh tức thì, không có quán tính. Khoảng dừng đo ở đây chỉ kiểm tra **phép tính**, không chứng minh xe thật dừng kịp.
    - **Chưa chạy**: ESP32 thật, xe thật.

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung |
|---|---|
| [C1](02_ros2_cli_from_zero.md#workspace) | `colcon`, `rosdep`, thứ tự `source`, lệnh tạo package rỗng |
| [C2](02_ros2_cli_from_zero.md#launch) | Tên tương đối, namespace, remap, ba tầng của YAML |
| [C4](02_ros2_cli_from_zero.md#service) | Khi nào dùng topic, service, action |
| [Mục 01.2](book/01_architecture_dds_tf2.md#qos) | Bảng tương thích QoS |
| [Mục 01.3](book/01_architecture_dds_tf2.md#executor) | Chứng minh khi nào executor treo |

**Chuẩn bị.** Toàn bộ code của trang nằm trong thư mục `docs/scripts/my_robot_ws/src`. Chép vào workspace của bạn rồi build, đứng ở thư mục gốc của sách:

```bash
mkdir -p ~/ros2_ws/src && cp -r docs/scripts/my_robot_ws/src/* ~/ros2_ws/src/
```

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

Robot giả chạy ở một terminal riêng. `direct_scan:=true` để nó tự phát `/scan`, không cần package của repo A:

```bash
python3 docs/scripts/fake_esp32_base.py --ros-args -p direct_scan:=true
```

Đây là thứ ta sẽ xây:

```mermaid
flowchart LR
    P["pulse<br/>(V2)"] -->|"/cmd_vel_in"| G["safety_gate<br/>(V3, V4, V5)"]
    D["drive_distance<br/>(V6)"] -->|"/cmd_vel_in"| G
    G -->|"/cmd_vel"| R["robot"]
    R -->|"/scan"| G
    R -->|"/odom"| D
```

Mọi node trong trang là `[Đề xuất mới - chưa có trong repo gốc]`.

---

## V1. Package và node đầu tiên {#first-node}

### V1.1. Tại sao cần

Một file Python chạy bằng `python3 x.py` đã là node ROS 2 rồi. Nhưng `ros2 run` không tìm thấy nó, launch file không gọi được nó, và máy khác không cài được nó. Package giải quyết ba việc đó.

### V1.2. Hình dung

Node là **người trực điện thoại**. Lúc khởi động, họ ghi ra danh sách "chuông nào reo thì làm việc gì". Sau đó họ ngồi chờ. Chuông reo thì làm, làm xong lại chờ. Việc ngồi chờ đó tên là `spin`.

```mermaid
flowchart LR
    A["init"] --> B["tạo node:<br/>đăng ký chuông"] --> C["spin: ngủ"]
    C -->|"chuông reo"| D["chạy callback"] --> C
    C -->|"Ctrl+C"| E["dọn dẹp"]
```

Hệ quả quan trọng nhất của cả trang: **trong lúc callback đang chạy thì không ai nghe chuông**. Callback phải ngắn.

### V1.3. Giải phẫu

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/heartbeat.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/heartbeat.py"
```

| Số trong code | Việc | Nếu thiếu |
|---|---|---|
| 1 | Đặt tên node. `ros2 node list` in tên này | Lỗi ngay khi tạo |
| 2 | Trạng thái để trong `self`, vì callback sau cần đọc lại | Biến cục bộ mất khi hàm kết thúc |
| 3 | Đăng ký chuông: mỗi 1.0 s gọi `on_timer`. Truyền **tên hàm**, không có `()` | Viết `self.on_timer()` là gọi ngay một lần rồi đăng ký `None` |
| 4 | Nối chương trình với ROS 2, đọc `--ros-args` | `NotInitializedException` |
| 5 | Ngủ, chờ chuông, chạy callback | Chương trình thoát ngay, không báo lỗi |
| 6 | Tắt gọn. `try_shutdown` không báo lỗi khi Ctrl+C đã tắt trước đó | Traceback mỗi lần Ctrl+C |

**Từ file tới `ros2 run`.** Package Python cần năm thứ:

| File | Vai trò |
|---|---|
| `package.xml` | Tên, phụ thuộc. `rosdep` và `colcon` đọc file này |
| `setup.py` | Cài cái gì, vào đâu |
| `setup.cfg` | Đặt chương trình vào `lib/my_robot`, đúng chỗ `ros2 run` tìm |
| `resource/my_robot` | File rỗng, đánh dấu "package này tồn tại" |
| `my_robot/` | Code. Thư mục **trùng tên** package, có `__init__.py` |

Dòng nối tên lệnh với hàm nằm trong `setup.py`:

```python title="docs/scripts/my_robot_ws/src/my_robot/setup.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/setup.py:entry"
```

Đọc `heartbeat = my_robot.heartbeat:main` là: lệnh `heartbeat` gọi hàm `main` trong file `my_robot/heartbeat.py`. Repo A khai báo `lidar_bridge` đúng kiểu này (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/setup.py:26-30`).

### V1.4. Ví dụ từng bước

```text
$ ros2 run my_robot heartbeat
[INFO] [1798201687.283832864] [heartbeat]: alive, 6 s
[INFO] [1798201688.283774428] [heartbeat]: alive, 7 s
```

1. Số trong ngoặc là thời gian tính bằng giây từ 1970, chín chữ số sau dấu chấm là nano giây.
2. Khoảng cách hai dòng: $1688.283774-1687.283833=0.999941$ s. Timer lệch 0.06 ms so với 1 s.
3. Sửa chữ `alive` thành chữ khác, lưu, chạy lại: đổi ngay nhờ `--symlink-install`. Thêm một dòng mới vào `entry_points` thì phải `colcon build` lại.

### V1.5. Lỗi và bẫy hay gặp

- **`No executable found`**: quên thêm dòng vào `entry_points`, hoặc thêm rồi mà chưa build lại.
- **`ModuleNotFoundError: No module named 'my_robot.x'`**: thiếu `__init__.py`, hoặc thư mục code không trùng tên package.
- **Đặt tên file trùng thư viện**: file `rclpy.py` hoặc `math.py` của bạn sẽ che thư viện thật.
- **Timer không chạy lần nào, không báo lỗi**: node được bật `use_sim_time:=true` mà không ai phát `/clock`. Timer của `rclpy` đi theo đồng hồ ROS, đồng hồ đó đứng yên ở 0. Đã thử với `heartbeat`: 8 s không in dòng nào.

### V1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bạn viết `self.create_timer(1.0, self.on_timer())`. Chuyện gì xảy ra?</summary>

`on_timer` chạy một lần ngay lúc tạo node và trả về `None`. Một giây sau, `spin` thử gọi `None` và node chết với `TypeError: 'NoneType' object is not callable`. Bỏ cặp ngoặc đi.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao không viết vòng `while True: ...; time.sleep(1)` trong `__init__`?</summary>

`__init__` không bao giờ kết thúc nên `spin` không được gọi. Node vẫn in log nhưng điếc: không nhận topic, service, cả yêu cầu đọc tham số.
</details>

---

## V2. Publisher, subscriber, timer {#pubsub}

### V2.1. Tại sao cần

Gần như mọi node robot là một mẫu duy nhất: **nhận** vài topic, **tính**, **phát** một topic theo nhịp đều. Viết đúng mẫu này một lần là dùng được cho cả đời.

### V2.2. Hình dung

Callback nhận tin là **hộp thư**: chỉ cất lá thư mới nhất và ghi giờ nhận. Timer là **người ra quyết định**: cứ đúng nhịp thì mở hộp thư, xem thư còn mới không, rồi phát lệnh.

```mermaid
flowchart LR
    S1["/cmd_vel_in, lúc nào tới cũng được"] --> B["cất tin mới nhất<br/>và giờ nhận"]
    S2["/scan, 5 Hz"] --> B
    B --> T["timer 20 Hz"]
    T -->|"đủ mới"| P["phát lệnh"]
    T -->|"quá cũ"| Z["phát lệnh dừng"]
```

Tách hai việc như vậy thì nhịp phát không phụ thuộc nhịp nhận, và **mất tin** trở thành một trường hợp bình thường được xử lý, không phải sự cố.

### V2.3. Giải phẫu

Publisher đơn giản nhất, chạy 5 s rồi dừng:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/pulse.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/pulse.py"
```

`create_publisher(Twist, "cmd_vel_in", 10)` có ba tham số: **kiểu**, **tên**, **QoS**. Số `10` là cách viết tắt của "reliable, giữ 10 tin".

Phần nhận tin của cổng an toàn, node chính của trang:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py:init"
```

| Lựa chọn | Lý do |
|---|---|
| `cmd_vel_in`, không phải `/cmd_vel_in` | Tên tương đối thì đổi được bằng namespace, xem [C2](02_ros2_cli_from_zero.md#launch) |
| `depth=1` cho lệnh | Lệnh cũ là lệnh sai. Chỉ giữ cái mới nhất |
| Nghe bằng `BEST_EFFORT` | Nối được với cả publisher reliable lẫn best effort ([bảng](book/01_architecture_dds_tf2.md#qos)) |
| `qos_profile_sensor_data` cho `/scan` | Hồ sơ có sẵn cho cảm biến: best effort, giữ 5 tin |
| `self.cmd_time = -math.inf` | Chưa nhận gì thì coi như tin vô cùng cũ, nên trạng thái đầu tiên là **dừng** |

**Giờ nào để đo "còn mới"?** Code dùng `time.monotonic()`: đồng hồ chỉ tiến, không nhảy khi máy chỉnh giờ qua mạng. `header.stamp` thì khác: nó nói **lúc đo**, theo đồng hồ của máy phát. Ở đây câu hỏi là "đường truyền còn sống không", nên dùng giờ nhận.

### V2.4. Ví dụ từng bước

Ba terminal: robot giả, `safety_gate`, rồi:

```text
$ ros2 run my_robot pulse
[INFO] [1798200669.005319712] [pulse]: done
$ ros2 topic echo --once --field pose.pose.position.x /odom
0.9999973454000154
```

1. `pulse` phát 0.2 m/s ở 10 Hz trong 5 s, tức 50 tin.
2. Quãng đường mong đợi: $0.2\times5=1.0$ m. Robot giả đi 0.999997 m.
3. Log của cổng cho thấy từng lần đổi trạng thái:

    ```text
    [INFO] [1798200654.027125952] [safety_gate]: no fresh command
    [INFO] [1798200663.609613641] [safety_gate]: open
    [INFO] [1798200669.509756730] [safety_gate]: no fresh command
    ```

4. `pulse` kết thúc ở 669.005, cổng đóng ở 669.510: khoảng 0.5 s sau tin cuối, tức `timeout` cộng tối đa một nhịp timer 0.05 s.

### V2.5. Lỗi và bẫy hay gặp

- **Tính nặng trong callback nhận tin**: `/scan` 5 Hz mà mỗi lần xử lý 300 ms thì node luôn chạy sau thực tế. Xem công thức hàng đợi ở [mục 01.2](book/01_architecture_dds_tf2.md#qos).
- **Phát lệnh ngay trong callback của `/scan`**: LiDAR chết thì callback không chạy, lệnh cuối không bao giờ bị thay. Xe đi tiếp. Dùng timer.
- **Phát một tin rồi thoát ngay**: publisher chưa kịp nối với subscriber, tin mất. `pulse` phát năm lệnh dừng liên tiếp vì lý do này.
- **Hai node cùng phát `/cmd_vel`**: robot nhận xen kẽ hai lệnh và giật. Kiểm tra bằng `ros2 topic info /cmd_vel`: `Publisher count` phải là 1.
- **Gán sai kiểu**: `msg.linear.x = 1` báo `AssertionError: The 'x' field must be of type 'float'`. Viết `1.0`.

### V2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bàn phím gửi lệnh 10 Hz, `timeout` là 0.5 s. Mất liên tiếp mấy tin thì xe bị dừng?</summary>

Tin cách nhau 0.1 s. Mất 4 tin thì khoảng trống là 0.5 s, chạm ngưỡng; mất 5 tin (0.6 s) thì chắc chắn dừng.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao `pulse` không tự đo quãng đường bằng đồng hồ rồi dừng cho chính xác?</summary>

Nó chỉ biết **lệnh**, không biết xe đi thật bao nhiêu. Trượt bánh hay bị cổng an toàn giảm tốc thì sai ngay. Muốn đi đúng d mét phải đọc `/odom`, đó là việc của [V6](#action).
</details>

---

## V3. Logic tách khỏi ROS: cổng an toàn {#safety}

### V3.1. Tại sao cần

Xe phải dừng **trước** vật cản, không phải khi đã chạm. Câu hỏi có số cụ thể: còn cách 0.55 m thì được chạy nhanh tối đa bao nhiêu? Trả lời sai thì hỏng xe, nên phần này phải test được mà không cần robot, không cần cả ROS.

### V3.2. Hình dung

Nhìn từ trên xuống, trước mặt xe có một **hành lang** rộng bằng thân xe. Chỉ vật nằm trong hành lang mới đáng lo. Bức tường bên hông thì không.

```mermaid
flowchart LR
    S["LaserScan"] -->|"clearance"| D["khoảng trống d"]
    D -->|"speed_limit"| V["tốc độ trần"]
    C["lệnh v, w"] --> L["limit_twist"]
    V --> L --> O["lệnh ra"]
```

Ba hộp này là ba **hàm thuần**: cùng đầu vào thì cùng đầu ra, không đụng tới ROS. Node chỉ làm việc nối dây. Repo A cũng tách như vậy: `select_stamp_ns` và `scan_to_msg` nằm ngoài class (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:27,50`), nhờ đó test được không cần socket.

### V3.3. Giải phẫu

**Bước 1: từ tia quét ra khoảng trống.** Tia thứ $i$ có góc $\alpha_i$ và độ dài $r_i$, trong frame `laser_frame` ($x$ hướng trước, $y$ sang trái):

$$
\alpha_i=\alpha_{min}+i\,\Delta\alpha,\qquad x_i=r_i\cos\alpha_i,\qquad y_i=r_i\sin\alpha_i
$$

$$
d=\min\{\,x_i \;:\; x_i>0,\ |y_i|\le h\,\}
$$

- $\alpha_{min}$, $\Delta\alpha$ (rad): `angle_min`, `angle_increment` trong message.
- $h$ (m): nửa bề rộng hành lang, tham số `half_width`.
- $d$ (m): khoảng cách theo phương thẳng tới vật gần nhất trong hành lang. Không có vật nào thì $d=\infty$.

**Bước 2: từ khoảng trống ra tốc độ trần.** Xe đang chạy $v$. Từ lúc vật cản xuất hiện:

1. Trong $t_r$ giây đầu xe chưa kịp phản ứng, vẫn chạy đều: đi thêm $v\,t_r$.
2. Sau đó phanh với gia tốc $a$ tới khi dừng. Quãng phanh là $v^2/(2a)$, vì $v^2=2as$.
3. Tổng hai đoạn phải nằm gọn trong phần trống, chừa lại khoảng $m$:

$$
v\,t_r+\frac{v^2}{2a}\le d-m
$$

Đặt $s=d-m$ và nhân hai vế với $2a$: $v^2+2a\,t_r\,v-2a\,s\le0$. Đây là bất phương trình bậc hai theo $v$; nghiệm không âm lớn nhất là

$$
\boxed{v_{max}=\sqrt{(a\,t_r)^2+2a\,s}-a\,t_r},\qquad s=d-m>0
$$

Khi $s\le0$ thì $v_{max}=0$.

| Ký hiệu | Đơn vị | Lấy từ đâu |
|---|---|---|
| $m$ | m | `margin`, đo từ **LiDAR** chứ không từ mũi xe |
| $a$ | m/s² | `decel`. Phải đo trên xe thật; giá trị trong trang là giả định |
| $t_r$ | s | `reaction` cộng **tuổi của vòng quét** đang dùng |

`reaction` gộp những trễ mà node không tự thấy: tia đầu của một vòng quét đã cũ tới 0.2 s khi vòng đó được phát (LiDAR 5 Hz), chu kỳ timer 0.05 s, và khoảng 0.1 s để động cơ đáp ứng (giả định). Cộng lại 0.35 s. Phần chờ giữa hai vòng quét thì node đo được bằng `now - scan_time`, nên cộng thẳng vào: **tin càng cũ, xe càng phải chậm**.

**Bước 3: giảm tốc mà không đổi đường đi.** Xe đi theo cung có bán kính $R=v/\omega$. Nhân cả $v$ và $\omega$ với cùng một hệ số thì $R$ giữ nguyên, xe chỉ đi chậm lại trên đúng cung đó. Vì sao $R=v/\omega$: xem [mục 1.2](book/01_diff_drive_odometry.md).

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_logic.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_logic.py:clearance"


--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/gate_logic.py:limit"
```

Và phần nối dây trong node:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py:callbacks"
```

Để ý `out = Twist()` ở đầu `on_timer`: mặc định là dừng, chỉ khi qua hết các điều kiện mới được chạy. Viết ngược lại, mặc định là chạy, thì mỗi nhánh quên xử lý là một lần đâm.

### V3.4. Ví dụ từng bước

**Kích thước xe của repo A** (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:5,7,12,15,28`):

1. Mũi xe cách trục bánh $0.092+0.28/2=0.232$ m, LiDAR cách trục bánh 0.128 m. Mũi xe nhô ra trước LiDAR $0.232-0.128=0.104$ m.
2. Với `margin` 0.25 m, xe dừng khi mũi còn cách vật $0.25-0.104=0.146$ m.
3. Mép ngoài hai bánh cách nhau $0.223+0.015=0.238$ m, một nửa là 0.119 m. `half_width` 0.16 m chừa mỗi bên 4.1 cm.

**Tốc độ trần**, với $a=0.4$ m/s², $m=0.25$ m, vật cách LiDAR $d=0.55$ m:

1. $s=0.55-0.25=0.30$ m.
2. Vòng quét vừa tới, $t_r=0.35$ s: $a\,t_r=0.14$, $v_{max}=\sqrt{0.14^2+2\cdot0.4\cdot0.30}-0.14=\sqrt{0.2596}-0.14=0.370$ m/s.
3. Kiểm tra lại: $0.3695\cdot0.35+0.3695^2/0.8=0.129+0.171=0.300$ m. Đúng bằng $s$.
4. Vòng quét đã cũ 0.2 s, $t_r=0.55$ s: $a\,t_r=0.22$, $v_{max}=\sqrt{0.2884}-0.22=0.317$ m/s.
5. Ở tốc độ tối đa 0.4 m/s, xe bắt đầu bị giảm tốc từ khoảng cách $0.4\cdot0.55+0.4^2/0.8+0.25=0.67$ m.

**Chạy thử.** Ra lệnh đi 9 m trong phòng mà tường ở $x=4$ m. Xe giả dừng ở $x=3.622$ m. LiDAR lúc đó ở $3.622+0.128=3.750$ m, cách tường đúng 0.250 m, bằng `margin`.

### V3.5. Lỗi và bẫy hay gặp

- **`nan` và `inf`**: `nan` so sánh với số nào cũng cho `False`, nên `if v > v_max` để lọt `nan`. `on_cmd` bỏ qua lệnh không hữu hạn; có test cho trường hợp này.
- **Tia ngắn hơn `range_min`**: vật quá gần nên LiDAR không đo được. Bỏ qua tia đó là coi như đường trống, đúng lúc nguy hiểm nhất. Code coi là chạm.
- **Góc 0 không phải phía trước**: nhiều LiDAR gắn xoay. Code này đúng khi trục $x$ của `laser_frame` hướng về trước, như repo A với `lidar_yaw` bằng 0 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:8,366`). Nếu không, phải đổi frame bằng TF trước, xem [mục 01.6](book/01_architecture_dds_tf2.md#tf2).
- **Cổng này không nhìn phía sau và không chặn quay tại chỗ.** Lùi và quay luôn được phép, để xe thoát ra khỏi góc. LiDAR 2D cũng không thấy vật thấp hơn hoặc cao hơn mặt phẳng quét.
- **Đây không phải thiết bị an toàn đạt chuẩn.** Nó là phần mềm chạy trên máy tính thường. Robot lớn cần nút dừng khẩn cắt nguồn động cơ. Dùng thật với Nav2 thì xem [`nav2_collision_monitor`](https://github.com/ros-navigation/navigation2/tree/humble/nav2_collision_monitor), có sẵn trong nhánh Humble.

### V3.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. LiDAR hỏng, `/scan` im hẳn. Xe còn chạy được bao lâu, và chạy thế nào trong lúc đó?</summary>

Tối đa `timeout`, 0.5 s. Trong lúc đó tuổi của vòng quét tăng dần nên tốc độ trần giảm dần, rồi về 0 khi quá hạn.
</details>

<details markdown="1">
<summary markdown="span">2. Lệnh vào v = 0.4, w = 1.0. Tốc độ trần là 0.1. Lệnh ra là gì?</summary>

Hệ số $0.1/0.4=0.25$. Ra $v=0.1$ m/s, $\omega=0.25$ rad/s. Bán kính trước và sau đều là 0.4 m.
</details>

<details markdown="1">
<summary markdown="span">3. Đặt `margin` 0.10 m cho xe repo A. Chuyện gì xảy ra?</summary>

Mũi xe nhô trước LiDAR 0.104 m, nên khi cổng cho dừng thì mũi xe đã chạm vật.
</details>

---

## V4. Parameter trong code {#params}

### V4.1. Tại sao cần

`decel` của bạn khác của tôi. Ghi cứng thì mỗi xe một bản code. Parameter đưa con số ra ngoài: đặt bằng YAML lúc khởi động, hoặc chỉnh khi đang chạy.

### V4.2. Hình dung

Parameter là **núm vặn** trên mặt máy. Khai báo là khoan lỗ gắn núm: có tên, giá trị đầu, giới hạn trái phải. Vặn quá giới hạn thì núm không nhúc nhích.

```mermaid
flowchart LR
    Y["YAML hoặc -p"] --> D["declare_parameter"]
    S["ros2 param set"] --> K{"đúng kiểu,<br/>trong khoảng?"}
    D --> K
    K -->|"không"| X["từ chối, nêu lý do"]
    K -->|"có"| C{"callback của bạn<br/>đồng ý?"}
    C -->|"không"| X
    C -->|"có"| A["áp dụng"]
```

### V4.3. Giải phẫu

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py:parameters"
```

| Dòng | Ý nghĩa |
|---|---|
| `declare_parameter(tên, mặc định, mô tả)` | Bắt buộc trước khi đọc. Giá trị từ YAML hoặc `-p` thắng giá trị mặc định |
| `FloatingPointRange` | Giới hạn. `rclpy` tự kiểm tra, kể cả `nan` cũng bị từ chối |
| `add_on_set_parameters_callback` | Hàm được hỏi **trước** khi giá trị đổi. Trả `successful=False` là từ chối |
| Đăng ký callback **trước** khi khai báo | Khi khai báo, `rclpy` cũng gọi callback với giá trị ban đầu. Nhờ vậy `self.p` luôn được điền ở đúng một chỗ |

Callback ở đây chặn một việc mà giới hạn số không diễn tả được: xe đang đứng trước vật cản mà ai đó giảm `margin` từ 0.25 xuống 0.05 thì xe sẽ **chồm tới 20 cm**. Nên lúc đang bị vật cản giữ lại thì không cho đổi.

### V4.4. Ví dụ từng bước

```text
$ ros2 param set /safety_gate margin 9.0
Setting parameter failed: Parameter margin out of range Min: 0.0, Max: 2.0, value: 9.0
$ ros2 param set /safety_gate margin 1
Setting parameter failed: Wrong parameter type, expected 'Type.DOUBLE' got 'Type.INTEGER'
$ ros2 param set /safety_gate margin 0.3
Set parameter successful
```

Khi xe đang đứng trước tường:

```text
$ ros2 param set /safety_gate margin 0.05
Setting parameter failed: not while an obstacle is near
```

Đặt giá trị sai trong YAML thì node **không khởi động**, và nói rõ vì sao:

```text
rclpy.exceptions.InvalidParameterValueException: ('Invalid parameter value (9.0) for parameter.
Reason: Parameter margin out of range Min: 0.0, Max: 2.0, value: 9.0', 'margin')
```

Đó là điều tốt: thà không chạy còn hơn chạy với số sai.

### V4.5. Lỗi và bẫy hay gặp

- **Đọc một lần trong `__init__` rồi thôi**: `ros2 param set` báo thành công mà không có tác dụng. Đây là trường hợp của `lidar_bridge` ở [C4.5](02_ros2_cli_from_zero.md#service).
- **Gõ sai tên tham số thì im lặng**: `-p marginn:=0.5` chạy bình thường với giá trị mặc định, không một dòng cảnh báo. Đã thử. Kiểm tra lại bằng `ros2 param get`.
- **Khai báo mặc định là `1` rồi đặt `0.5`**: kiểu suy từ giá trị mặc định, nên tham số này là số nguyên. Viết `1.0`.
- **Làm việc nặng trong callback của parameter**: nó cũng là callback, cả node đứng chờ.

### V4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao không dùng biến môi trường hoặc file JSON tự đọc?</summary>

Vẫn chạy, nhưng mất ba thứ có sẵn: xem và đổi khi đang chạy, giới hạn kèm mô tả, và launch file ghi đè cho từng robot.
</details>

<details markdown="1">
<summary markdown="span">2. Đăng ký callback sau khi khai báo thì hỏng chỗ nào?</summary>

Giá trị ban đầu từ YAML không đi qua callback. `self.p` rỗng, nhịp timer đầu tiên báo `KeyError: 'timeout'` và node chết.
</details>

---

## V5. Service: server và client {#service}

### V5.1. Tại sao cần

Người vận hành cần nút "giữ xe lại" và cần **biết chắc** lệnh đã được nhận. Topic không trả lời. Service thì có.

### V5.2. Hình dung

Service là quầy giao dịch: đưa phiếu, chờ, nhận kết quả. Chỉ có một quầy, và quầy phải trả lời nhanh.

```mermaid
sequenceDiagram
    participant C as hold (client)
    participant G as safety_gate (server)
    C->>G: data = true
    Note over G: held = True
    G-->>C: success = true, "stopped"
    Note over G: timer kế tiếp phát lệnh dừng
```

### V5.3. Giải phẫu

Phía server chỉ có hai phần: đăng ký ở `__init__` (`create_service(SetBool, "~/hold", self.on_hold)`) và callback:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/safety_gate.py:hold"
```

- `~/hold` nghĩa là "nằm dưới tên node này": tên đầy đủ là `/safety_gate/hold`. Repo C đặt `~/start`, `~/stop` cùng kiểu (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:150,151`).
- Callback nhận `response` rỗng, điền vào, rồi **phải `return` nó**.
- Kiểu `std_srvs/srv/SetBool` có sẵn. Chỉ tự định nghĩa kiểu mới khi không có kiểu nào hợp, xem [V6](#action).

Phía client, chương trình hỏi một lần rồi thoát:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/hold.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/hold.py:client"
```

`call_async` trả về ngay một **future**: phiếu hẹn, lúc đầu còn trống. `spin_until_future_complete` cho node nghe chuông tới khi phiếu được điền hoặc hết 2 s. Mọi lần chờ đều có hạn.

### V5.4. Ví dụ từng bước

```text
$ ros2 run my_robot hold on
stopped
$ ros2 run my_robot hold off
released
```

Tắt `safety_gate` rồi gọi lại, sau 2 s:

```text
$ ros2 run my_robot hold on
safety_gate is not running
$ echo $?
1
```

Mã thoát khác 0 để script khác biết là thất bại.

### V5.5. Lỗi và bẫy hay gặp

- **Quên `return response`**: node **chết** với một `TypeError` không có lời giải thích, ngay lần gọi đầu tiên. Client thì chờ tới hết hạn.
- **Dùng `client.call(...)` bên trong một callback**: node chờ chính mình và treo, không có log. Lý do và cách sửa đã chứng minh ở [mục 01.3](book/01_architecture_dds_tf2.md#executor). Trong callback, dùng `call_async` rồi `add_done_callback`.
- **Trạng thái giữ mất khi node khởi động lại**: `held` nằm trong bộ nhớ. Node chết rồi được launch bật lại thì `held` về `False` và xe có thể chạy tiếp. Đây là lý do phần mềm không thay được nút dừng khẩn.

### V5.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao "giữ xe" là service mà "tốc độ" là topic?</summary>

Giữ xe là việc hiếm, cần xác nhận. Tốc độ đổi liên tục, lệnh sau thay lệnh trước, mất một tin không sao.
</details>

<details markdown="1">
<summary markdown="span">2. Có nên làm "đi thẳng 2 m" thành service không?</summary>

Không. Service không báo được tiến độ, không hủy được, và callback sẽ chiếm node trong suốt lúc xe chạy. Đó là việc của action.
</details>

---

## V6. Action: việc dài, hủy được {#action}

### V6.1. Tại sao cần

"Đi thẳng 2 m" mất 10 giây. Trong lúc đó cần biết đi được bao nhiêu, cần hủy được, và cần một kết luận rõ ràng: xong, bị hủy, hay bỏ cuộc. Nav2 và MoveIt 2 đều nhận việc theo cách này, nên hiểu action ở đây là hiểu cách nói chuyện với chúng.

### V6.2. Hình dung

Action là **gọi xe công nghệ**: đặt chuyến, tài xế nhận hoặc từ chối, xem xe trên bản đồ, hủy được, cuối cùng có trạng thái chuyến đi.

```mermaid
stateDiagram-v2
    [*] --> Rejected: goal_callback trả REJECT
    [*] --> Executing: ACCEPT
    Executing --> Succeeded: succeed()
    Executing --> Aborted: abort()
    Executing --> Canceling: client xin hủy
    Canceling --> Canceled: canceled()
    Rejected --> [*]
    Succeeded --> [*]
    Aborted --> [*]
    Canceled --> [*]
```

### V6.3. Giải phẫu

**Định nghĩa kiểu.** Ba phần, ngăn bằng `---`: goal, result, feedback.

```text title="docs/scripts/my_robot_ws/src/my_robot_interfaces/action/DriveDistance.action"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_interfaces/action/DriveDistance.action"
```

File này được **sinh code** cho Python và C++ lúc build, việc mà package `ament_python` không làm được. Nên kiểu riêng luôn nằm trong một package `ament_cmake` riêng:

```cmake title="docs/scripts/my_robot_ws/src/my_robot_interfaces/CMakeLists.txt"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_interfaces/CMakeLists.txt"
```

`package.xml` của nó phải có dòng `<member_of_group>rosidl_interface_packages</member_of_group>`. Tên file viết hoa kiểu `DriveDistance`, tên trường viết thường.

**Server.** Khai báo và quyết định nhận việc:

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/drive_distance.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/drive_distance.py:init"


--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/drive_distance.py:goal"
```

**Thực hiện.** Hàm `execute` chạy suốt 10 giây, trái với luật "callback phải ngắn". Vì vậy node này cần nhiều thread: một thread chạy `execute`, thread khác vẫn nhận `/odom` và lệnh hủy.

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/drive_distance.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/drive_distance.py:execute"
```

Tốc độ lệnh là $\min(v_{goal},\ \sqrt{2\,a\,\ell})$, với $\ell$ (m) là quãng còn lại và $a=0.3$ m/s². Đây là công thức quãng phanh $v^2=2a\ell$ ở V3, đọc ngược: còn $\ell$ mét thì chạy nhanh nhất bao nhiêu để vẫn kịp dừng. Xe tự chậm dần khi gần tới.

Bốn lối ra khỏi vòng lặp: tới nơi, bị hủy, kẹt quá 3 s, tắt chương trình. Khối `finally` bảo đảm lối nào cũng qua lệnh dừng.

### V6.4. Ví dụ từng bước

```text
$ ros2 action send_goal -f /drive_distance my_robot_interfaces/action/DriveDistance '{distance: 0.3, speed: 0.2}'
Feedback:
    travelled: 0.2892047282512755
Result:
    travelled: 0.29493513880411903
Goal finished with status: SUCCEEDED
```

1. Bắt đầu giảm tốc khi $\sqrt{2\cdot0.3\,\ell}=0.2$, tức $\ell=0.2^2/0.6=0.067$ m cuối.
2. Dừng khi còn không quá 0.01 m: đi được 0.295 m, sai 5 mm, trong dung sai.

Xin tốc độ quá giới hạn thì bị từ chối ngay:

```text
$ ros2 action send_goal /drive_distance my_robot_interfaces/action/DriveDistance '{distance: 1.0, speed: 2.0}'
Goal was rejected.
```

Xin đi 9 m trong phòng có tường: cổng an toàn chặn, `drive_distance` thấy không tiến thêm được 1 cm trong 3 s thì bỏ cuộc:

```text
Result:
    travelled: 3.6219994401793634
Goal finished with status: ABORTED
```

Hai node không biết gì về nhau mà vẫn phối hợp đúng: mỗi node tự chịu trách nhiệm phần của mình.

### V6.5. Lỗi và bẫy hay gặp

- **Dùng `rclpy.spin(node)` một thread**: đã thử với đúng server này. Xin đi 0.3 m, `execute` chiếm thread duy nhất nên `/odom` không vào được. Server tưởng xe đứng yên, báo `travelled: 0.0` rồi bỏ cuộc sau 3 s. Trong khi đó xe **đã chạy 0.607 m**, gấp đôi yêu cầu.
- **Quên gọi `succeed()`, `canceled()` hoặc `abort()`**: `rclpy` ghi `Goal state not set, assuming aborted`.
- **Không kiểm tra `is_cancel_requested`**: client xin hủy, server đồng ý, xe vẫn chạy tiếp.
- **Ctrl+C lúc đang chạy**: ROS bị tắt trước khi `finally` kịp gửi lệnh dừng. Xe dừng nhờ lớp sau: cổng an toàn hết hạn 0.5 s. Đã thử: log chuyển sang `no fresh command`. Firmware repo A cũng có hạn 500 ms (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:38`). Muốn tự gửi được lệnh cuối thì tắt bộ bắt tín hiệu của ROS như repo C (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:553`).
- **`travelled` là khoảng cách đường thẳng tính từ điểm xuất phát**, theo odometry. Bánh trượt thì nó sai; sai bao nhiêu là chuyện của [Bước 5](book/01_diff_drive_odometry.md).

### V6.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao kiểm tra tốc độ trong `goal_callback` chứ không trong `execute`?</summary>

Từ chối sớm thì client biết ngay và xe chưa nhúc nhích. Kiểm tra trong `execute` là đã nhận việc rồi mới bỏ.
</details>

<details markdown="1">
<summary markdown="span">2. Gửi goal thứ hai khi goal đầu chưa xong thì sao?</summary>

`busy` đang là `True` nên bị từ chối. Nav2 chọn cách khác: goal mới thay goal cũ. Cả hai đều được, miễn là chọn có chủ ý.
</details>

<details markdown="1">
<summary markdown="span">3. Muốn xe giảm tốc êm hơn, sửa số nào? Đổi lại mất gì?</summary>

Giảm `DECEL`. Từ 0.3 xuống 0.15 thì đoạn giảm tốc dài gấp đôi (0.133 m với 0.2 m/s), chuyến đi lâu hơn.
</details>

---

## V7. Launch file, YAML và cài đặt {#launch}

### V7.1. Tại sao cần

Mở bốn terminal và gõ đúng bốn lệnh mỗi lần là nguồn của lỗi. Launch file ghi lại cách khởi động đúng, một lần cho mọi người.

### V7.2. Hình dung

Launch file là **bản phân vai**: diễn viên nào, mặc gì (tham số), đứng ở đâu (namespace), ngã thì có đứng dậy không (`respawn`).

```mermaid
flowchart LR
    A["name:=amr1"] --> L["robot.launch.py"]
    Y["config/robot.yaml"] --> L
    L --> G["/amr1/safety_gate"]
    L --> D["/amr1/drive_distance"]
    G -.->|"chết thì bật lại sau 1 s"| L
```

### V7.3. Giải phẫu

```python title="docs/scripts/my_robot_ws/src/my_robot/launch/robot.launch.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/launch/robot.launch.py"
```

```yaml title="docs/scripts/my_robot_ws/src/my_robot/config/robot.yaml"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/config/robot.yaml"
```

- `FindPackageShare` tìm thư mục đã cài. Không ghi đường dẫn kiểu `/home/ban/...`.
- `LaunchConfiguration("name")` là chỗ trống, được điền lúc chạy, không phải chuỗi. Cộng chuỗi với nó bằng `+` sẽ lỗi.
- `/**/safety_gate` khớp node này ở **mọi** namespace, tránh bẫy ở [C2.5](02_ros2_cli_from_zero.md#launch).
- `respawn=True`: tiến trình chết thì bật lại.

Launch và YAML chỉ được cài khi `setup.py` liệt kê chúng trong `data_files`. Quên là lỗi phổ biến nhất của package Python:

```python
("share/" + package_name + "/launch", glob("launch/*.launch.py")),
("share/" + package_name + "/config", glob("config/*.yaml")),
```

### V7.4. Ví dụ từng bước

```text
$ ros2 launch my_robot robot.launch.py name:=amr1
$ ros2 node list
/amr1/drive_distance
/amr1/safety_gate
$ ros2 param get /amr1/safety_gate margin
Double value is: 0.25
```

0.25 là số trong YAML, không phải 0.20 mặc định trong code: file đã được nạp, kể cả khi có namespace.

Giết node để thử `respawn`:

```text
[ERROR] [safety_gate-1]: process has died [pid 26150, exit code -9, ...]
[INFO] [safety_gate-1]: process started with pid [26219]
```

Ngay sau đó `ros2 node list` in `/amr1/safety_gate` **hai lần**: bản chết chưa kịp bị xóa khỏi danh sách. DDS chỉ coi một thành viên là đã đi khi quá hạn báo sống.

### V7.5. Lỗi và bẫy hay gặp

- **`file 'robot.launch.py' was not found`**: thiếu dòng `data_files`, hoặc thêm rồi mà chưa build lại.
- **YAML đúng mà không có tác dụng**: tên node ở tầng một không khớp. Luôn kiểm tra bằng `ros2 param get`.
- **`respawn` che lỗi**: node chết mỗi 2 giây mà nhìn qua vẫn "đang chạy". Tìm chữ `process has died` trong log.
- **Không thấy log của node**: thiếu `output="screen"`.

### V7.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Cổng an toàn chết giữa lúc xe chạy. Kể từng việc xảy ra trong 2 giây sau đó.</summary>

Không ai phát `/cmd_vel` nữa. Sau 0.5 s firmware tự dừng bánh. Sau 1 s launch bật lại node. Node mới chưa có lệnh và vòng quét nên phát lệnh dừng, tới khi nhận đủ cả hai thì xe chạy tiếp.
</details>

---

## V8. Test {#test}

### V8.1. Tại sao cần

Sửa một dòng trong cổng an toàn rồi thử bằng cách cho xe chạy vào tường là cách thử đắt nhất. Test chạy trong vài giây, trên máy không có robot, và chạy lại được mỗi lần sửa.

### V8.2. Hình dung

```mermaid
flowchart TB
    A["Logic thuần<br/>18 test, dưới 0.1 s, không cần ROS"] --> B["Node thật, thế giới giả<br/>8 test, 10 s"]
    B --> C["Robot giả, gõ tay<br/>vài phút"]
    C --> D["Robot thật<br/>kê bánh lên khỏi sàn trước"]
```

Tầng trên rẻ thì viết nhiều. Tầng dưới đắt thì chỉ thử thứ mà tầng trên không thấy được.

### V8.3. Giải phẫu

**Tầng logic** là `pytest` thường:

```python title="docs/scripts/my_robot_ws/src/my_robot/test/test_gate_logic.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/test/test_gate_logic.py"
```

Để ý `test_the_robot_stops_at_the_margin`: nó không chép lại công thức $v_{max}$, mà thay kết quả ngược vào điều kiện vật lý $v\,t_r+v^2/(2a)=s$. Test chép lại công thức thì sai giống hệt code.

**Tầng node** chạy node thật cạnh một node "thế giới" do test điều khiển. Phần khung:

```python title="docs/scripts/my_robot_ws/src/my_robot/test/test_nodes.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/test/test_nodes.py:fixture"
```

Và một test, đọc gần như câu chuyện:

```python title="docs/scripts/my_robot_ws/src/my_robot/test/test_nodes.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/test/test_nodes.py:gate"
```

`until(điều kiện)` chờ tới khi điều kiện đúng hoặc hết hạn. Đừng viết `sleep(1)` rồi mới kiểm tra: máy nhanh thì phí thời gian, máy chậm thì test lúc đỗ lúc trượt.

### V8.4. Ví dụ từng bước

Không cần ROS:

```bash
python3 -m pytest docs/scripts/my_robot_ws/src/my_robot/test/test_gate_logic.py
```

Trong workspace, cả hai tầng:

```bash
colcon test --packages-select my_robot && colcon test-result --all --verbose
```

```text
Summary: 26 tests, 0 errors, 0 failures, 0 skipped
```

**Một lỗi mà test tìm ra trong lúc viết trang này.** Bản đầu của `on_timer` phát lệnh trước rồi mới ghi `self.state`. Test chờ thấy lệnh bị giảm tốc rồi lập tức đổi `margin`, và thỉnh thoảng đổi được: trạng thái chưa kịp cập nhật. Lỗi chỉ hiện khi có nhiều thread, và không phải lần chạy nào cũng gặp. Cách sửa là đổi thứ tự hai dòng.

### V8.5. Lỗi và bẫy hay gặp

- **Test nói chuyện với robot thật**: cùng mạng, cùng `ROS_DOMAIN_ID`, test phát `/cmd_vel` và xe trong phòng chạy. File test đặt domain riêng ở những dòng đầu.
- **Hai test chạy song song trên cùng domain** nghe lẫn tin của nhau.
- **Test trượt một lần rồi đỗ**: đừng chạy lại cho qua. Thường là lỗi thứ tự thật, như ví dụ trên.

### V8.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Bạn đổi dấu y trong `clearance`, tức hành lang bị lật trái phải. Test nào bắt được?</summary>

Không test nào: hành lang đối xứng nên $|y|$ không đổi, và kết quả vẫn đúng. Không phải mọi thay đổi đều là lỗi.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao cần cả tầng node khi logic đã test kỹ?</summary>

Logic đúng mà nối dây sai thì vẫn hỏng: sai tên topic, sai QoS, quên kiểm tra tin cũ, sai thứ tự hai dòng. Những lỗi này không nằm trong hàm thuần.
</details>

---

## V9. Cùng node đó bằng C++ {#cpp}

### V9.1. Tại sao cần

Python đủ nhanh cho 20 Hz. Nhưng Nav2, `ros2_control` và phần lớn driver viết bằng C++, và chi phí mỗi node thấp hơn nhiều (đo ở [mục 01.8](book/01_architecture_dds_tf2.md#choose)). Đọc được C++ của ROS là đọc được phần còn lại của hệ thống.

### V9.2. Hình dung

Hai ngôn ngữ, cùng một bộ khung. Khác biệt đáng nhớ nhất là **ai giữ cho subscription sống**: ở Python node tự giữ, ở C++ thì bạn phải giữ.

```mermaid
flowchart LR
    C["create_subscription"] --> K{"cất ở đâu?"}
    K -->|"biến thành viên"| L["sống cùng node,<br/>callback được gọi"]
    K -->|"biến cục bộ"| D["bị hủy khi constructor xong,<br/>im lặng, không báo lỗi"]
```

| Ý | Python | C++ |
|---|---|---|
| Kế thừa | `class A(Node)` | `class A : public rclcpp::Node` |
| Nhận tin | `create_subscription(Twist, "x", self.f, qos)` | `create_subscription<Twist>("x", qos, std::bind(&A::f, this, _1))` |
| Timer | `create_timer(0.05, self.f)` | `create_wall_timer(50ms, std::bind(&A::f, this))` |
| Đồng hồ của timer | Đồng hồ ROS | Đồng hồ thật, không theo `use_sim_time` |
| Cảm biến | `qos_profile_sensor_data` | `rclcpp::SensorDataQoS()` |
| Cài chương trình | `entry_points` trong `setup.py` | `install(TARGETS ...)` trong `CMakeLists.txt` |

### V9.3. Giải phẫu

```cpp title="docs/scripts/my_robot_ws/src/my_robot_cpp/src/safety_gate.cpp"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_cpp/src/safety_gate.cpp:node"
```

- **`SharedPtr`** là con trỏ có đếm số người giữ. Người cuối buông tay thì vật bị hủy. Vì vậy subscription và timer phải cất vào **biến thành viên**: để trong biến cục bộ thì chúng chết ngay khi constructor kết thúc.
- **`std::bind(&SafetyGate::on_cmd, this, _1)`** đọc là: "gọi hàm `on_cmd` của **chính đối tượng này**, tham số thứ nhất để trống cho message".
- **`const Twist & msg`**: mượn message để đọc, không chép.
- Bản C++ rút gọn: không có service giữ xe và quy tắc đổi tham số.

```cmake title="docs/scripts/my_robot_ws/src/my_robot_cpp/CMakeLists.txt"
--8<-- "docs/scripts/my_robot_ws/src/my_robot_cpp/CMakeLists.txt"
```

### V9.4. Ví dụ từng bước

Tắt bản Python, chạy bản C++ với cùng YAML, rồi gửi lại goal 9 m:

```bash
ros2 run my_robot_cpp safety_gate --ros-args --params-file ~/ros2_ws/src/my_robot/config/robot.yaml
```

| | Python | C++ |
|---|---|---|
| Vị trí dừng trước tường | 3.622 m | 3.622 m |
| Nhịp `/cmd_vel` đo bằng `ros2 topic hz` | 20.00 Hz | 20.00 Hz |

Đổi ngôn ngữ mà `drive_distance` và robot không hay biết. Hợp đồng giữa các node là **topic và kiểu message**, không phải ngôn ngữ.

### V9.5. Lỗi và bẫy hay gặp

- **Callback không bao giờ được gọi, không báo lỗi**: quên cất `SharedPtr` vào biến thành viên.
- **`fatal error: sensor_msgs/msg/laser_scan.hpp: No such file or directory`** dù đã `find_package`: thiếu tên package trong `ament_target_dependencies`.
- **Biến chưa khởi tạo**: Python báo lỗi, C++ cho giá trị rác. Vì vậy `distance_ = 0.0` được viết rõ, và 0 nghĩa là chưa biết thì dừng.
- **Chạy cả hai bản cùng lúc**: hai publisher trên `/cmd_vel`, hai node trùng tên.

### V9.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Chạy trong Gazebo với `use_sim_time`, bấm tạm dừng. Hai bản khác nhau thế nào?</summary>

Timer của bản Python dừng theo đồng hồ mô phỏng. `create_wall_timer` của bản C++ vẫn chạy, và vì `/scan` đã ngừng nên nó phát lệnh dừng.
</details>

---

## V10. Bài tập: máy báo kẹt {#exercise}

Tự viết từ file trống, chưa mở đáp án. Đây là bài kiểm tra xem bạn đã nắm mẫu ở V2 chưa.

**Đề**: viết node `stuck_detector`.

1. Nghe `cmd_vel` (lệnh đã qua cổng) và `odom`.
2. Phát `~/stuck` kiểu `std_msgs/msg/Bool` ở 10 Hz.
3. Là `True` khi lệnh đòi chạy nhanh hơn 0.05 m/s mà `/odom` báo chậm hơn 0.02 m/s, **liên tục** quá 1 giây.
4. Ba ngưỡng là parameter.

**Tự chấm**:

- Chạy với robot giả: đang chạy thì phải là `False`.
- Tắt robot giả giữa chừng: chuyện gì xảy ra? Đó có phải điều bạn muốn không?
- `pytest` với `test_stuck_detector` phải đỗ.

<details markdown="1">
<summary markdown="span">Đáp án</summary>

```python title="docs/scripts/my_robot_ws/src/my_robot/my_robot/stuck_detector.py"
--8<-- "docs/scripts/my_robot_ws/src/my_robot/my_robot/stuck_detector.py"
```

Tắt robot giả thì `self.speed` giữ giá trị cuối. Đang chạy 0.2 m/s mà mất `/odom`, node vẫn tưởng xe chạy tốt và báo `False`. Sửa bằng cách ghi giờ nhận `/odom` và coi tin quá cũ là tốc độ 0, đúng như cổng an toàn làm với `/scan`.
</details>

## V11. Trước khi cho node chạy trên robot thật {#before-robot}

- [ ] Trạng thái đầu tiên là dừng, kể cả khi chưa nhận tin nào.
- [ ] Mỗi đầu vào đều có hạn. Rút dây từng cái một và xem node làm gì.
- [ ] `nan`, `inf`, mảng rỗng không làm node chết hoặc phát lệnh lạ.
- [ ] Giết node bằng `kill -9`: robot có tự dừng không, sau bao lâu?
- [ ] `ros2 topic info -v` trên từng topic: đúng số publisher, QoS khớp.
- [ ] Không có số nào ghi cứng mà xe khác sẽ khác.
- [ ] Lần chạy đầu: kê bánh lên khỏi sàn, tay đặt sẵn ở công tắc nguồn.

Đọc và phát **TF** trong code: xem [mục 01.6](book/01_architecture_dds_tf2.md#tf2). Node có vòng đời: [mục 01.4](book/01_architecture_dds_tf2.md#lifecycle).

## Nguồn

- Repo A: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/setup.py`, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro`, `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h`.
- Repo C: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py`.
- REP-103 (chiều trục): <https://www.ros.org/reps/rep-0103.html>, REP-117 (`nan`, `inf` trong khoảng cách): <https://www.ros.org/reps/rep-0117.html>.
- Tài liệu ROS 2 Humble, mục *Tutorials*: <https://docs.ros.org/en/humble/Tutorials.html>.
