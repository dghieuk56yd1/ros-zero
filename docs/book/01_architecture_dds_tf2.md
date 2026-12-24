# 01. Kiến trúc ROS 2, DDS và TF2

Phần nền cho mọi chương sau: message đi qua mạng thế nào, callback được chạy khi nào, và vị trí của mọi vật được biểu diễn, nối và nội suy ra sao.

!!! info "Mức kiểm chứng"
    - **Đã chạy**: [`se3_quaternion_slerp.py`](../scripts/se3_quaternion_slerp.py) và 24 test trong [`test_architecture_dds_tf2.py`](../scripts/test_architecture_dds_tf2.py). 12 test chạy trên thư viện thật của ROS 2 Humble (`rclpy` 3.3.22, `tf2` 0.25.24, Fast DDS), không phải bản mô phỏng.
    - **Đã chạy, không kèm code trong sách**: chương trình C++ đo thứ tự callback và số lần cấp phát của `rclcpp`; so `robot_state_publisher` với động học của repo C; ma trận QoS và hành vi lúc chạy trên Cyclone DDS.
    - **Chỉ đọc code**: firmware và node của ba repo.
    - **Chưa chạy**: RViz2, Gazebo, robot thật, kernel realtime.

```bash
pip install numpy pytest
python3 docs/scripts/se3_quaternion_slerp.py
python3 -m pytest -q docs/scripts/test_architecture_dds_tf2.py
```

**Phần kế thừa, không viết lại ở đây:**

| Đã có ở | Nội dung | Chương này thêm gì |
|---|---|---|
| [Động học vi sai, mục 1.3](01_diff_drive_odometry.md#13-odometry-theo-cung-tron) | Tích phân pose phẳng theo cung tròn | Chứng minh đó là trường hợp riêng của $\exp$ trên $SE(3)$ |
| [Động học vi sai, mục 1.4](01_diff_drive_odometry.md#14-lan-truyen-covariance) | Lan truyền covariance của $(x,y,\theta)$ | Không nhắc lại |
| [LiDAR, mục 3.4](03_lidar_deskew.md#stamps) | Mốc thời gian của scan, đồng bộ đồng hồ | Vì sao stamp sai làm TF2 báo lỗi extrapolation |
| [LiDAR, mục 3.5](03_lidar_deskew.md#deskew) | Dùng $\mathbf T_{OB}(t)$ để khử méo | TF2 lấy $\mathbf T_{OB}(t)$ ra bằng cách nào |
| [AMCL, mục 4.3.6](04_amcl.md#436-tu-am-hat-en-map-odom) | Tính `map → odom`, phát trước 0.5 s | Vị trí của cạnh này trong cây TF |

## 01.1. Từ callback đến dây mạng: RMW, DDS, RTPS {#rmw}

### 01.1.1. Tại sao cần

Hai node chạy trên hai máy phải tự tìm thấy nhau, thống nhất kiểu dữ liệu rồi trao đổi message, không có máy chủ trung tâm. Khi `ros2 topic list` không thấy topic của robot, lỗi nằm ở tầng này chứ không ở code của node.

### 01.1.2. Mental model

Mỗi tiến trình ROS 2 giống một người bước vào phòng họp. Người đó đọc to tên mình (**SPDP**), trao danh sách "tôi nói về chủ đề gì, muốn nghe chủ đề gì" cho từng người (**SEDP**), rồi mới nói chuyện (**RTPS user data**).

```mermaid
flowchart TB
    U["Code của bạn"] --> CL["rclcpp / rclpy<br/>node, executor, callback"]
    CL --> RCL["rcl<br/>phần chung viết bằng C"]
    RCL --> RMW["rmw<br/>giao diện chọn được DDS"]
    RMW --> F["rmw_fastrtps_cpp<br/>mặc định của Humble"]
    RMW --> C["rmw_cyclonedds_cpp"]
    F --> W["RTPS trên UDP<br/>hoặc shared memory"]
    C --> W
```

```mermaid
sequenceDiagram
    participant A as Participant A (publisher /scan)
    participant B as Participant B (subscription /scan)
    A->>B: SPDP multicast: tôi tồn tại, gọi tôi ở cổng 7410
    B->>A: SPDP multicast: tôi tồn tại, gọi tôi ở cổng 7412
    A->>B: SEDP: tôi có DataWriter rt/scan, kiểu LaserScan_, QoS ...
    B->>A: SEDP: tôi có DataReader rt/scan, kiểu LaserScan_, QoS ...
    Note over A,B: Trùng tên, trùng kiểu, QoS tương thích thì nối
    A->>B: DATA (seq 1), DATA (seq 2)
    A->>B: HEARTBEAT: tôi có seq 1 đến 2
    B->>A: ACKNACK: thiếu seq 2
    A->>B: DATA (seq 2) gửi lại
```

HEARTBEAT và ACKNACK chỉ có khi cả hai phía dùng `RELIABLE`.

### 01.1.3. Giải phẫu

**Ánh xạ khái niệm.** Các dòng "đã đo" lấy từ thử nghiệm thật với Fast DDS.

| ROS 2 | DDS | Ghi chú |
|---|---|---|
| `rclcpp::Context` | DomainParticipant | Hai node chung context dùng **chung** participant (đã đo: thêm node không mở thêm cổng) |
| Publisher, Subscription | DataWriter, DataReader | |
| Topic `/scan` | Topic `rt/scan` | Tiền tố `rt/` (đã đo) |
| Service `/go` | Hai topic `rq/goRequest`, `rr/goReply` | (đã đo) |
| `sensor_msgs/msg/LaserScan` | `sensor_msgs::msg::dds_::LaserScan_` | Khác kiểu thì không nối (đã đo tên) |
| `ROS_DOMAIN_ID` | Domain ID | Quyết định số cổng |

**Công thức cổng UDP.** Với $d$ là `ROS_DOMAIN_ID`, $i$ là số thứ tự participant trên máy (từ 0):

$$
\begin{aligned}
P_{\text{SPDP, multicast}}&=7400+250\,d &\qquad P_{\text{SPDP, unicast}}&=7400+250\,d+10+2i\\
P_{\text{data, multicast}}&=7400+250\,d+1 &\qquad P_{\text{data, unicast}}&=7400+250\,d+11+2i
\end{aligned}
$$

- $7400$ là cổng gốc, $250$ là khoảng cách giữa hai domain, $2$ là số cổng mỗi participant cần thêm.
- Cổng phải nhỏ hơn 65536, nên $d\le232$.
- Linux cấp cổng tạm từ 32768. Domain 101 dùng cổng 32650 trở lên, domain 102 dùng 32900 nên có thể đụng cổng tạm. Dùng $d\in[0,101]$ là an toàn.

**Chi phí discovery.** $n$ participant, mỗi cái có $e$ endpoint: mỗi participant phải nhận thông tin của $n-1$ participant kia, tổng cộng $n(n-1)e=O(n^2e)$ bản tin SEDP. Đội 40 robot của repo B dùng một node `sim_bridge` duy nhất nên không gặp vấn đề này (`_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:85`).

**Message lớn bị cắt.** Message $S$ byte đi qua mạng có phần tải mỗi gói $s\approx1472$ byte (MTU 1500 trừ header IP và UDP) cần $m=\lceil S/s\rceil$ gói. Nếu mỗi gói mất độc lập với xác suất $p$ và không gửi lại, message chỉ dùng được khi đủ mọi gói. Xác suất mất cả message là $P_{loss}$:

$$
\boxed{P_{loss}=1-(1-p)^m}
$$

**micro-ROS không phải DDS.** ESP32 của repo A nói giao thức XRCE-DDS với một agent, agent mới tạo participant thay cho nó. Vì vậy firmware phải tự khai `ROS_DOMAIN_ID` (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:167`), tự ping agent (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:312`) và tạo lại mọi entity khi agent khởi động lại (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:348`).

### 01.1.4. Ví dụ số

**Cổng của repo A**, $d=14$ (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:43`):

1. SPDP multicast: $7400+250\cdot14=10900$.
2. Participant đầu tiên trên laptop: $10910$ và $10911$.
3. Participant thứ hai: $10912$ và $10913$.

Đọc `/proc/net/udp` khi chạy hai context với Fast DDS trên domain 14 thấy đúng năm cổng này. Fast DDS không mở cổng data multicast 10901. Cyclone DDS mở 10900 và 10901, còn cổng unicast lấy từ dải cổng tạm, nên mở tường lửa theo công thức trên sẽ chặn mất Cyclone.

**Mất gói**, giả sử Wi-Fi mất $p=1\,\%$ số gói và dùng best effort:

| Message | $S$ | $m$ | $P_{loss}$ |
|---|---|---|---|
| `LaserScan` 360 tia, có intensity | khoảng 3 kB | 3 | 3.0 % |
| Ảnh nén (giả định) | 50 kB | 34 | 29 % |
| Ảnh thô 640×480 RGB | 921 600 byte | 627 | **99.8 %** |

Repo C gặp đúng hiện tượng này: nhật ký ghi ảnh thô làm nhận dạng chậm, cách sửa là dùng topic `compressed` và chỉ xử lý khung mới nhất (`_references/esp32-eye-in-hand-arm-ros2-humble/docs/nhat_ky.md:208`).

### 01.1.5. Bẫy hay gặp

- **Khác `ROS_DOMAIN_ID`**: hai máy không thấy nhau và không có thông báo lỗi nào.
- **Mạng chặn multicast** (Wi-Fi công ty, máy ảo, WSL2 ở chế độ NAT): SPDP không tới nơi. Ping được không có nghĩa là discovery chạy được.
- **Đặt domain trên 101**: chạy được lúc thử, thỉnh thoảng hỏng khi trùng cổng tạm.
- **Hai nhóm cùng phòng lab dùng domain 0**: robot nhận `/cmd_vel` của nhóm khác.

### 01.1.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Domain 5, participant thứ ba trên máy dùng hai cổng unicast nào?</summary>

$i=2$: $7400+1250+10+4=8664$ và $8665$.
</details>

<details markdown="1">
<summary markdown="span">2. Hai node trong cùng một tiến trình, cùng context, tạo ra mấy DomainParticipant?</summary>

Một. Participant gắn với context, không gắn với node. Hai node vẫn có endpoint riêng.
</details>

<details markdown="1">
<summary markdown="span">3. Mất gói 1 %. Vì sao scan vẫn dùng được còn ảnh thô gần như không bao giờ tới?</summary>

Message chỉ hợp lệ khi đủ mọi gói. Scan cần 3 gói, ảnh thô cần 627 gói, và $0.99^{627}\approx0.002$.
</details>

## 01.2. QoS: hợp đồng giữa publisher và subscription {#qos}

### 01.2.1. Tại sao cần

`/cmd_vel` cũ 200 ms thì nên bỏ, `/map` phát một lần thì node mở sau vẫn phải nhận được. Một cách truyền không phục vụ được cả hai. QoS cho mỗi topic một hợp đồng riêng. Chọn sai hợp đồng thì hai bên **không nối**, dù tên topic và kiểu đều đúng.

### 01.2.2. Mental model

Publisher **chào** (offered) một mức dịch vụ, subscription **đòi** (requested) một mức. DDS chỉ nối khi mức chào ít nhất bằng mức đòi, xét **từng** chính sách.

```mermaid
flowchart LR
    O["Publisher chào"] --> R{"reliability<br/>đủ?"}
    Q["Subscription đòi"] --> R
    R -->|có| D{"durability<br/>đủ?"}
    D -->|có| L{"deadline,<br/>liveliness đủ?"}
    L -->|có| OK["Nối"]
    R -->|không| X["Không nối,<br/>chỉ có một dòng WARN"]
    D -->|không| X
    L -->|không| X
```

### 01.2.3. Giải phẫu

| Chính sách | Ý nghĩa | Tham gia so khớp? |
|---|---|---|
| **Reliability** | `RELIABLE`: gửi lại đến khi được xác nhận. `BEST_EFFORT`: gửi một lần | Có |
| **Durability** | `TRANSIENT_LOCAL`: publisher giữ `depth` message cuối cho người đến sau. `VOLATILE`: không giữ | Có |
| **Deadline** $D$ | Hứa cứ mỗi $D$ giây có ít nhất một message | Có |
| **Liveliness**, lease $\Lambda$ | Hứa báo mình còn sống ít nhất mỗi $\Lambda$ giây | Có |
| **Lifespan** $\tau$ | Message già hơn $\tau$ giây bị bỏ | **Không** |
| **History**, `depth` | `KEEP_LAST`: hàng đợi dài `depth`. `KEEP_ALL`: giữ hết | **Không** |

**Ma trận tương thích**, chạy bằng `qos_check_compatible` của Humble, kết quả giống nhau trên Fast DDS và Cyclone DDS. Hàng là publisher, cột là subscription:

| Reliability | sub `BEST_EFFORT` | sub `RELIABLE` |
|---|---|---|
| pub `BEST_EFFORT` | nối | **không** |
| pub `RELIABLE` | nối | nối |

| Durability | sub `VOLATILE` | sub `TRANSIENT_LOCAL` |
|---|---|---|
| pub `VOLATILE` | nối | **không** |
| pub `TRANSIENT_LOCAL` | nối, nhưng không nhận message cũ | nối, nhận `depth` message cuối |

| Deadline (lease tương tự) | sub không đặt | sub 50 ms | sub 100 ms |
|---|---|---|---|
| pub không đặt | nối | **không** | **không** |
| pub 50 ms | nối | nối | nối |
| pub 100 ms | nối | **không** | nối |

| Liveliness | sub `AUTOMATIC` | sub `MANUAL_BY_TOPIC` |
|---|---|---|
| pub `AUTOMATIC` | nối | **không** |
| pub `MANUAL_BY_TOPIC` | nối | nối |

Quy tắc chung là một phép so: $\text{offered}\ge\text{requested}$. Với deadline và lease, "mạnh hơn" là **ngắn hơn**: $D_{pub}\le D_{sub}$. Không đặt tức là $D=\infty$.

```python title="docs/scripts/test_architecture_dds_tf2.py"
--8<-- "docs/scripts/test_architecture_dds_tf2.py:qos"
```

**Hàng đợi chịu được bao lâu.** Message đến với tần số $f$ (Hz), hàng đợi dài $n$. Callback bị chặn $T_b$ giây thì mất message khi

$$
f\,T_b>n\quad\Longleftrightarrow\quad T_b>\frac nf
$$

Ngược lại, hàng đợi đầy có message già tới $n/f$ giây. Với dữ liệu điều khiển, `depth` lớn là **trễ lớn** chứ không phải an toàn hơn.

**QoS thật trong ba repo:**

| Topic | QoS | Nguồn |
|---|---|---|
| `/odom`, `/tf` (ESP32) | reliable, chờ xác nhận tối đa 30 ms | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:180,192,212-216` |
| `/joint_states`, `/cmd_vel` (ESP32) | best effort | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:185,198` |
| `/scan` | reliable, volatile, depth 5 | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:91-96` |
| `map` (khám phá tự động) | reliable, transient local, depth 1 | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:188-190` |
| `/map`, marker tĩnh (repo B) | reliable, transient local, depth 1 | `_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:37,81-83` |
| `/robot_description` (repo C) | transient local, depth 1 | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/ibvs_node.py:137,138` |
| Ảnh, `/ultrasonic/range` (repo C) | `sensor_data`: best effort, depth 5 | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/arm_vision/yolo_tracker_node.py:85,86`, `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:145,146` |

Wi-Fi yếu làm `rcl_publish` của topic reliable chặn task micro-ROS tối đa 30 ms, gần bằng chu kỳ phát 33 ms. Repo A đã tách vòng PID sang task khác nên PID không bị ảnh hưởng.

### 01.2.4. Ví dụ số

1. `/odom` 30 Hz, `depth` 10: chịu được callback chặn $10/30=0.333$ s.
2. `/scan` 4.8 Hz, `depth` 5: chịu được $5/4.8=1.04$ s, nhưng khi nghẽn thì node xử lý scan cũ tới 1.04 s. Xe chạy 0.3 m/s đã đi được 31 cm.
3. Deadline 100 ms, publisher dừng hẳn 0.55 s. Thử thật: không có sự kiện nào khi message đến mỗi 50 ms, và 6 sự kiện `deadline` sau khi dừng.
4. Publisher phát "0", "1", "2", "3", "4" với `depth` 3, subscription mở sau 0.6 s. Kết quả đo:

| Publisher / subscription | Nhận được |
|---|---|
| transient local / transient local | 2, 3, 4 |
| transient local / volatile | không gì |
| volatile / volatile | không gì |
| volatile / transient local | không nối |
| transient local, lifespan 0.3 s / transient local | không gì, message đã hết hạn |

### 01.2.5. Bẫy hay gặp

- **Không nối mà không báo lỗi.** Chỉ có một dòng WARN: `New publisher discovered on topic 'a', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY`. Kiểm tra bằng `ros2 topic info -v <topic>`.
- **`create_subscription(..., 10)` là reliable.** Dùng nó cho topic best effort như `/joint_states` của repo A thì không bao giờ nhận được gì. `robot_state_publisher` tránh được vì nó subscribe best effort (đã đo).
- **Chỉ một phía transient local.** Cả hai phía phải đặt thì người đến sau mới nhận được message cũ.
- **Lifespan tính theo đồng hồ hai máy.** Lệch giờ có thể làm mọi message bị coi là hết hạn.
- **Tăng `depth` để "khỏi mất lệnh"** cho `/cmd_vel`: robot chạy theo lệnh cũ. Dùng `depth` 1 và watchdog, như repo A dừng xe sau 500 ms (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:38`).

### 01.2.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Publisher deadline 100 ms, subscription deadline 50 ms. Có nối không, vì sao?</summary>

Không. Subscription đòi có message mỗi 50 ms, publisher chỉ hứa mỗi 100 ms. Cần $D_{pub}\le D_{sub}$.
</details>

<details markdown="1">
<summary markdown="span">2. RViz mở sau không thấy bản đồ nhưng `ros2 topic hz /map` khi phát lại thì có. Sai ở đâu?</summary>

Một trong hai phía để durability là volatile. Trong RViz, đặt Durability Policy của Map display là Transient Local.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao lifespan không nằm trong ma trận tương thích?</summary>

Nó không phải lời hứa với phía kia. Nó chỉ quy định message nào bị vứt ở hàng đợi, nên không có gì để so.
</details>

## 01.3. Executor và callback group {#executor}

### 01.3.1. Tại sao cần

`rclpy.spin(node)` chạy mọi callback trên **một** thread. Một callback chậm làm trễ tất cả callback còn lại, còn callback đứng chờ kết quả của callback khác thì treo cả node. Executor và callback group quyết định cái gì được chạy song song.

### 01.3.2. Mental model

Executor là quầy có $T$ nhân viên (thread). Callback group là phòng: phòng `MutuallyExclusive` chỉ chứa một người một lúc, phòng `Reentrant` chứa bao nhiêu cũng được. Một callback chạy được khi **có nhân viên rảnh** và **phòng còn chỗ**.

```mermaid
flowchart TB
    W["wait set: ngủ đến khi có gì sẵn sàng"] --> C["Lấy danh sách callback sẵn sàng"]
    C --> P["Duyệt theo thứ tự:<br/>timer, subscription, service, client"]
    P --> G{"Group của nó<br/>đang rảnh?"}
    G -->|không| N["Bỏ qua, xét cái kế"]
    N --> P
    G -->|có| T["Giao cho một thread chạy"]
    T --> E["Xong: trả group lại"]
    E --> W
```

### 01.3.3. Giải phẫu

**Thứ tự trong một vòng.** Đo trên `rclcpp` của Humble, với 1 timer, 1 service, 1 client và 3 message cùng sẵn sàng, `SingleThreadedExecutor` chạy: timer, sub, service, sub, client, sub. Mỗi vòng, một subscription chỉ lấy **một** message, nên topic dày không chiếm hết executor nhưng topic đó tự nó bị dồn.

**Timer không bù nhịp.** Timer 10 ms, bị chặn một lần 100 ms trong 500 ms: đo được 41 lần gọi thay vì 50. Nhịp lỡ bị bỏ, không dồn lại.

**Starvation.** Trong một vòng, mỗi callback khác chạy nhiều nhất một lần. Với $C_j$ là thời gian chạy của callback $j$ và $T_{tm}$ là chu kỳ timer, khoảng cách lớn nhất giữa hai lần chạy timer trên executor một thread là

$$
\boxed{\Delta_{max}\le T_{tm}+\sum_{j\ne tm}C_j}
$$

**Deadlock.** Callback $A$ thuộc group $\mathcal G_A$ đang chạy và chặn thread để chờ callback $B$ thuộc $\mathcal G_B$.

**Mệnh đề 1.** Executor có $T$ thread, chỉ có $A$ đang chạy. $B$ chạy được khi và chỉ khi $T\ge2$ **và** ($\mathcal G_B\ne\mathcal G_A$ hoặc $\mathcal G_A$ là `Reentrant`).
*Chứng minh.* $A$ giữ một thread đến khi $B$ xong, nên $B$ cần thread thứ hai. $A$ cũng giữ $\mathcal G_A$. Nếu $\mathcal G_A$ là `MutuallyExclusive` và $B$ cùng group, luật của group cấm $B$ bắt đầu trước khi $A$ xong, mà $A$ lại chờ $B$: vòng chờ khép kín. Ngược lại, khi đủ hai điều kiện thì cả thread lẫn group đều rảnh cho $B$. ∎

Node không khai group thì mọi callback vào chung **một** group `MutuallyExclusive` mặc định. Vì vậy chỉ đổi sang `MultiThreadedExecutor` là chưa đủ.

### 01.3.4. Pseudocode và code

```text
loop:
    ready <- WAIT_SET(timers, subscriptions, services, clients)
    for each callback c in ready, in the order timer, subscription, service, client:
        if group(c) is MutuallyExclusive and busy: continue
        mark group(c) busy
        run c on a free thread; when it returns, mark group(c) free and wake the executor
```

Đoạn dưới tái hiện deadlock và chạy được với mọi tổ hợp thread, group:

```python title="docs/scripts/test_architecture_dds_tf2.py"
--8<-- "docs/scripts/test_architecture_dds_tf2.py:deadlock"
```

**Độ phức tạp**: mỗi vòng $O(k)$ với $k$ là số entity của executor. **Tham số**: số thread $T$ và cách chia group.

### 01.3.5. Ví dụ số

**Bảng deadlock**, đo thật, callback chờ tối đa 1 s:

| Thread | Group của client | Group của timer gọi nó | Kết quả |
|---|---|---|---|
| 1 | bất kỳ | bất kỳ | treo hết 1 s |
| 4 | mặc định | mặc định (cùng group) | **treo hết 1 s** |
| 4 | group riêng | mặc định | xong sau 2 ms |
| 4 | `Reentrant` chung | `Reentrant` chung | xong sau 2 ms |

**Bảng starvation**, đo thật: timer 50 Hz cạnh một callback chặn 200 ms, hai lần mỗi giây.

| Cấu hình | Khoảng cách lớn nhất của timer |
|---|---|
| 1 thread | 201 ms (cận trên: $20+200=220$ ms) |
| 4 thread, cùng group | 221 ms (cận trên cộng chút overhead), không khá hơn |
| 4 thread, group riêng, callback `sleep` | **20 ms** |
| 4 thread, group riêng, callback tính toán thuần Python | 36 ms, do GIL |

### 01.3.6. Bẫy hay gặp

- **Gọi service đồng bộ trong callback** rồi `spin` một thread: treo vĩnh viễn, không có log.
- **`await` cũng chưa đủ.** Trong `rclpy`, `await client.call_async(...)` trả lại thread nhưng **vẫn giữ group** cho đến khi callback xong. Client nằm chung group mặc định thì vẫn treo. Cho client một group riêng là chạy, kể cả với một thread (có test cho cả hai trường hợp).
- **`executor.shutdown()` không có `timeout_sec`** khi đang có callback treo: chính lệnh tắt cũng treo theo.
- **`Reentrant` cho nhanh**: hai bản của cùng một callback chạy đè nhau, phải tự khóa dữ liệu dùng chung.
- **Tính toán nặng bằng Python không nhanh hơn khi thêm thread** vì GIL. Chuyển sang C++ hoặc tiến trình khác.
- **Lệnh chặn nằm trong callback.** Repo A gọi `subprocess.call` ngay trong timer (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:314`), nên suốt lúc lưu bản đồ node không nhận `/tf` lẫn `/map`. Ngược lại, bridge LiDAR làm đúng: `recvfrom` chạy trên thread riêng, dữ liệu chung có khóa (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:113,124,133,145`).

### 01.3.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Đổi `rclpy.spin` sang `MultiThreadedExecutor(4)` mà node vẫn treo khi gọi service trong timer. Vì sao?</summary>

Timer và client cùng nằm trong group `MutuallyExclusive` mặc định. Thread thì rảnh nhưng group bị timer giữ. Tạo group riêng cho client.
</details>

<details markdown="1">
<summary markdown="span">2. Timer 100 Hz, một callback 30 ms và một callback 15 ms trên executor một thread. Khoảng cách xấu nhất?</summary>

$10+30+15=55$ ms.
</details>

<details markdown="1">
<summary markdown="span">3. Vì sao firmware repo A chỉ cần executor 1 handle?</summary>

Node trên ESP32 chỉ có một subscription là `/cmd_vel`; mọi publisher không cần executor. Số handle là kích thước mảng cấp phát sẵn (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:205`).
</details>

## 01.4. Lifecycle node và bộ nhớ cho realtime {#lifecycle}

### 01.4.1. Tại sao cần

Bật Nav2 khi chưa có bản đồ, hay mở driver tay máy khi chưa cắm USB, đều cần câu trả lời rõ ràng "node này đã sẵn sàng chưa". Lifecycle biến câu hỏi đó thành trạng thái đọc được. Trong vòng điều khiển, một lần cấp phát bộ nhớ chậm đủ làm lỡ chu kỳ, nên bộ nhớ phải xin trước khi vào trạng thái chạy.

### 01.4.2. Mental model

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure (cấp phát, mở cổng)
    Inactive --> Active: activate (bắt đầu phát, điều khiển)
    Active --> Inactive: deactivate (dừng, giữ tài nguyên)
    Inactive --> Unconfigured: cleanup (trả tài nguyên)
    Unconfigured --> Finalized: shutdown
    Inactive --> Finalized: shutdown
    Active --> Finalized: shutdown
    Unconfigured --> ErrorProcessing: configure trả ERROR
    Active --> ErrorProcessing: lỗi khi chạy
    ErrorProcessing --> Unconfigured: on_error trả SUCCESS
    ErrorProcessing --> Finalized: on_error trả FAILURE
    Finalized --> [*]
```

Giống máy bay: `configure` là kiểm tra trước khi bay, `activate` là cất cánh. Việc chậm và dễ lỗi làm dưới mặt đất.

### 01.4.3. Giải phẫu

| Callback `on_configure` trả về | `on_error` trả về | Trạng thái cuối (đã đo) |
|---|---|---|
| `SUCCESS` | không gọi | `inactive` |
| `FAILURE` | không gọi | `unconfigured` |
| `ERROR` | `SUCCESS` | `unconfigured` |
| `ERROR` | `FAILURE` | `finalized` |

Gọi `activate` khi còn `unconfigured` bị từ chối với `Transition is not registered`. Publisher kiểu lifecycle phát lúc `inactive` thì message bị bỏ **trong im lặng** (đã đo với `rclpy`).

**Trong các repo.** Repo A để `autostart` mặc định là true, `lifecycle_manager` tự kích hoạt chuỗi Nav2 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/launch/navigation.launch.py:167`). Driver của repo C chia việc đúng tinh thần này: `on_configure` mở cổng serial và chờ ESP32 khởi động 2 s, `on_activate` lấy vị trí thật làm lệnh đầu tiên, `on_deactivate` giữ tay đứng yên chứ không cắt PWM (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:135-201`).

**Vì sao cấp phát động phá realtime.** Chu kỳ điều khiển đúng hạn khi

$$
C_{calc}+J_{sched}+n\,c_{alloc}\le T
$$

$C_{calc}$ là thời gian tính, $J_{sched}$ là độ trễ của scheduler, $n$ là số lần cấp phát, $c_{alloc}$ là thời gian mỗi lần, $T$ là chu kỳ (đều tính bằng s). $c_{alloc}$ thường chỉ dưới 1 µs, nhưng khi phải lấy khóa của heap hoặc gặp page fault thì **không có cận trên đảm bảo**. Cách làm là đưa $n$ về 0 trong vòng chạy.

Đo trên `rclcpp` Humble với Fast DDS, tính cho cả tiến trình, mỗi lần phát và nhận một `String` 200 byte:

| Executor | Số `operator new` mỗi message |
|---|---|
| `SingleThreadedExecutor` | 11 |
| `MultiThreadedExecutor` (2 thread) | 11 |
| `StaticSingleThreadedExecutor` | 8 |

Kết luận: đường publish/subscribe mặc định của ROS 2 **không** phù hợp để đặt trong vòng realtime.

| Kỹ thuật | Ở đâu |
|---|---|
| Cấp phát hết ở `on_configure`, chỉ dùng lại ở `on_activate` | mọi node realtime |
| Message trỏ vào mảng tĩnh | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/microros_task.cpp:83-122` |
| Bộ đệm cố định, đọc không chặn | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:277-293` |
| `RealtimePublisher` với `trylock`: bận thì bỏ, không chờ | `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:261-267` |
| Vòng điều khiển là task riêng, nhịp bằng `vTaskDelayUntil` | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/control_task.cpp:91,286` |
| `mlockall`, `SCHED_FIFO`, group realtime chạy trên executor và thread riêng | `[Đề xuất mới - chưa có trong repo gốc]`, chưa chạy thử |

### 01.4.4. Ví dụ số

Vòng 50 Hz của repo C có $T=20$ ms (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml:3`). Giả sử $C_{calc}=0.5$ ms và 11 lần cấp phát:

1. Bình thường, $c_{alloc}=0.5$ µs: thêm 0.0055 ms, không đáng kể.
2. Một lần gặp page fault phải đọc đĩa, $c_{alloc}=10$ ms: tổng 10.5 ms, vẫn kịp ở 50 Hz.
3. Cùng sự cố ở vòng 1 kHz ($T=1$ ms): lỡ 10 chu kỳ liên tiếp.

Trung bình đẹp không nói lên điều gì; realtime xét **trường hợp xấu nhất**.

### 01.4.5. Bẫy hay gặp

- Mở cổng serial trong constructor: lỗi phần cứng thành lỗi tạo node, không thử lại được.
- Quên `activate`: node chạy, topic tồn tại, không có dữ liệu. Kiểm tra bằng `ros2 lifecycle get <node>`.
- In log trong vòng realtime. `read()` của repo C dùng `RCLCPP_ERROR_THROTTLE` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_hardware/src/arm_serial_hardware.cpp:284`): chỉ chạy khi lỗi nên chấp nhận được ở 50 Hz, nhưng không nên giữ ở 1 kHz.
- `std::vector::push_back`, `std::string` nối chuỗi, `make_shared` trong `update()`: đều có thể cấp phát.

### 01.4.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. `on_configure` không mở được cổng USB. Nên trả `FAILURE` hay `ERROR`?</summary>

`FAILURE` nếu muốn thử lại: node về `unconfigured` ngay. `ERROR` đi qua `on_error` trước, dùng khi cần dọn tài nguyên đang mở dở. Repo C trả `ERROR`.
</details>

<details markdown="1">
<summary markdown="span">2. Vì sao `trylock` rồi bỏ message lại đúng trong vòng điều khiển?</summary>

Chờ khóa có thời gian không giới hạn. Mất một mẫu khoảng cách vô hại, lỡ chu kỳ điều khiển thì không.
</details>

## 01.5. Hình học không gian: $SO(3)$, $SE(3)$, quaternion {#geometry}

### 01.5.1. Tại sao cần

Camera nhìn thấy chai ở tọa độ của camera, kẹp cần tọa độ của đế. Muốn đổi qua lại phải biểu diễn được hướng, ghép được các phép biến đổi, và nội suy được giữa hai tư thế. Góc Euler dễ đọc nhưng hỏng ở cả hai việc sau.

### 01.5.2. Mental model

- **Ma trận quay** $\mathbf R_{AB}$: ba cột là ba trục của $B$ nhìn từ $A$.
- **Rotation vector** $\boldsymbol\theta$: một trục và một góc, "xoay tay lái quanh trục này".
- **Quaternion** $q$: cùng trục và góc đó, nhưng lưu $\sin$ và $\cos$ của **nửa** góc.
- **$\exp$ / $\log$**: cầu nối giữa "vận tốc trong một giây" và "tư thế sau một giây".

```mermaid
flowchart LR
    W["Rotation vector θ<br/>3 số, so(3)"] -->|"exp: Rodrigues"| R["Ma trận R<br/>9 số, SO(3)"]
    R -->|log| W
    W -->|"exp nửa góc"| Q["Quaternion q<br/>4 số, |q| = 1"]
    Q -->|"q và −q cùng một R"| R
    E["Roll, pitch, yaw<br/>3 số"] -->|"Rz Ry Rx"| R
    R -->|"kẹt ở pitch = ±90°"| E
```

### 01.5.3. Giải phẫu

**Ký hiệu.** $\mathbf T_{AB}$ đưa tọa độ từ $B$ sang $A$, giống [mục 3.1 của chương LiDAR](03_lidar_deskew.md#31-ky-hieu-frame-va-tham-so). Độ dài tính bằng m, góc bằng rad. Quaternion viết $q=(\mathbf q_v,q_w)=(x,y,z,w)$ như `geometry_msgs/Quaternion`.

**Bước 1. $SO(3)$ và $SE(3)$.**

$$
SO(3)=\{\mathbf R\in\mathbb R^{3\times3}:\mathbf R^\top\mathbf R=\mathbf I,\ \det\mathbf R=1\},\qquad
\mathbf T_{AB}=\begin{bmatrix}\mathbf R_{AB}&\mathbf p_{AB}\\ \mathbf 0^\top&1\end{bmatrix}\in SE(3)
$$

$\mathbf p_{AB}$ là gốc của $B$ trong $A$. $\mathbf R^\top\mathbf R=\mathbf I$ nói ba cột dài 1 và vuông góc nhau; $\det=1$ loại phép soi gương. Từ $\mathbf p_A=\mathbf R\mathbf p_B+\mathbf p$ giải ra $\mathbf p_B=\mathbf R^\top\mathbf p_A-\mathbf R^\top\mathbf p$, nên

$$
\mathbf T_{AB}^{-1}=\mathbf T_{BA}=\begin{bmatrix}\mathbf R^\top&-\mathbf R^\top\mathbf p\\ \mathbf 0^\top&1\end{bmatrix},\qquad \mathbf T_{AC}=\mathbf T_{AB}\,\mathbf T_{BC}
$$

**Bước 2. Tích có hướng thành ma trận.** Với $\boldsymbol\omega=(\omega_1,\omega_2,\omega_3)$:

$$
[\boldsymbol\omega]_\times=\begin{bmatrix}0&-\omega_3&\omega_2\\ \omega_3&0&-\omega_1\\ -\omega_2&\omega_1&0\end{bmatrix},\qquad [\boldsymbol\omega]_\times\mathbf p=\boldsymbol\omega\times\mathbf p
$$

Tập các ma trận phản đối xứng này là đại số Lie $\mathfrak{so}(3)$. Đạo hàm $\mathbf R\mathbf R^\top=\mathbf I$ cho $\dot{\mathbf R}\mathbf R^\top=-(\dot{\mathbf R}\mathbf R^\top)^\top$: vận tốc của một phép quay **luôn** là ma trận phản đối xứng, tức $\dot{\mathbf R}=[\boldsymbol\omega]_\times\mathbf R$.

**Bước 3. Rodrigues.** Quay quanh trục đơn vị $\mathbf u$ với tốc độ 1 rad/s: $\dot{\mathbf p}=\mathbf K\mathbf p$, $\mathbf K=[\mathbf u]_\times$. Nghiệm sau $\theta$ giây là $e^{\theta\mathbf K}\mathbf p(0)$. Cần tính chuỗi

$$
e^{\theta\mathbf K}=\mathbf I+\theta\mathbf K+\frac{\theta^2}{2!}\mathbf K^2+\frac{\theta^3}{3!}\mathbf K^3+\cdots
$$

Theo công thức tích có hướng kép, $\mathbf K^2\mathbf p=\mathbf u\times(\mathbf u\times\mathbf p)=\mathbf u(\mathbf u\cdot\mathbf p)-\mathbf p$. Nhân thêm $\mathbf u\times$: $\mathbf K^3\mathbf p=-\mathbf u\times\mathbf p$, tức $\mathbf K^3=-\mathbf K$. Vậy mọi lũy thừa lẻ là $\pm\mathbf K$, mọi lũy thừa chẵn là $\pm\mathbf K^2$. Gom lại:

$$
e^{\theta\mathbf K}=\mathbf I+\underbrace{\Big(\theta-\frac{\theta^3}{3!}+\cdots\Big)}_{\sin\theta}\mathbf K+\underbrace{\Big(\frac{\theta^2}{2!}-\frac{\theta^4}{4!}+\cdots\Big)}_{1-\cos\theta}\mathbf K^2
$$

$$
\boxed{\mathbf R=\mathbf I+\sin\theta\,\mathbf K+(1-\cos\theta)\,\mathbf K^2}
$$

**Bước 4. Log.** $\mathbf K$ có vết 0, $\mathbf K^2$ có vết $-2$, nên $\operatorname{tr}\mathbf R=1+2\cos\theta$. $\mathbf K$ phản đối xứng, $\mathbf K^2$ đối xứng, nên $\mathbf R-\mathbf R^\top=2\sin\theta\,\mathbf K$. Suy ra $\theta$ và $\mathbf u$. Công thức chia cho $\sin\theta$, nên **hỏng ở $\theta=\pi$**. Code của sách đi qua quaternion để tránh. Bản của repo C dùng thẳng công thức này (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/arm_ibvs/kinematics.py:24-31`): sai tại 180° (có test), nhưng repo chỉ gọi nó cho góc cỡ $10^{-6}$ rad nên vẫn đúng ở chỗ dùng.

**Bước 5. $\mathfrak{se}(3)$ và exp map.** Twist $\boldsymbol\xi=(\mathbf v,\boldsymbol\theta)$ gồm tịnh tiến (m) và quay (rad) trong một đơn vị thời gian, cùng thứ tự với `geometry_msgs/Twist`. Đặt $\boldsymbol\Omega=[\boldsymbol\theta]_\times$, $\theta=\|\boldsymbol\theta\|$:

$$
\hat{\boldsymbol\xi}=\begin{bmatrix}\boldsymbol\Omega&\mathbf v\\ \mathbf 0^\top&0\end{bmatrix},\qquad
\hat{\boldsymbol\xi}^{\,k}=\begin{bmatrix}\boldsymbol\Omega^k&\boldsymbol\Omega^{k-1}\mathbf v\\ \mathbf 0^\top&0\end{bmatrix}\ (k\ge1)
$$

Cộng chuỗi: góc trên trái là Rodrigues, cột phải là $\big(\sum_{k\ge0}\frac{\boldsymbol\Omega^k}{(k+1)!}\big)\mathbf v$. Dùng $\boldsymbol\Omega^3=-\theta^2\boldsymbol\Omega$ như bước 3:

$$
\boxed{\exp\hat{\boldsymbol\xi}=\begin{bmatrix}e^{\boldsymbol\Omega}&\mathbf V\mathbf v\\ \mathbf 0^\top&1\end{bmatrix},\quad
\mathbf V=\mathbf I+\frac{1-\cos\theta}{\theta^2}\boldsymbol\Omega+\frac{\theta-\sin\theta}{\theta^3}\boldsymbol\Omega^2}
$$

$\mathbf V$ trả lời câu hỏi "vừa đi vừa quay thì đến đâu". Với xe trên mặt phẳng, $\mathbf v=(\Delta s,0,0)$ và $\boldsymbol\theta=(0,0,\Delta\theta)$:

$$
\mathbf V\mathbf v=\Delta s\Big(\frac{\sin\Delta\theta}{\Delta\theta},\ \frac{1-\cos\Delta\theta}{\Delta\theta},\ 0\Big)
$$

Đây đúng là công thức cung tròn của [mục 1.3.2](01_diff_drive_odometry.md#132-mo-hinh-toan-va-dan-xuat) với $\theta_k=0$. Log: $\boldsymbol\theta=\log\mathbf R$, $\mathbf v=\mathbf V^{-1}\mathbf p$.

**Bước 6. Góc Euler và gimbal lock.** URDF và REP 103 dùng roll $\phi$, pitch $\vartheta$, yaw $\psi$ theo thứ tự

$$
\mathbf R=\mathbf R_z(\psi)\,\mathbf R_y(\vartheta)\,\mathbf R_x(\phi)
$$

Tại $\vartheta=\frac\pi2$, $\mathbf R_y$ đưa trục $x$ thành $-z$: quay quanh $z$ sau đó cũng là quay ngược quanh $x$ trước đó. Vì vậy $\mathbf R_z(\psi)\mathbf R_y(\frac\pi2)=\mathbf R_y(\frac\pi2)\mathbf R_x(-\psi)$ và

$$
\mathbf R=\mathbf R_y(\tfrac\pi2)\,\mathbf R_x(\phi-\psi)
$$

Chỉ còn **hiệu** $\phi-\psi$: hai góc cùng xoay quanh một trục, mất một bậc tự do. Về vận tốc, trong frame cố định:

$$
\boldsymbol\omega=\mathbf B\begin{bmatrix}\dot\phi\\ \dot\vartheta\\ \dot\psi\end{bmatrix},\qquad
\mathbf B=\begin{bmatrix}\cos\vartheta\cos\psi&-\sin\psi&0\\ \cos\vartheta\sin\psi&\cos\psi&0\\ -\sin\vartheta&0&1\end{bmatrix},\qquad \det\mathbf B=\cos\vartheta
$$

Ba cột là ba trục quay nhìn từ frame cố định: $\mathbf R_z\mathbf R_y\hat{\mathbf x}$, $\mathbf R_z\hat{\mathbf y}$, $\hat{\mathbf z}$. Gần 90°, $\mathbf B^{-1}$ nổ như $1/\cos\vartheta$. Vật vẫn quay bình thường; chỉ **bộ tọa độ** hỏng.

**Bước 7. Unit quaternion.**

$$
q=\Big(\mathbf u\sin\frac\theta2,\ \cos\frac\theta2\Big),\qquad
a\otimes b=\big(a_w\mathbf b_v+b_w\mathbf a_v+\mathbf a_v\times\mathbf b_v,\ \ a_wb_w-\mathbf a_v\cdot\mathbf b_v\big)
$$

Liên hợp $q^*=(-\mathbf q_v,q_w)$ là phép quay ngược. Quay vector: $\mathbf p'=q\otimes(\mathbf p,0)\otimes q^*$. Khai triển với $s=\sin\frac\theta2$, $c=\cos\frac\theta2$:

$$
\mathbf p'=(c^2-s^2)\,\mathbf p+2s^2(\mathbf u\cdot\mathbf p)\,\mathbf u+2cs\,\mathbf u\times\mathbf p
=\cos\theta\,\mathbf p+(1-\cos\theta)(\mathbf u\cdot\mathbf p)\,\mathbf u+\sin\theta\,\mathbf u\times\mathbf p
$$

Thay $\mathbf K^2\mathbf p=\mathbf u(\mathbf u\cdot\mathbf p)-\mathbf p$ vào Rodrigues ra đúng vế phải. ∎ Nửa góc xuất hiện vì $q$ được nhân **hai lần**. Cũng vì thế $q$ và $-q$ cho cùng một phép quay (double cover).

**Bước 8. Đạo hàm quaternion.** Trong $dt$, thân quay thêm $\boldsymbol\omega_Bdt$: $q(t+dt)=q\otimes(\frac12\boldsymbol\omega_Bdt,\ 1)$. Trừ $q$, chia $dt$:

$$
\boxed{\dot q=\tfrac12\,q\otimes(\boldsymbol\omega_B,0)=\tfrac12\,(\boldsymbol\omega_A,0)\otimes q}
$$

$\boldsymbol\omega_B$ đo trong thân (gyro), $\boldsymbol\omega_A=\mathbf R\boldsymbol\omega_B$ trong frame cố định. Khi $\boldsymbol\omega_B$ không đổi trong $\Delta t$, nghiệm chính xác là $q(t+\Delta t)=q(t)\otimes\big(\hat{\boldsymbol\omega}\sin\frac{\|\boldsymbol\omega\|\Delta t}2,\ \cos\frac{\|\boldsymbol\omega\|\Delta t}2\big)$.

**Bước 9. SLERP.** Tìm $q(s)=\alpha q_0+\beta q_1$ nằm trên mặt cầu, cách $q_0$ một góc $s\Omega$, với $\cos\Omega=q_0\cdot q_1$. Nhân vô hướng với $q_0$ và $q_1$:

$$
\alpha+\beta\cos\Omega=\cos s\Omega,\qquad \alpha\cos\Omega+\beta=\cos(1-s)\Omega
$$

Giải hệ này:

$$
\boxed{q(s)=\frac{\sin(1-s)\Omega}{\sin\Omega}\,q_0+\frac{\sin s\Omega}{\sin\Omega}\,q_1}
$$

Góc quay thật là $2s\Omega$, tăng đều theo $s$. Nếu $q_0\cdot q_1<0$ thì đổi dấu $q_1$ trước, nếu không sẽ đi vòng đường dài. SLERP trùng với $\mathbf R_0\exp\big(s\log(\mathbf R_0^\top\mathbf R_1)\big)$ (có test).

### 01.5.4. Pseudocode và code

```text
function SLERP(q0, q1, s):
    c <- dot(q0, q1)
    if c < 0:  q1 <- -q1;  c <- -c          # shorter arc
    if c close to 1:  return normalize((1-s) q0 + s q1)
    W <- acos(c)
    return (sin((1-s) W) q0 + sin(s W) q1) / sin(W)
```

=== "exp / log SO(3)"

    ```python title="docs/scripts/se3_quaternion_slerp.py"
    --8<-- "docs/scripts/se3_quaternion_slerp.py:so3"
    ```

=== "exp / log SE(3)"

    ```python title="docs/scripts/se3_quaternion_slerp.py"
    --8<-- "docs/scripts/se3_quaternion_slerp.py:se3"
    ```

=== "Góc Euler"

    ```python title="docs/scripts/se3_quaternion_slerp.py"
    --8<-- "docs/scripts/se3_quaternion_slerp.py:euler"
    ```

=== "Quaternion, SLERP"

    ```python title="docs/scripts/se3_quaternion_slerp.py"
    --8<-- "docs/scripts/se3_quaternion_slerp.py:quat"
    ```

**Độ phức tạp**: mọi hàm $O(1)$.

| Cách biểu diễn | Số phần tử | Ghép hai phép quay | Nội suy | Điểm hỏng |
|---|---|---|---|---|
| Ma trận | 9 | 27 phép nhân | không trực tiếp | sai số làm mất trực giao |
| Quaternion | 4 | 16 phép nhân | SLERP | $q\equiv-q$, phải chuẩn hóa |
| Euler | 3 | phải đổi sang dạng khác | sai đường | gimbal lock |
| Rotation vector | 3 | phải đổi sang dạng khác | tốt cho sai số nhỏ | nhảy ở $\theta=\pi$ |

**Tham số**: ngưỡng Taylor $\theta<10^{-6}$ và ngưỡng $c>1-10^{-9}$ của SLERP. Đặt quá lớn thì mất chính xác, quá nhỏ thì chia cho số gần 0.

### 01.5.5. Ví dụ số

**a) Rodrigues.** $\boldsymbol\theta=(0,0,\frac\pi2)$, $\mathbf K=[\hat{\mathbf z}]_\times$, $\sin=1$, $1-\cos=1$:

$$
\mathbf R=\mathbf I+\begin{bmatrix}0&-1&0\\1&0&0\\0&0&0\end{bmatrix}+\begin{bmatrix}-1&0&0\\0&-1&0\\0&0&0\end{bmatrix}=\begin{bmatrix}0&-1&0\\1&0&0\\0&0&1\end{bmatrix}
$$

**b) $\exp$ trên $SE(3)$.** Xe repo A chạy $0.4$ m/s, quay $3$ rad/s, leo $0.1$ m/s trong $0.5$ s: $\boldsymbol\xi=(0.2,0,0.05,0,0,1.5)$.

1. $\frac{\sin1.5}{1.5}=0.6650$, nên $x=0.2\cdot0.6650=0.1330$ m.
2. $\frac{1-\cos1.5}{1.5}=0.6195$, nên $y=0.2\cdot0.6195=0.1239$ m.
3. $z=0.05$ m, yaw $=1.5$ rad. Cộng thẳng $\mathbf v$ mà quên $\mathbf V$ sẽ ra $(0.2,0,0.05)$: sai 14 cm.

**c) Gimbal lock.** $(\phi,\psi)=(0.4,\,0.1)$ và $(0.7,\,0.4)$ tại pitch 90° cho cùng một $\mathbf R$ (lệch $10^{-16}$) vì cùng hiệu 0.3. Vật quay 1 rad/s quanh $x$ thì $\dot\phi$ phải là:

| Pitch | 0° | 60° | 85° | 89° | 89.9° |
|---|---|---|---|---|---|
| $\dot\phi$ (rad/s) | 1.0 | 2.0 | 11.5 | 57.3 | 573 |

**d) Nhân quaternion.** $q_z=(0,0,0.7071,0.7071)$, $q_x=(0.7071,0,0,0.7071)$ (đều 90°):

- $q_z\otimes q_x$: phần $w=0.5-0=0.5$; phần vector $0.7071\,(0.7071,0,0)+0.7071\,(0,0,0.7071)+(0,0.5,0)=(0.5,0.5,0.5)$.
- $q_x\otimes q_z=(0.5,-0.5,0.5,0.5)$: đổi thứ tự ra phép quay khác.

**e) SLERP qua mốc 180°.** Yaw 170° và −170°. Trung bình cộng hai góc cho 0°, ngược hẳn hướng đúng. $q_0\cdot q_1=-0.985<0$ nên đổi dấu, SLERP(0.5) cho **180°**.

**f) SLERP và nội suy thẳng rồi chuẩn hóa (nlerp)**, từ 0° đến 120°: tại $s=0.25$ SLERP cho 30.000°, nlerp cho 27.796°. Lấy trung bình hai **ma trận** cho $\det=0.25$: không còn là phép quay.

**g) Tích phân gyro** 3 rad/s, 50 Hz, 60 s. Euler ($q\leftarrow q+\dot q\,\Delta t$): lệch 3.09° và $\|q\|$ phình lên 3.86. Công thức chính xác: lệch dưới $10^{-12}$ độ.

### 01.5.6. Bẫy hay gặp

- **Thứ tự phần tử.** ROS và `tf2`: $(x,y,z,w)$. MuJoCo và constructor của Eigen: $(w,x,y,z)$. Repo B gán đúng thứ tự khi chuyển `xquat` sang TF (`_references/sorting-robot-sim/ros2_ws/src/sorting_bridge/sorting_bridge/sim_bridge.py:148-150`).
- **So hai quaternion bằng hiệu từng phần tử**: $q$ và $-q$ trông rất khác nhau. So bằng $|q_0\cdot q_1|$.
- **Nội suy hoặc lọc góc Euler**: nhảy ở ±180° và hỏng gần pitch ±90°.
- **`rpy` trong URDF** là $\mathbf R_z\mathbf R_y\mathbf R_x$. Hiểu ngược thứ tự ra frame camera sai.
- **Nhân chuỗi ma trận hàng nghìn lần không trực giao hóa lại**: $\mathbf R$ co giãn dần.

### 01.5.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Quaternion của phép quay 180° quanh trục y?</summary>

$(0,\sin90°,0,\cos90°)=(0,1,0,0)$.
</details>

<details markdown="1">
<summary markdown="span">2. $\mathbf R_{AB}$ và $\mathbf R_{BC}$ đã biết. Viết $\mathbf R_{CA}$.</summary>

$\mathbf R_{CA}=(\mathbf R_{AB}\mathbf R_{BC})^\top=\mathbf R_{BC}^\top\mathbf R_{AB}^\top$.
</details>

<details markdown="1">
<summary markdown="span">3. Gimbal lock có phải là robot bị kẹt cơ khí không?</summary>

Không. Đó là chỗ hỏng của bộ ba góc roll, pitch, yaw. Cùng tư thế đó viết bằng ma trận hay quaternion hoàn toàn bình thường. Cơ cấu gimbal ba vòng thật thì mất một trục thật.
</details>

<details markdown="1">
<summary markdown="span">4. Vì sao phải đổi dấu $q_1$ khi tích vô hướng âm?</summary>

$q_1$ và $-q_1$ là cùng một hướng, nhưng một cái nằm gần $q_0$ hơn trên mặt cầu. Không đổi dấu thì SLERP đi cung dài, vật xoay ngược gần hết một vòng.
</details>

## 01.6. TF2: đại số cây và nội suy theo thời gian {#tf2}

### 01.6.1. Tại sao cần

Scan đo lúc 10.000 s, odometry phát lúc 9.990 s và 10.023 s, bản đồ sửa lúc 9.800 s. Muốn đặt một tia lên bản đồ phải ghép ba phép biến đổi **tại cùng một thời điểm** mà không phép nào được đo đúng lúc đó. `tf2::BufferCore` lo hai việc: đi trên cây, và lấy từng cạnh tại đúng thời điểm yêu cầu.

### 01.6.2. Mental model

Mỗi frame con giữ **một** cuốn sổ ghi "tôi ở đâu so với cha, lúc mấy giờ", dài 10 s. Hỏi tại một thời điểm nằm giữa hai dòng thì tf2 nội suy. Hỏi sau dòng cuối hoặc trước dòng đầu thì tf2 **từ chối** chứ không đoán. Lời từ chối đó là lỗi extrapolation.

```mermaid
flowchart TB
    map -->|"AMCL, thưa"| odom
    odom -->|"ESP32, 30 Hz"| bf["base_footprint"]
    bf -->|"static"| bl["base_link"]
    bl -->|"static"| lf["laser_frame"]
    bl -->|"/joint_states"| lw["left_wheel_link"]
    bl -->|"/joint_states"| rw["right_wheel_link"]
```

```mermaid
flowchart LR
    P["Trước mẫu cũ nhất<br/>→ lỗi into the past"] --- O["Mẫu cũ nhất<br/>t_old"] --- M["Trong khoảng<br/>→ nội suy, OK"] --- N["Mẫu mới nhất<br/>t_new"] --- F["Sau mẫu mới nhất<br/>→ lỗi into the future"]
```

### 01.6.3. Giải phẫu

**Đại số cây.** Mỗi frame trừ gốc có đúng một cha, nên giữa hai frame bất kỳ có đúng một đường. `TransformStamped` có `frame_id` là cha $P$, `child_frame_id` là con $C$, chứa $\mathbf T_{PC}$: tư thế của con trong cha. Gọi $G$ là tổ tiên chung gần nhất của `target` $A$ và `source` $S$:

$$
\boxed{\mathbf T_{AS}(t)=\mathbf T_{GA}(t)^{-1}\;\mathbf T_{GS}(t)},\qquad
\mathbf T_{GS}(t)=\prod_{\text{từ }G\text{ xuống }S}\mathbf T_{P_iC_i}(t)
$$

`lookup_transform(target, source, time)` trả về $\mathbf T_{\text{target},\text{source}}$: nhân với điểm viết trong `source` ra điểm viết trong `target`.

**Nội suy một cạnh.** Hai mẫu kề $t_0\le t\le t_1$, $s=\frac{t-t_0}{t_1-t_0}$:

$$
\mathbf p(t)=(1-s)\,\mathbf p_0+s\,\mathbf p_1,\qquad q(t)=\operatorname{SLERP}(q_0,q_1,s)
$$

Tịnh tiến và quay nội suy **riêng**. Đây không phải $\exp(s\log(\cdot))$ trên $SE(3)$: vật quay đều quanh một tâm đi trên cung, còn tf2 cho đi trên dây cung. Độ lệch lớn nhất là độ vồng của cung bán kính $\frac v\omega$ qua khoảng $h=t_1-t_0$:

$$
e_{max}=\frac v\omega\Big(1-\cos\frac{\omega h}2\Big)\approx\frac{v\,\omega\,h^2}{8}
$$

**Khoảng thời gian hỏi được.** Cạnh động $i$ có mẫu cũ nhất $t_i^{old}$ và mới nhất $t_i^{new}$. Cả chuỗi chỉ hỏi được khi

$$
\max_i t_i^{old}\ \le\ t\ \le\ \min_i t_i^{new}
$$

- $t<\max t_i^{old}$: **into the past**.
- $t>\min t_i^{new}$: **into the future**.
- Truyền `Time()` (số 0): tf2 tự chọn $t=\min_i t_i^{new}$, gọi là *latest common time*.
- Cạnh static không giới hạn thời gian.

**Vì sao hỏi `now()` gần như luôn lỗi.** Cạnh $i$ phát mỗi $h_i$ giây, tới nơi trễ $\ell_i$ giây. Lúc $t_{now}$, mẫu mới nhất có tuổi từ $\ell_i$ đến $\ell_i+h_i$, luôn dương. Nên $t_{now}>t_i^{new}$ và tf2 từ chối. Phải chờ tối đa $\max_i(\ell_i+h_i)$ thì mẫu cần thiết mới tới.

**Vì sao không ngoại suy cho tiện?** Ngoại suy biến một gói trễ thành một vị trí sai mà không ai biết. Chương [LiDAR](03_lidar_deskew.md#deskew) cho thấy lệch vài chục ms khi đang quay đã làm tia xa lệch nhiều cm.

**Lỗi thật và nguyên nhân** (chuỗi lỗi chép từ `tf2` 0.25.24):

| Lỗi | Nguyên nhân thường gặp | Cách sửa |
|---|---|---|
| `"odom" passed to lookupTransform argument target_frame does not exist` | Chưa node nào phát frame đó, hoặc node vừa khởi động | Chờ, kiểm tra tên frame |
| `Could not find a connection between 'map' and 'qr' because they are not part of the same tree` | Thiếu một cạnh, thường là `map → odom` | `ros2 run tf2_tools view_frames` |
| `Lookup would require extrapolation into the future` | Hỏi `now()`; đồng hồ máy phát chậm hơn; TF đến trễ hơn dữ liệu | Hỏi đúng stamp của dữ liệu và chờ có `timeout`, hoặc `Time()` |
| `Lookup would require extrapolation into the past` | Dữ liệu cũ hơn 10 s; dữ liệu có trước khi node nghe TF; đồng hồ máy phát nhanh hơn | Bỏ message, sửa đồng bộ giờ, tăng cache |
| `... but only time 100.000000 is in the buffer` | Cạnh mới có đúng một mẫu nên không nội suy được | Chờ mẫu thứ hai |
| `TF_OLD_DATA ignoring data from the past` | Stamp lùi quá 10 s, hay gặp khi phát lại bag hoặc lẫn `use_sim_time` | Khởi động lại node, đặt `use_sim_time` giống nhau |

### 01.6.4. Pseudocode và code

```text
function LOOKUP(target, source, t):
    G <- nearest common ancestor of target and source          # none: connectivity error
    if t == 0:  t <- min over the moving edges on the path of (newest stamp)
    for each edge (parent, child) on the path:
        if static: use its only pose
        else if t > newest or t < oldest: raise extrapolation error
        else: s <- (t - t0) / (t1 - t0);  p <- lerp(p0, p1, s);  q <- slerp(q0, q1, s)
    return inverse(T[G, target]) * T[G, source]
```

Bản rút gọn dưới đây cho kết quả trùng `tf2_py.BufferCore` thật trong 300 truy vấn ngẫu nhiên trên cây 6 frame, kể cả lúc nào thì từ chối:

```python title="docs/scripts/se3_quaternion_slerp.py"
--8<-- "docs/scripts/se3_quaternion_slerp.py:buffer"
```

**Độ phức tạp**: cây sâu $D$, mỗi cạnh $n$ mẫu: $O(Dn)$, vì `TimeCache` tìm tuần tự từ mẫu mới nhất. Ở 30 Hz và cache 10 s, đo được $n=302$. Hỏi thời điểm gần hiện tại thì chỉ duyệt vài mẫu.

**Tham số**: thời gian cache (mặc định 10 s, `slam_toolbox` của repo A đặt 30 s ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:27`) và `timeout` khi hỏi.

### 01.6.5. Ví dụ số

**a) Chuỗi có nội suy.** `odom → base_footprint` có hai mẫu: lúc 100.0 s là $(0,0)$, yaw 0; lúc 100.1 s là $(0.04,0)$, yaw 0.3 rad. LiDAR gắn cố định tại $x=0.1$ m, $z=0.18$ m. Hỏi `odom ← laser_frame` lúc 100.05 s:

1. $s=0.5$: $\mathbf p=(0.02,0)$, yaw $=0.15$ rad.
2. LiDAR: $x=0.02+0.1\cos0.15=0.1189$ m, $y=0.1\sin0.15=0.0149$ m, $z=0.18$ m.
3. Hỏi lúc 100.13 s: muộn hơn mẫu mới nhất 30 ms, lỗi *into the future*.

**b) Latest common time.** Thêm `map → odom` với mẫu mới nhất lúc 100.06 s. Hỏi `map ← base_footprint` với `Time()`: $\min(100.06,\ 100.1)=100.06$ s. TF của bánh xe mới hơn bị bỏ qua 40 ms cuối.

**c) Dây cung so với cung thật**, $v=0.4$ m/s, $\omega=3$ rad/s:

| Khoảng cách hai mẫu $h$ | 33 ms (30 Hz) | 100 ms | 500 ms | 1 s |
|---|---|---|---|---|
| $e_{max}$ | 0.17 mm | 1.5 mm | 36 mm | 124 mm |

Ở 30 Hz không đáng lo. Mất Wi-Fi 1 s thì tf2 vẫn nội suy bình thường qua khoảng trống và **không cảnh báo**.

**d) Chờ TF bên trong callback**, đo thật: `/tf` 30 Hz, `timeout` 0.2 s, mỗi hàng 12 lần hỏi.

| Executor | Hỏi tại | Thành công | Thời gian mỗi lần |
|---|---|---|---|
| 1 thread | `now()` | **0/12** | 203 ms, luôn hết giờ |
| 1 thread | `Time()` | 12/12 | 0.2 ms |
| 4 thread | `now()` | 11/12 | 32 ms |
| 4 thread | `Time()` | 12/12 | 0.2 ms |

Hàng đầu là một deadlock kiểu [mục 01.3](#executor): callback ngủ để chờ `/tf`, còn `/tf` chờ chính thread đó để được nhận.

### 01.6.6. Bẫy hay gặp

- **`timeout` vô dụng khi `rclpy.spin` một thread.** Repo A đặt `timeout` 0.2 s trong timer của node một thread (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/scripts/auto_explore.py:192,204,205,333`). Nó chạy được nhờ hỏi `Time()`, không nhờ `timeout`. Cần chờ thật thì dùng `TransformListener(buffer, node, spin_thread=True)`, nhiều thread, hoặc `tf2_ros::MessageFilter` ở C++.
- **Dùng `Time()` cho dữ liệu cảm biến** để "hết lỗi": dữ liệu cũ bị đặt vào tư thế mới. Đúng khi hỏi "robot đang ở đâu", sai khi chiếu scan hoặc ảnh.
- **Ngược `target` và `source`**: kết quả vẫn hợp lệ, chỉ là phép nghịch đảo.
- **Hai node phát cùng một frame con.** Hai cha khác nhau: cha mới nhất chiếm chỗ, nhánh cũ đứt mà không báo lỗi (có test). Cùng cha: robot nhảy qua lại. Website tham chiếu mắc lỗi thứ hai: cả `diff_drive_controller` và EKF cùng phát `odom → base_link` (`_references/ros2-zero-to-robot/08-ros2-control.html:295`, `_references/ros2-zero-to-robot/09-odometry-sensor-fusion.html:250`).
- **`map` làm con của `odom`**: `base_footprint` đã có cha là `odom`, nên AMCL phải phát `map → odom` chứ không phát thẳng `map → base_footprint`. Cách tính ở [mục 4.3.6](04_amcl.md#436-tu-am-hat-en-map-odom).
- **Phát TF với stamp tương lai** như AMCL (`transform_tolerance` 0.5 s, `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:33`) làm người hỏi khỏi chờ, đổi lại dùng phần sửa cũ.

### 01.6.7. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. `odom → base` có mẫu trong [90, 100], `map → odom` trong [95, 99.5]. Hỏi `map ← base` tại 99.8 được không?</summary>

Không. Khoảng chung là $[95,\,99.5]$, 99.8 nằm sau nên báo *into the future* dù `odom → base` có dữ liệu.
</details>

<details markdown="1">
<summary markdown="span">2. ESP32 chạy nhanh hơn laptop 2 s, TF được phát từ laptop. Chiếu scan báo lỗi gì?</summary>

Stamp của scan ở tương lai so với TF: *into the future*, không có `timeout` hợp lý nào cứu được. Sửa đồng bộ giờ, xem [mục 3.4](03_lidar_deskew.md#stamps).
</details>

<details markdown="1">
<summary markdown="span">3. Viết $\mathbf T_{laser,map}$ theo các cạnh của cây ở trên.</summary>

$\mathbf T_{laser,map}=\big(\mathbf T_{map,odom}\,\mathbf T_{odom,bf}\,\mathbf T_{bf,bl}\,\mathbf T_{bl,laser}\big)^{-1}$.
</details>

## 01.7. Từ URDF đến RViz {#urdf}

### 01.7.1. Tại sao cần

Không ai viết tay hàng chục cạnh TF. Bạn mô tả robot một lần trong URDF, `robot_state_publisher` tính TF từ góc khớp, RViz vẽ ra để mắt kiểm tra. Hiểu chuỗi này thì nhìn RViz đoán được lỗi nằm ở file nào.

!!! note "Học song song"
    Khóa [ROS 2 for Beginners Level 2 - TF | URDF | RViz | Gazebo](https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/) (Edouard Renard) dạy phần này bằng thao tác trên màn hình: tạo URDF, Xacro, xem TF trong RViz, đưa vào Gazebo. Sách này chỉ đọc được phần giới thiệu khóa học, chưa xem video, nên không trích số bài giảng và không dùng nội dung của khóa.

### 01.7.2. Mental model

```mermaid
flowchart LR
    X["robot.urdf.xacro"] -->|xacro| U["URDF<br/>/robot_description"]
    U --> R["robot_state_publisher"]
    J["/joint_states<br/>góc khớp"] --> R
    R -->|"khớp fixed, một lần"| S["/tf_static"]
    R -->|"khớp động"| T["/tf"]
    S --> V["RViz, Nav2, MoveIt"]
    T --> V
    U --> V
```

### 01.7.3. Giải phẫu

Mỗi `<joint>` là một cạnh của cây. `<origin>` cho phần cố định, `<axis>` cho phần chuyển động:

$$
\boxed{\mathbf T_{PC}(q)=\underbrace{\begin{bmatrix}\mathbf R_z(y)\mathbf R_y(p)\mathbf R_x(r)&\mathbf o\\ \mathbf 0^\top&1\end{bmatrix}}_{\texttt{origin xyz="o" rpy="r p y"}}\ \mathbf J(q)}
$$

| `type` | $\mathbf J(q)$ | $q$ |
|---|---|---|
| `fixed` | $\mathbf I$ | không có |
| `revolute`, `continuous` | quay $\exp(q[\mathbf a]_\times)$ | rad |
| `prismatic` | tịnh tiến $q\,\mathbf a$ | m |

$\mathbf a$ là `<axis>`, viết trong frame của **khớp** (sau `origin`), không phải frame của cha. Khớp `fixed` lên `/tf_static` với `TRANSIENT_LOCAL`, nên node mở sau vẫn nhận được.

### 01.7.4. Ví dụ số

**a) Repo A.** `base_link` cao hơn `base_footprint` $0.055$ m; LiDAR ở $x=0.128$ m, cao $0.1475$ m so với sàn, tức $0.0925$ m so với `base_link` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:4,6,7,52,103,366`). Điểm cách LiDAR 2 m phía trước:

$$
\mathbf p_{bf}=(0,0,0.055)+(0.128,0,0.0925)+(2,0,0)=(2.128,\ 0,\ 0.1475)\ \text{m}
$$

**b) Repo C, `robot_state_publisher` thật.** Khớp $(0.3,0.4,0.5,0.6,0.7)$ rad, hỏi `base_link ← tool0`:

| Nguồn | $x$ | $y$ | $z$ (m) |
|---|---|---|---|
| TF từ `robot_state_publisher` | 0.219989 | 0.106126 | 0.289731 |
| `Chain.fk` của repo C | 0.219989 | 0.106126 | 0.289731 |

Phần động học của tay máy này ở [02b](02b_manipulator_kinematics_dynamics.md).

**c) `rpy` của camera optical.** Repo C đặt `camera_optical_frame` với `rpy="-π/2 0 -π/2"` so với `camera_link` (`_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_description/urdf/arm.urdf.xacro:225-228`): từ quy ước ROS ($x$ ra trước) sang quy ước ảnh ($z$ ra trước, $x$ sang phải).

### 01.7.5. Bẫy hay gặp

- **RViz trắng, "No transform from X to Y"**: Fixed Frame không nằm trong cây, hoặc thiếu `/joint_states` nên mọi khớp động chưa có TF.
- **Robot chỉ hiện các link cố định**: `/tf_static` có, `/joint_states` không.
- **Tên khớp trong `JointState` khác URDF**: `robot_state_publisher` bỏ qua khớp đó.
- **Hiệu chỉnh ở firmware mà quên URDF**: repo A có unit test bắt lỗi này (`_references/esp32-4wd-amr-ros2-humble/README.md:615`).

### 01.7.6. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Vì sao TF của khớp `fixed` không gây lỗi extrapolation?</summary>

Cạnh static chỉ có một tư thế, dùng cho mọi thời điểm, nên không thu hẹp khoảng thời gian hỏi được.
</details>

<details markdown="1">
<summary markdown="span">2. Khớp có `origin rpy="0 0 1.5708"` và `axis="1 0 0"`. Trục quay thật trong frame cha là gì?</summary>

`axis` viết trong frame đã xoay 90° quanh $z$: $\mathbf R_z(90°)\hat{\mathbf x}=\hat{\mathbf y}$ của cha.
</details>

## 01.8. Bảng chọn cấu hình {#choose}

Cột QoS ghi reliability / durability / depth. Đây là điểm xuất phát, không phải chuẩn bắt buộc.

| Bài toán | QoS | Executor và callback group | Lý do |
|---|---|---|---|
| `/cmd_vel`, lệnh khớp | reliable / volatile / 1, kèm watchdog | group riêng, không chặn | Lệnh mới thay lệnh cũ; mất liên lạc thì dừng |
| `/scan`, IMU, encoder qua Wi-Fi | best effort / volatile / 5 | group `MutuallyExclusive` riêng | Mẫu sau thay được mẫu mất |
| Ảnh, point cloud | best effort / volatile / 1, dùng ảnh nén | tiến trình hoặc thread riêng | Message lớn, chỉ cần khung mới nhất |
| `/odom`, `/tf` | reliable / volatile / 10 đến 100 | group `Reentrant` (mặc định của `TransformListener`) | Mất mẫu làm khoảng nội suy dài ra |
| `/map`, `/robot_description`, `/tf_static` | reliable / transient local / 1 | bất kỳ | Phát một lần, người đến sau vẫn cần |
| Giám sát "còn sống không" | thêm deadline bằng 2 đến 3 chu kỳ | callback sự kiện QoS | Biết publisher chết mà không cần tự đếm giờ |
| Cảnh báo có thời hạn | thêm lifespan | bất kỳ | Cảnh báo cũ gây hại hơn không có |
| Callback gọi service rồi chờ | theo service | nhiều thread, **client ở group riêng** | Mệnh đề 1 |
| Callback chờ TF | theo `/tf` | nhiều thread hoặc `spin_thread=True` | Bảng 01.6.5d |
| Node nhẹ, mọi callback dưới 1 ms | mặc định | `SingleThreadedExecutor` | Không cần khóa, dễ suy luận |
| Vòng điều khiển từ 100 Hz | không qua topic; `RealtimePublisher` để giám sát | thread realtime riêng, `ros2_control` | Đường pub/sub cấp phát 8 đến 11 lần mỗi message |
| Vi điều khiển | best effort cho dữ liệu dày | `rclc_executor`, số handle cố định | Bộ nhớ tĩnh |

Áp vào repo A: `/scan` đang là reliable. Bridge và Nav2 chạy trên cùng laptop nên không sao; nếu tách sang hai máy qua Wi-Fi thì đặt `reliable_qos: false` (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml:12`), sau khi kiểm tra không node nào đòi reliable.

## Nguồn

- Code và số liệu của ba repo: đường dẫn ghi tại chỗ trích.
- Object Management Group, [*DDSI-RTPS*](https://www.omg.org/spec/DDSI-RTPS/2.2/PDF): công thức cổng mặc định. Chỉ đọc qua kết quả tìm kiếm, đã kiểm lại bằng cổng thật.
- Tài liệu ROS 2: [QoS](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html), [Domain ID](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Domain-ID.html). Mạng của phiên viết chặn `docs.ros.org`, nên ma trận QoS lấy từ chạy thật, không chép từ trang này.
- T. Foote, "tf: The Transform Library", *IEEE TePRA*, 2013.
- K. Shoemake, "Animating Rotation with Quaternion Curves", *SIGGRAPH*, 1985: SLERP.
- K. M. Lynch, F. C. Park, *Modern Robotics*, Cambridge University Press, 2017, chương 3: $SO(3)$, $SE(3)$, $\exp$ và $\log$. Sách đó xếp twist theo thứ tự $(\boldsymbol\omega,\mathbf v)$, ngược với chương này.
- Edouard Renard, [ROS 2 for Beginners Level 2](https://www.udemy.com/course/ros2-tf-urdf-rviz-gazebo/): tài liệu học song song, chỉ đọc phần giới thiệu.
- Website *ROS 2: Zero to Robot*, Pouya Mansournia, giấy phép CC BY 4.0 (`_references/ros2-zero-to-robot`): chỉ dùng làm ví dụ về hai nguồn phát cùng một TF. Website viết cho ROS 2 Jazzy.
