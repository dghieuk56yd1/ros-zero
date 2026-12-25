# Chương 3. LiDAR và khử méo do chuyển động

!!! abstract "Bước 7/22 · Tầng 2: Chiếc xe đầu tiên"
    - **Cần có trước**: vị trí xe theo thời gian ([Bước 5](01_diff_drive_odometry.md)), TF theo thời gian ([mục 01.6](01_architecture_dds_tf2.md#tf2)).
    - **Học xong làm được**: biến byte từ LiDAR thành `LaserScan` đúng mốc giờ, và nắn lại vòng quét bị méo khi xe chạy.
    - **Nối sang bước sau**: đã có odometry và vòng quét. Bước 8 ghép hai thứ đó với một bản đồ.
    - **Đọc lần đầu**: ở mỗi mục, đọc *Tại sao cần*, *Hình dung*, *Ví dụ tính số* và *Tự kiểm tra* trước. Phần dẫn xuất và phân tích để lượt hai.

Chương 1 và 2 cho tư thế xe và tốc độ bánh. Chương này đi theo dữ liệu LiDAR của repo A từ byte trên UART đến `sensor_msgs/LaserScan`, rồi sửa hai lỗi về thời gian: mốc giờ của vòng quét và méo do xe di chuyển trong lúc quét (motion distortion).

!!! info "Mức kiểm chứng"
    - **Đã chạy**: toàn bộ code và số liệu ([`ch03_lidar.py`](../scripts/ch03_lidar.py), 26 test trong [`test_ch03_lidar.py`](../scripts/test_ch03_lidar.py)). Một test biên dịch `amr_lds006.cpp` và `amr_scan_packet.cpp` gốc rồi so từng khung, từng tia; một test gọi hàm gốc trong `bridge_node.py`. Số trong các bước tính tay và phần tự kiểm tra: [`test_tier2_examples.py`](../scripts/test_tier2_examples.py).
    - **Đã chạy trên ROS 2 Humble của RoboStack** (conda, Python 3.14, không phải Ubuntu 22.04): node [`ch03_deskew_node.py`](../scripts/ch03_deskew_node.py), phép thử [`ch03_laser_geometry.cpp`](../scripts/ch03_laser_geometry.cpp) với `laser_geometry` 2.4.1, và 36 test chức năng gốc của `amr_lidar_bridge` (đều pass).
    - **Mô phỏng, không phải robot thật**: sai số méo tính trên một phòng 6 m x 4 m giả lập, tia không nhiễu.
    - **Chưa chạy**: firmware và cảm biến thật; ảnh hưởng của khử méo lên slam_toolbox. Ảnh hưởng lên AMCL đo ở [Bước 8](04_amcl.md#462-tham-so-chinh-inh).

```bash
pip install numpy pytest
python3 docs/scripts/ch03_lidar.py
python3 -m pytest -q docs/scripts          # test của node tự bỏ qua nếu không có rclpy
```

## 3.1. Ký hiệu, frame và tham số

Frame theo cây TF của repo A: `odom` ($O$) → `base_footprint` ($B$) → `laser_frame` ($L$). $\mathbf T_{AB}$ là phép biến đổi đưa tọa độ từ frame $B$ sang frame $A$. Góc dương ngược chiều kim đồng hồ quanh trục $z$ hướng lên.

??? note "Ôn nhanh: byte, số hex, little-endian, mod"
    - **Byte** là số từ 0 đến 255. Viết bằng **hex** (hệ 16) thì vừa hai chữ số: `0x2C` $=2\cdot16+12=44$. `0x` chỉ là dấu hiệu báo "đây là hex".
    - **Số lớn hơn 255** cần hai byte. **Little-endian** đặt byte **nhỏ trước**: `e8 03` là `0x03E8` $=3\cdot256+232=1000$.
    - **$a \bmod n$** là phần dư khi chia cho $n$: $365\bmod360=5$, $-90\bmod360=270$. Dùng để góc chạy vòng tròn.
    - **LiDAR 2D** là một thước đo xa đặt trên đầu quay. Mỗi vòng nó đo 360 khoảng cách, mỗi độ một lần.

| Ký hiệu | Ý nghĩa | Đơn vị |
|---|---|---|
| $k=0,\dots,359$ | Thứ tự mẫu trong một vòng quay của cảm biến | không thứ nguyên |
| $i=0,\dots,N-1$ | Chỉ số tia trong `LaserScan.ranges` | không thứ nguyên |
| $r_i,\ \varphi_i=2\pi i/N$ | Khoảng cách và góc của tia $i$ trong $L$ | m, rad |
| $\mathbf p$ | Điểm phản xạ trong $L$ | m |
| $s=\pm1,\ \beta$ | Chiều quét ($+1$: ngược chiều kim đồng hồ) và góc lệch khi đánh số tia | không thứ nguyên, độ |
| $\mathbf m=(m_x,m_y,\psi_m)$ | Tư thế của $L$ trong $B$ | m, m, rad |
| $T$ | Thời gian một vòng quét | s |
| $t_s,\ t_i$ | Thời điểm đo tia đầu tiên, tia $i$ | s |
| $t^*$ | Thời điểm tham chiếu mà cả vòng quét được quy về | s |
| $\ell$ | Trễ từ lúc quét xong đến lúc laptop nhận gói | s |
| $v,\ \omega$ | Vận tốc dài và góc của $B$ | m/s, rad/s |

Cấu hình thật của repo A:

| Tham số | Giá trị | Nguồn |
|---|---|---|
| Khung LDS-006 | 22 byte, 4 điểm/khung, 90 khung/vòng, 115200 baud | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_lds006.h:8-15` |
| $N$ | 360 | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:66` |
| $\beta$, $s$ | 0°, $+1$ | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:68,72` |
| Giới hạn khoảng cách | 0.12 đến 8.0 m | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:70,71` |
| $m_x$, $\psi_m$ | 0.128 m, 0 | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro:7,8` |
| Tần số `/odom` | 30 Hz | `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:35` |
| Giới hạn tốc độ của Nav2 | 0.30 m/s, 0.4 rad/s | `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:315` |

Mọi ví dụ dùng $1/T=4.8$ Hz, lấy từ dòng log mẫu ở `_references/esp32-4wd-amr-ros2-humble/buoi/buoi09_lidar.md:79`. Cùng dòng đó ghi `lspd=29900`, tức 4.98 vòng/s theo cách quy đổi của tài liệu. Hai số lệch gần 4 %, nên code dùng `scan_time` đo được thay cho `lspd`.

```mermaid
flowchart LR
    A["UART<br/>LDS-006"] --> B["Tách khung<br/>3.2"]
    B --> C["Gom một vòng<br/>3.3"]
    C -->|"UDP"| D["Gắn mốc giờ<br/>3.4"]
    D -->|"/scan"| E["Khử méo<br/>3.5"]
    F["/odom"] --> E
    E -->|"/scan_deskewed"| G["SLAM, AMCL,<br/>costmap"]
```

## 3.2. Tách khung LDS-006 và đồng bộ lại {#framing}

### 3.2.1. Bài toán

#### Tại sao cần

LiDAR gửi khoảng 9500 byte mỗi giây qua một sợi dây, liền một mạch, không có dấu chấm hay dấu cách. Chỉ cần đọc lệch một byte là byte độ phản xạ bị hiểu thành khoảng cách, và mọi số phía sau đều sai.

Dây lỏng hay nguồn nhiễu thì chắc chắn có lúc mất byte. Bộ tách khung phải tự nhận ra mình đang đọc lệch và **tự bắt lại nhịp**.

#### Hình dung

Đọc một cuốn sách bị xóa hết dấu câu, nhưng mỗi câu đều dài đúng 22 chữ, bắt đầu bằng chữ "FA" và kết thúc bằng tổng của các chữ trước đó.

- Thấy "FA" thì **đoán** đây là đầu câu.
- Đếm đủ 22 chữ rồi **cộng thử**. Tổng khớp thì nhận cả câu.
- Tổng không khớp thì đoán sai, hoặc câu bị hỏng. Tìm chữ "FA" kế tiếp trong phần **đã đọc**, đừng vứt hết.

```mermaid
stateDiagram-v2
    state "Tìm 0xFA" as H
    state "Gom đủ 22 byte" as G
    state "Cộng thử checksum" as C
    state "Trả về 4 điểm đo" as OK
    [*] --> H
    H --> G: gặp 0xFA và chỉ số hợp lệ
    G --> C: đủ 22 byte
    C --> OK: khớp
    C --> H: sai, giữ lại từ 0xFA kế tiếp
    OK --> H: xóa bộ đệm
```

#### Vào và ra

- **Vào**: luồng byte UART, có thể mất byte hoặc sai byte, không có dấu phân cách khung.
- **Ra**: các khung hợp lệ, mỗi khung 4 cặp (khoảng cách, độ phản xạ).
- **Yêu cầu**: một byte hỏng chỉ được làm mất đúng khung chứa nó.

LDS-006 không có tài liệu chính thức; repo A viết theo thông tin cộng đồng (`_references/esp32-4wd-amr-ros2-humble/buoi/buoi09_lidar.md:24`).

### 3.2.2. Mô hình toán và dẫn xuất

Khung là 22 byte $b_0,\dots,b_{21}$, số 16 bit theo little-endian:

| Byte | Nội dung |
|---|---|
| 0 | `0xFA` |
| 1 | Chỉ số `0xA0` đến `0xF9`; khung $c$ chứa các góc $4(c-\texttt{0xA0})+j$ độ, $j=0..3$. `0xFB`: motor quay sai tốc độ, bỏ điểm đo |
| 2-3 | Tốc độ quay |
| $4+4j$ đến $7+4j$ | Khoảng cách (mm) và độ phản xạ của điểm $j$. Khoảng cách 0, `0x7777`, `0x8888`, `0x9999` nghĩa là không đo được |
| 20-21 | Checksum |

Ví dụ đọc chỉ số: byte 1 là `0xA2`, trừ `0xA0` được $c=2$, nên bốn điểm trong khung nằm ở 8°, 9°, 10°, 11°. Chín mươi khung nhân bốn điểm là đủ 360°.

Khung được nhận khi header, chỉ số và checksum đều đúng. Vế phải là hai byte cuối ghép theo little-endian:

$$
\sum_{n=0}^{19}b_n=b_{20}+256\,b_{21}
$$

**Mệnh đề 1.** Checksum phát hiện mọi lỗi một byte.
*Chứng minh.* Đổi $b_n$ một lượng $\delta\ne0$, $|\delta|\le255$. Nếu $n\le19$, vế trái đổi $\delta$, vế phải giữ nguyên. Nếu $n=20$ hoặc $21$, vế phải đổi $\delta$ hoặc $256\delta$, vế trái giữ nguyên. Đẳng thức sai trong mọi trường hợp. ∎

**Lỗi hai byte** lọt qua khi hai thay đổi triệt tiêu, ví dụ hai byte đổi chỗ cho nhau. Nếu cả hai byte bị thay bằng giá trị ngẫu nhiên đều, xác suất tổng không đổi là $\sum_q p(q)^2$, với $p$ là phân bố của tổng hai byte. Giống tổng hai con xúc xắc, tổng ở giữa dễ gặp nhất: $p(q)=\frac{256-|q-255|}{256^2}$ với $q=0,\dots,510$. Cộng bình phương lại:

$$
P=\frac{2\cdot256^2+1}{3\cdot256^3}\approx0.26\ \%
$$

**Mệnh đề 2.** Nếu mỗi khi loại khung, bộ tách chỉ bỏ các byte đứng trước `0xFA` kế tiếp *trong bộ đệm*, thì một khung nguyên vẹn chỉ mất khi có khung giả lọt qua checksum và đè lên nó.
*Chứng minh.* Byte chỉ rời bộ đệm theo hai cách: thuộc một khung được nhận, hoặc đứng trước ứng viên `0xFA` kế tiếp. Vậy header của khung nguyên vẹn hoặc nằm trong một khung giả được nhận, hoặc sẽ đến lúc đứng đầu bộ đệm. Ở trường hợp sau, 21 byte tiếp theo chính là phần còn lại của khung, nên khung được nhận. ∎

Khung giả bắt đầu từ một `0xFA` nằm trong dữ liệu chỉ lọt qua với xác suất cỡ $2^{-16}$.

**Băng thông.** UART 8N1 dùng 10 bit cho mỗi byte, nên một vòng cần $90\cdot22\cdot10=19800$ bit:

$$
\frac1T\le\frac{115200}{19800}=5.82\ \text{Hz}
$$

### 3.2.3. Mã giả

```text
function PUSH(byte):
    append byte to buf
    while buf is not empty and buf cannot start a frame:   # wrong header or index
        RESYNC()
    if length(buf) < 22: return none
    if checksum(buf) is correct:
        frame <- DECODE(buf);  clear buf;  return frame
    RESYNC()
    return none

function RESYNC():
    drop bytes before the next 0xFA at position >= 1       # keep it and what follows
```

### 3.2.4. Code chạy được

```python title="docs/scripts/ch03_lidar.py"
--8<-- "docs/scripts/ch03_lidar.py:parser"
```

Hành vi giống hệt `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_lds006.cpp:35-67`, đã đối chiếu trên luồng ngẫu nhiên có sai và mất byte.

### 3.2.5. Phân tích

- **Độ phức tạp**: mỗi byte vào và ra bộ đệm đúng một lần, mỗi `0xFA` gây tối đa một lần tính checksum. Khấu hao $O(1)$ mỗi byte, xấu nhất 22 phép cộng cho mỗi `0xFA`; bộ nhớ 22 byte.
- **Tham số**: không có. Muốn bắt được lỗi hai byte phải đổi sang CRC, nhưng giao thức do cảm biến quyết định.
- **Điều kiện thất bại**:
    - **Tràn bộ đệm UART**: 2048 byte (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/lidar_task.cpp:34`) chứa 215 ms dữ liệu. Task bị chặn lâu hơn thì mất cả đoạn.
    - **Nguồn 5 V yếu**: motor quay sai tốc độ, cảm biến gửi `0xFB` và vòng quét thủng.
    - **Khung sai lọt qua checksum**: chỉ số sai có thể làm bộ dò vòng ở mục 3.3 cắt vòng sớm.

### 3.2.6. Ví dụ tính số

Khung trong unit test của repo A (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/test/test_lds006/test_main.cpp:51`), hai byte checksum do test tự điền:

```text
fa a2 48 58 e8 03 2c 01 77 77 00 00 c4 09 2d 00 96 00 01 00 d3 05
```

- Tổng 20 byte đầu là 1491 = `0x05D3`, khớp hai byte cuối `d3 05`.
- Chỉ số `0xA2` cho góc đầu $4\cdot2=8°$; `e8 03` = 1000 mm, độ phản xạ `2c 01` = 300.
- Bốn điểm: 8° → 1.000 m; 9° → không đo được (`0x7777`); 10° → 2.500 m; 11° → 0.150 m.

Tải UART ở 4.8 Hz là 95040 bit/s, bằng **82.5 %** của 115200. Ở 5 vòng/s là 85.9 %, nên không thể tăng tốc độ quay nhiều hơn.

Số khung nguyên vẹn lấy lại được từ 20000 khung, so với cách làm đơn giản là xóa sạch bộ đệm khi gặp khung hỏng:

| Lỗi mỗi byte | Khung nguyên vẹn | Đồng bộ lại (sách, repo A) | Xóa bộ đệm | Khung sai lọt qua |
|---|---|---|---|---|
| Sai 0.1 % | 19550 | 100 % | 100 % | 0 |
| Mất 0.1 % | 19570 | **100 %** | 98.03 % | 0 |
| Sai 1 % và mất 0.1 % | 15641 | **100 %** | 98.11 % | 1 |

Khi mất một byte, bộ đệm nuốt luôn header của khung sau. Xóa sạch bộ đệm thì mất thêm khung đó.

### 3.2.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Khoảng cách toàn số vô lý như 59 m | Ghép byte ngược: `e8 03` đọc thành `0xE803` = 59395 | Đo tường cách đúng 1 m, phải thấy `e8 03` |
| Không khung nào hợp lệ, byte trông ngẫu nhiên | Sai baud | Dòng byte đúng phải lặp lại `fa` sau mỗi 22 byte |
| Khung hỏng nhiều khi motor quay | Nguồn 5 V sụt hoặc chung GND kém | Xem tỉ lệ khung hỏng khi đổi nguồn |
| Dùng `0xFA` làm dấu tách khung duy nhất | `0xFA` cũng xuất hiện trong dữ liệu (250 mm là `fa 00`) | Luôn kèm kiểm tra chỉ số và checksum |

### 3.2.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Khung có byte 1 là 0xB4. Bốn điểm nằm ở những góc nào?</summary>

`0xB4` $-$ `0xA0` $=180-160=20$. Góc đầu là $4\cdot20=80°$, nên bốn điểm ở 80°, 81°, 82°, 83°.
</details>

<details markdown="1">
<summary markdown="span">2. Hai byte khoảng cách là f4 01. Bao nhiêu mét? Còn 10 27?</summary>

`0x01F4` = 500 mm = 0.5 m. `0x2710` = 10000 mm = 10 m, vượt giới hạn 8 m của repo A nên bị bỏ ở bước gom vòng, dù khung vẫn hợp lệ.
</details>

<details markdown="1">
<summary markdown="span">3. Mất đúng một byte ở giữa khung 7. Những khung nào bị mất?</summary>

Chỉ khung 7. Bộ đệm gom 21 byte còn lại cộng byte `0xFA` của khung 8, checksum sai. Bộ tách tìm `0xFA` kế tiếp trong bộ đệm, gặp đúng đầu khung 8 và đi tiếp. Nếu trong khung 7 có một `0xFA` giả thì tốn thêm một lần thử, không mất thêm khung.
</details>

<details markdown="1">
<summary markdown="span">4. Muốn LiDAR quay 10 vòng/s thì baud 115200 có đủ không?</summary>

Không. Mỗi vòng cần 19800 bit nên 115200 baud chỉ tải được 5.82 vòng/s. Cần ít nhất 198000 bit/s, tức mức 230400 baud, mà điều này do cảm biến quyết định.
</details>

## 3.3. Gom vòng quét và quy điểm về thân xe {#assembly}

### 3.3.1. Bài toán

#### Tại sao cần

Bộ tách khung đưa ra từng mẩu 4 điểm. SLAM, AMCL và costmap thì chỉ nhận **một vòng hoàn chỉnh**, dạng `LaserScan`: một mảng 360 số, vị trí thứ $i$ là góc thứ $i$. Ai đó phải ghép 90 mẩu thành một vòng, đặt đúng chỗ, và biết khi nào thì vòng cũ hết, vòng mới bắt đầu.

#### Hình dung

Mặt đồng hồ có 360 ô trống. Kim quét đi vòng quanh, cứ mỗi lần dừng lại điền 4 ô. Khi kim nhảy từ số lớn về số nhỏ là nó vừa qua mốc 0: chụp lại mặt đồng hồ, xóa trắng, điền vòng mới.

Ô nào không có phản xạ thì ghi $+\infty$, nghĩa là "nhìn hết tầm mà không thấy gì". Đừng ghi 0: code không lọc theo `range_min` sẽ hiểu là có vật ngay sát mặt.

```mermaid
flowchart LR
    F["Khung c<br/>4 điểm"] --> Q{"c nhỏ hơn<br/>khung trước?"}
    Q -->|"có: qua mốc 0"| OUT["Xuất vòng cũ<br/>mở vòng mới"]
    Q -->|"không"| IN["Tính ô i(k)"]
    OUT --> IN
    IN --> MIN["Giữ số nhỏ nhất<br/>trong ô"]
    MIN --> F
```

#### Vào và ra

- **Vào**: các khung liên tiếp và thời điểm nhận.
- **Ra**: mảng $r_0,\dots,r_{N-1}$ theo quy ước `LaserScan`, thời điểm bắt đầu và thời gian của vòng; sau đó là tọa độ điểm trong $B$.

### 3.3.2. Mô hình toán và dẫn xuất

**Dò vòng.** Số khung $c$ tăng đều trong một vòng, nên vòng mới bắt đầu khi $c$ giảm. Cách này vẫn đúng khi mất vài khung ở đầu vòng.

**Đánh số tia.** Mẫu $k$ đo ở góc $k$ độ của cảm biến. Sau khi đổi chiều và cộng góc lệch:

$$
i(k)=\Big\lfloor \frac{N}{360}\big((s\,k+\beta)\bmod 360\big)+\tfrac12\Big\rfloor\bmod N
$$

Đọc từ trong ra ngoài: $s\,k$ đổi chiều nếu cảm biến quét theo chiều kim đồng hồ; $+\beta$ xoay cho khớp mũi xe; $\bmod360$ đưa về một vòng; nhân $\frac N{360}$ đổi độ sang số ô; $\lfloor\cdot+\frac12\rfloor$ là làm tròn; $\bmod N$ cuối cùng để ô 360 quay về ô 0.

Phép làm tròn gây sai số góc tối đa $\frac{180}{N}$ độ. Nhiều mẫu rơi vào cùng một tia thì giữ khoảng cách **nhỏ nhất**, là lựa chọn an toàn cho tránh vật cản. Tia không có mẫu nào nhận $+\infty$ theo REP 117.

**Điểm trong thân xe:**

$$
\mathbf p=r_i\begin{bmatrix}\cos\varphi_i\\ \sin\varphi_i\end{bmatrix},
\qquad
\mathbf p_B=\mathbf R(\psi_m)\,\mathbf p+\begin{bmatrix}m_x\\ m_y\end{bmatrix}
$$

Vế trái đổi (góc, khoảng cách) sang $(x,y)$ trong frame LiDAR. Vế phải xoay theo góc lắp $\psi_m$ rồi cộng vị trí lắp: LiDAR đặt trước trục bánh 0.128 m nên vật cách LiDAR 1 m về phía trước là cách trục bánh 1.128 m.

**Độ thưa của tia.** Hai tia liền nhau trên mặt vuông góc với tia cách nhau $r\,\Delta\varphi$ với $\Delta\varphi=2\pi/N$. Khoảng cách này vượt một ô bản đồ cạnh $h$ khi $r>h/\Delta\varphi$. Với $h=0.05$ m (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:22`) và $N=360$, đó là $r>2.86$ m.

### 3.3.3. Mã giả

```text
function FEED(frame, t):
    if frame.index == 0xFB: return none
    c <- frame.index - 0xA0;  result <- none
    if c < last_c:                                  # new revolution
        if t_start is set: result <- (t_start, t - t_start, ranges)
        t_start <- t;  ranges <- [+inf] * N
    last_c <- c
    for j in 0..3 with a valid distance r in [r_min, r_max]:
        i <- i(4c + j);  ranges[i] <- min(ranges[i], r)
    return result
```

### 3.3.4. Code chạy được

```python title="docs/scripts/ch03_lidar.py"
--8<-- "docs/scripts/ch03_lidar.py:assemble"
```

Bản gốc: `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src/amr_scan_packet.cpp:82-120` và `_references/esp32-4wd-amr-ros2-humble/firmware_esp32/src/lidar_task.cpp:64-100`. Firmware còn bỏ vòng có thời gian ngoài khoảng 0.05 đến 1.0 s (dòng 36, 37, 75).

### 3.3.5. Phân tích

- **Độ phức tạp**: $O(1)$ mỗi điểm, bộ nhớ $O(N)$. Gói UDP dài $44+3N=1124$ byte, dưới ngưỡng 1472 byte nên không bị phân mảnh.
- **Tham số**:
    - $N$: đặt 360 cho LDS-006. $N=720$ chỉ có 360 tia chứa dữ liệu, một nửa còn lại luôn là $+\infty$. $N=240$ gộp mẫu và mất độ phân giải.
    - $\beta$: bị làm tròn về bội của $360/N$ độ, và làm hỏng quan hệ giữa chỉ số tia và thời gian (mục 3.4). Khi LiDAR lắp lệch góc, nên giữ $\beta=0$ và khai góc lệch vào `lidar_yaw` của URDF.
- **Điều kiện thất bại**: mất gói UDP là mất cả vòng, bridge chỉ đếm số vòng mất (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:165-168`); khi nhiều mẫu gộp vào một tia, một mẫu nhiễu ở gần sẽ che mất tường phía sau.

### 3.3.6. Ví dụ tính số

- **Khoảng cách hai tia liền nhau**: 17 mm ở 1 m, 52 mm ở 3 m, 140 mm ở 8 m. Một chân bàn 40 mm ở 5 m (87 mm giữa hai tia) có thể không bị tia nào chạm.
- **Đánh số tia**: mẫu 90° với $s=-1$ vào tia 270. Mẫu 0° với $\beta=2.5°$ vào tia 3, tức lệch 0.5° so với khai báo.
- **Tia 30**, $r=2$ m:

$$
\mathbf p_B=\begin{bmatrix}2\cos30°+0.128\\ 2\sin30°\end{bmatrix}=\begin{bmatrix}1.8601\\ 1.0000\end{bmatrix}\ \text{m}
$$

### 3.3.7. Bẫy hay gặp

| Triệu chứng trong RViz | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Bản đồ bị lật gương, xe rẽ trái thì tường xoay sai chiều | Sai chiều quét $s$ | Đứng bên **trái** xe: điểm phải hiện ở $+y$ |
| Vòng quét xoay lệch một góc cố định | $\beta$ hoặc `lidar_yaw` sai, hoặc khai cả hai nơi | Đặt tường phẳng trước mũi xe, hàng điểm phải vuông góc với trục $x$ |
| Code tự viết thấy vật cản ngay tại xe | Tia trống ghi 0 thay vì $+\infty$ | Xem `ros2 topic echo /scan`, tìm số 0 |
| Vật cản lệch đúng 13 cm | Quên $m_x$, coi LiDAR nằm ở trục bánh | Kiểm tra TF `base_footprint` → `laser_frame` |

### 3.3.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. N = 360, β = 15°, s = +1. Mẫu k = 350 vào ô nào?</summary>

$(350+15)\bmod360=5$, nên vào ô 5.
</details>

<details markdown="1">
<summary markdown="span">2. Cảm biến quét theo chiều kim đồng hồ, β = 0. Mẫu k = 30 vào ô nào? Vật đó ở bên nào của xe?</summary>

$-30\bmod360=330$. Ô 330 là góc −30°, tức phía trước bên **phải**. Nếu quên đổi chiều, vật sẽ hiện ở bên trái.
</details>

<details markdown="1">
<summary markdown="span">3. Tia 90 đo được 1 m. Điểm đó ở đâu so với trục bánh của repo A?</summary>

Trong LiDAR là $(0,\ 1)$ m, trong thân xe là $(0.128,\ 1)$ m: bên trái, hơi về phía trước.
</details>

<details markdown="1">
<summary markdown="span">4. Mất ba khung đầu của một vòng (c = 0, 1, 2). Bộ gom có nhận ra vòng mới không? Vòng đó thiếu gì?</summary>

Có. Khung kế tiếp là $c=3$, vẫn nhỏ hơn khung cuối vòng trước. 12 ô đầu giữ $+\infty$. Mốc $t_s$ trễ $\frac{3}{90}T\approx7$ ms so với tia 0 thật.
</details>

## 3.4. Mốc thời gian của vòng quét {#stamps}

### 3.4.1. Bài toán

#### Tại sao cần

Một vòng quét kèm giờ sai cũng tai hại như một vòng quét sai. TF2 dùng con số giờ đó để hỏi "lúc ấy xe đang ở đâu". Xe đang xoay 0.4 rad/s mà giờ lệch 218 ms thì mọi bức tường bị đặt lệch 5°, tức 26 cm ở khoảng cách 3 m.

Thêm nữa, ESP32 và laptop có **hai đồng hồ khác nhau**, và gói tin đi qua Wi-Fi mất thời gian không đều.

#### Hình dung

Bạn chụp ảnh **toàn cảnh** bằng cách lia máy từ trái sang phải trong 0.2 s, rồi gửi ảnh cho bạn bè. Ghi giờ nào lên ảnh: lúc bắt đầu lia, lúc lia xong, hay lúc bạn bè nhận được? Ba con số khác nhau. Quy ước của ROS là **lúc bắt đầu**.

```mermaid
sequenceDiagram
    participant L as LiDAR và ESP32
    participant P as Laptop
    Note over L: t_s: tia đầu tiên (header.stamp phải là đây)
    L->>L: quét một vòng, T = 208 ms
    Note over L: t_s + T: quét xong
    L->>P: gói UDP, trễ ℓ
    Note over P: t_rx = t_s + T + ℓ
    Note over P: Mất đồng bộ đồng hồ thì chỉ còn biết t_rx,<br/>phải tự trừ T và ℓ
```

#### Vào và ra

- **Vào**: giờ ESP32 lúc bắt đầu vòng, giờ laptop lúc nhận gói, $T$, trạng thái đồng bộ đồng hồ.
- **Ra**: $t_s$ theo giờ ROS và thời điểm $t_i$ của từng tia.

`LaserScan` của Humble định nghĩa `header.stamp` là lúc đo **tia đầu tiên**, còn `time_increment` là thời gian giữa hai lần đo, dùng để nội suy vị trí điểm khi cảm biến di chuyển.

### 3.4.2. Mô hình toán và dẫn xuất

**Thời điểm từng tia.** Giả sử đầu quét quay đều trong một vòng, mẫu $k$ đo lúc $t_s+\frac{k}{360}T$. Muốn biết giờ của ô $i$ thì phải hỏi ngược lại: ô $i$ do mẫu $k$ nào điền? Đảo phép đánh số tia ở mục 3.3 (trừ $\beta$, rồi đổi chiều) được $k$, chia 360 được phần của vòng quay $\lambda_i\in[0,1)$:

$$
\boxed{t_i=t_s+\lambda_i T,\qquad \lambda_i=\frac{\big(s(\tfrac{360}{N}i-\beta)\big)\bmod 360}{360}}
$$

**Mệnh đề 3.** `time_increment` mô tả đúng vòng quét chỉ khi $s=+1$ và $\beta=0$; khi đó nó bằng $T/N$.
*Chứng minh.* `time_increment` buộc $t_i$ tuyến tính theo $i$. Với $s=+1$, $\beta=0$: $\lambda_i=i/N$. Với $\beta\ne0$, $\lambda_i$ nhảy từ gần 1 về 0 ở tia có $\varphi_i=\beta$. Với $s=-1$, $\lambda_0=0$ rồi $\lambda_i$ giảm từ gần 1. Cả hai đều không tuyến tính. ∎

**Đồng bộ đồng hồ.** micro-ROS dùng cách của NTP. Client gửi lúc $t_0$, server nhận lúc $t_1$, trả lời lúc $t_2$, client nhận lúc $t_3$; $t_0,t_3$ theo đồng hồ client, $t_1,t_2$ theo đồng hồ server. Gọi $\theta$ là độ lệch server trừ client, $d_u,d_d$ là trễ hai chiều:

$$
t_1=t_0+d_u+\theta,\qquad t_3=t_2+d_d-\theta
$$

Có hai phương trình nhưng ba ẩn $\theta,d_u,d_d$, nên không giải đúng được. Mẹo của NTP là **giả sử hai chiều trễ như nhau**. Từ phương trình đầu, $t_1-t_0=d_u+\theta$. Từ phương trình sau, $t_2-t_3=\theta-d_d$. Lấy trung bình thì phần trễ gần như triệt tiêu:

$$
\hat\theta=\frac{(t_1-t_0)+(t_2-t_3)}2=\theta+\frac{d_u-d_d}2,
\qquad
|\hat\theta-\theta|\le\frac{(t_3-t_0)-(t_2-t_1)}2
$$

**Khi chưa đồng bộ**, chỉ còn giờ nhận gói $t_{rx}$. Gói được gửi sau khi quét xong nên $t_s=t_{rx}-\ell-T$. Repo A lại dùng thẳng $t_{rx}$, tức đổi nghĩa của stamp từ **đầu vòng** sang **cuối vòng**.

**Khi nơi dùng coi cả vòng là tức thời**, mọi tia được đặt bằng tư thế xe tại $t^*$. Tia $i$ sai một lượng tỉ lệ với $|t_i-t^*|$ (dẫn xuất ở mục 3.5). Đặt $c=(t^*-t_s)/T$:

$$
\frac1T\int_{t_s}^{t_s+T}(t-t^*)^2dt=T^2\Big[\frac1{12}+\big(c-\tfrac12\big)^2\Big]
$$

Vế trái là trung bình của bình phương độ lệch giờ trên cả vòng. $\frac1{12}$ là phần không tránh được vì vòng quét kéo dài; $(c-\frac12)^2$ là phần phạt vì đặt mốc lệch khỏi giữa. Thay $c=0$ được $\frac1{12}+\frac14=\frac13$.

Giá trị nhỏ nhất ở $c=\frac12$. Hệ số RMS là $T/\sqrt3$ nếu stamp ở đầu vòng, $T/\sqrt{12}$ nếu ở **giữa vòng**: giảm một nửa. Ngoài ra, stamp ở đầu vòng làm cả vòng quét trông như bị xoay $-\omega T/2$, stamp ở cuối vòng xoay $+\omega T/2$.

### 3.4.3. Mã giả

```text
function SCAN_START(packet, t_rx):
    if packet.clock_synced and |t_rx - packet.stamp - T| <= tolerance:
        return packet.stamp
    return t_rx - latency - T                       # same meaning: first ray

function RAY_TIMES(t_s):
    return [t_s + lambda_i * T for i in 0..N-1]
```

### 3.4.4. Code chạy được

```python title="docs/scripts/ch03_lidar.py"
--8<-- "docs/scripts/ch03_lidar.py:stamp"
```

Sửa cho repo A `[Đề xuất mới - chưa có trong repo gốc]`, trong `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:39,42`:

```diff
-    stamp_ns = now_ns
+    stamp_ns = now_ns - int(packet.scan_time * NS_PER_S)
...
-        skew = (now_ns - packet.stamp_ns) / NS_PER_S
+        skew = (now_ns - packet.stamp_ns) / NS_PER_S - packet.scan_time
```

Đã thử trên bản sao: 6 trong 9 test của `test_scan_msg.py` và `test_bridge_node.py` vẫn pass. Ba test khóa cứng nghĩa cũ của stamp (`test_rejects_device_stamp_with_large_skew`, `test_ignores_unsynced_or_disabled_device_stamp`, `test_time_offset_is_added`) phải sửa theo.

### 3.4.5. Phân tích

- **Độ phức tạp**: $O(1)$ cho $t_s$, $O(N)$ cho $t_i$.
- **Tham số** (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml:7,8`):
    - `max_stamp_skew` = 1.0 s. Độ lệch bình thường đã là $T+\ell\approx0.22$ s, nên đồng hồ ESP32 chậm tới 0.78 s hoặc nhanh tới 1.22 s vẫn được chấp nhận. Chậm 0.78 s ở 0.4 rad/s là lệch hướng 18°. Sau khi trừ $T$ như trên, có thể hạ ngưỡng xuống khoảng 0.1 đến 0.2 s, nhưng phải cao hơn trễ Wi-Fi lớn nhất đo được.
    - `time_offset`. Nếu **chưa** khử méo, đặt bằng $+T/2=0.104$ s sẽ giảm nửa sai số RMS mà không sửa code. Chỉ đúng khi stamp lấy từ ESP32. Nếu đã khử méo thì để 0.
- **Điều kiện thất bại**:
    - **Wi-Fi trễ lệch hai chiều**: sai số đồng bộ bằng nửa độ chênh, và client không tự phát hiện được.
    - **Motor quay không đều trong một vòng**: $\lambda_i$ sai. Có thể ghi thời điểm từng khung thay vì chia đều.
    - **Trễ bên trong cảm biến**: không có tài liệu. Phải đo bằng thực nghiệm rồi bù qua `time_offset`.

### 3.4.6. Ví dụ tính số

- **NTP**: $t_0=10.000$, $t_1=510.006$, $t_2=510.007$, $t_3=10.011$ s cho $\hat\theta=\frac{500.006+499.996}{2}=500.001$ s, sai tối đa ±5 ms. Repo A đồng bộ lại mỗi 10 s (`_references/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h:63`); thạch anh lệch 40 ppm (giả định) trôi 0.4 ms trong thời gian đó.
- **Stamp đầu vòng của firmware trễ so với tia 0 thật** khoảng 4.6 ms: 1.74 ms để đo hết 4 điểm, 1.91 ms truyền 22 byte, trung bình 1 ms chờ vòng lặp 2 ms. Ở 0.4 rad/s chỉ là 0.11°, bỏ qua được.
- **`time_increment` đúng** cho cấu hình hiện tại: $T/N=208.3/360=0.579$ ms. Repo A gán 0 (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py:64`).
- **Hệ số RMS ở 0.4 rad/s**: 48.1 mm cho mỗi mét tầm đo nếu stamp ở đầu vòng, 24.1 mm nếu ở giữa vòng.
- **Bước nhảy khi mất đồng bộ**: stamp nhảy $T+\ell=218$ ms (giả định $\ell=10$ ms). Ở 0.4 rad/s, vòng quét xoay đột ngột 5.0° so với `/odom`.
- **$\beta=90°$**: tia 89 đo lúc 207.8 ms nhưng tia 90 đo lúc 0 ms.

### 3.4.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Xe đứng yên thì `/scan` khớp tường, xoay thì tường xoay theo rồi trở về | Stamp lệch | Xoay tại chỗ đều, xem tường trong RViz với Fixed Frame `odom` |
| RViz báo `Message Filter dropping message`, lý do `the timestamp on the message is earlier than all the data in the transform cache` | Stamp là giờ ESP32 tính từ lúc bật nguồn, chưa đồng bộ | So `header.stamp` với `date +%s` |
| Nhảy góc đột ngột mỗi khi Wi-Fi chập chờn | Chuyển giữa hai kiểu stamp khác nghĩa (đầu vòng và cuối vòng) | Trừ $T$ khi dùng giờ nhận, như bản sửa ở mục 3.4.4 |
| Dùng `now()` cho tiện | Đó là giờ nhận gói, không phải giờ đo | Chỉ dùng `now()` khi xe luôn đứng yên |

### 3.4.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Gói tới lúc 100.000 s, T = 208.3 ms, trễ giả định 10 ms, đồng hồ chưa đồng bộ. header.stamp phải là bao nhiêu?</summary>

$t_s=100.000-0.010-0.2083=99.7817$ s.
</details>

<details markdown="1">
<summary markdown="span">2. Với vòng quét đó, tia 180 được đo lúc nào (s = +1, β = 0)?</summary>

$\lambda_{180}=\frac{180}{360}=0.5$, nên $t=99.7817+0.1042=99.8858$ s.
</details>

<details markdown="1">
<summary markdown="span">3. Chiều đi Wi-Fi trễ 12 ms, chiều về 4 ms. NTP ước lượng độ lệch đồng hồ sai bao nhiêu? Client có biết không?</summary>

Sai $\frac{12-4}{2}=4$ ms. Client chỉ thấy tổng 16 ms, nên biết sai số **không quá** 8 ms, không biết con số thật. Ở 0.4 rad/s, 4 ms là 0.09°, bỏ qua được.
</details>

<details markdown="1">
<summary markdown="span">4. Chưa có node khử méo. Đặt stamp ở giữa vòng thay vì đầu vòng được lợi gì?</summary>

Sai số RMS giảm một nửa (từ $T/\sqrt3$ xuống $T/\sqrt{12}$), và cả vòng quét không còn bị xoay ảo $\omega T/2$. Méo thì vẫn còn: nửa đầu lệch một phía, nửa sau lệch phía kia.
</details>

## 3.5. Khử méo do chuyển động (de-skew) {#deskew}

### 3.5.1. Bài toán

#### Tại sao cần

LiDAR rẻ quay chậm. Trong 208 ms của một vòng, xe xoay 0.4 rad/s đã quay thêm 4.8°. Tia đầu và tia cuối cùng nhìn một hướng nhưng thấy bức tường ở hai chỗ khác nhau. Trong phòng giả lập, điểm quét lệch tới 29 cm.

SLAM nhìn vòng quét méo đó dễ vẽ tường dày hoặc tường đôi. AMCL thì chấm điểm sai cho hạt đúng ([Bước 8](04_amcl.md#462-tham-so-chinh-inh) đo được phần thiệt hại này).

#### Hình dung

Chụp ảnh toàn cảnh khi đang ngồi trên xe chạy: mỗi dải ảnh được chụp từ **một chỗ đứng khác nhau**, nên ghép thẳng vào nhau thì nhà cửa bị cong. Nhưng nếu biết lúc chụp từng dải mình đứng ở đâu, ta tính lại được: "dải này nếu chụp từ **giữa đường** thì nằm ở đâu".

Khử méo là làm đúng việc đó cho từng tia, với "mình đứng ở đâu" lấy từ odometry.

```mermaid
flowchart LR
    A["Điểm p_i<br/>LiDAR lúc t_i"] -->|"T_BL"| B["Thân xe<br/>lúc t_i"]
    B -->|"T_OB(t_i)"| C["odom<br/>(đứng yên)"]
    C -->|"T_OB(t*) đảo"| D["Thân xe<br/>lúc t*"]
    D -->|"T_BL đảo"| E["Điểm p_i*<br/>LiDAR lúc t*"]
```

#### Vào và ra

- **Vào**: điểm $\mathbf p_i$ đo lúc $t_i$, mỗi điểm nằm trong $L$ **tại thời điểm của nó**; tư thế $\mathbf T_{OB}(t)$ từ `/odom`.
- **Ra**: cùng các điểm đó, biểu diễn trong $L$ tại một thời điểm duy nhất $t^*$.

### 3.5.2. Mô hình toán và dẫn xuất

Vật đứng yên có tọa độ cố định trong `odom`. Viết tọa độ đó theo hai thời điểm:

$$
\mathbf T_{OL}(t^*)\,\mathbf p_i^*=\mathbf T_{OL}(t_i)\,\mathbf p_i,\qquad \mathbf T_{OL}(t)=\mathbf T_{OB}(t)\,\mathbf T_{BL}
$$

$$
\boxed{\mathbf p_i^*=\mathbf T_{BL}^{-1}\,\mathbf T_{OB}(t^*)^{-1}\,\mathbf T_{OB}(t_i)\,\mathbf T_{BL}\,\mathbf p_i}
$$

Đọc công thức từ **phải sang trái**, đúng thứ tự mũi tên trong sơ đồ: đưa điểm từ LiDAR ra thân xe, từ thân xe ra `odom` theo tư thế **lúc đo**, rồi quay về thân xe theo tư thế **lúc $t^*$**, rồi về LiDAR. Frame `odom` chỉ là trạm trung chuyển đứng yên; nếu xe không chạy thì hai phép ở giữa triệt tiêu và $\mathbf p_i^*=\mathbf p_i$.

**Độ lớn của méo.** Với $\Delta t=t_i-t^*$ nhỏ, khai triển bậc nhất theo twist của $L$. Khi $\psi_m=0$ và $m_y=0$, vận tốc của gốc $L$ là $(v,\ \omega m_x)$, nên:

$$
\mathbf p_i^*-\mathbf p_i\approx\Delta t\begin{bmatrix}v-\omega\,p_y\\ \omega\,(m_x+p_x)\end{bmatrix}
$$

Đây chính là công thức vận tốc của một điểm gắn với thân ở [chương 1](01_diff_drive_odometry.md#122-mo-hinh-toan-va-dan-xuat), nhân với thời gian $\Delta t$. Điểm nằm tại $(m_x+p_x,\ p_y)$ trong thân xe.

Phần do quay tỉ lệ với tầm đo $r$, nên xe quay chậm vẫn hại hơn xe chạy thẳng. Ở 0.4 rad/s, méo vượt một ô 5 cm ngay từ $r=\frac{0.05}{\omega T}=0.6$ m.

**Mệnh đề 4.** Nếu $v,\omega$ không đổi trong vòng quét thì khử méo không phụ thuộc sai lệch chung của đồng hồ.
*Chứng minh.* Với twist không đổi $\boldsymbol\xi$, $\mathbf T_{OB}(t^*)^{-1}\mathbf T_{OB}(t_i)=\operatorname{Exp}\big(\boldsymbol\xi(t_i-t^*)\big)$. Cộng cùng một lượng $\varepsilon$ vào $t_i$ và $t^*$ thì hiệu không đổi. ∎
Đồng hồ lệch chỉ đặt cả vòng quét sai chỗ một lượng $\boldsymbol\xi\varepsilon$, không làm méo thêm.

**Hai hệ quả bậc nhất:**

- Tốc độ góc của odometry sai $x$ % thì méo còn lại $x$ % so với ban đầu.
- Hiểu ngược chiều quét thì $\Delta t$ đổi dấu quanh giữa vòng và méo **tăng gấp đôi**.

**Lấy $\mathbf T_{OB}(t_i)$.** Có hai cách: nội suy tuyến tính các mẫu `/odom`, hoặc coi $v,\omega$ không đổi quanh $t^*$ rồi dùng công thức cung tròn của chương 1. Với gia tốc góc $\alpha$ và chu kỳ `/odom` là $h$, sai số hướng lớn nhất lần lượt là $\frac{\alpha h^2}{8}$ và $\frac{\alpha (T/2)^2}{2}$.

**Đường nối của vòng quét.** Trong một vòng, xe quay thêm $\omega T$, nên các tia phủ $2\pi+\omega T$ của môi trường. Quay cùng chiều quét thì có một cung được quét hai lần. Quay ngược chiều thì cung đó bị bỏ trống.

### 3.5.3. Mã giả

```text
function DESKEW(ranges, t_s, T, odom_buffer):
    wait until odom_buffer covers [t_s, t_s + T]
    t_ref <- t_s + T/2
    T_ref <- POSE(odom_buffer, t_ref) * T_BL
    for each finite ray i:
        T_i <- POSE(odom_buffer, t_s + lambda_i * T) * T_BL
        p*[i] <- inverse(T_ref) * T_i * p[i]
    out <- nearest range per angular bin of p*
    publish out with stamp = t_ref, time_increment = 0
```

### 3.5.4. Code chạy được

```python title="docs/scripts/ch03_lidar.py"
--8<-- "docs/scripts/ch03_lidar.py:deskew"
```

Node ROS 2 dùng các hàm trên, `[Đề xuất mới - chưa có trong repo gốc]`:

```python title="docs/scripts/ch03_deskew_node.py"
--8<-- "docs/scripts/ch03_deskew_node.py:node"
```

Để dùng với repo A, chạy node này rồi trỏ `scan_topic` và `topic` sang `/scan_deskewed` ở `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml:14` và `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:40,187,224`.

!!! warning "Chỉ sửa `time_increment` là chưa đủ"
    `transformLaserScanToPointCloud` của `laser_geometry` có bù chuyển động, nhưng tài liệu trong header yêu cầu frame đích phải là frame **cố định**. Kết quả chạy `ch03_laser_geometry.cpp`, xe quay 0.4 rad/s, tường cách 3 m:

    | Frame đích | `time_increment` | Điểm bị dời | Sai số so với thật |
    |---|---|---|---|
    | `odom` | 0 | 0 mm | 259.87 mm |
    | `odom` | 0.579 ms | 259.87 mm | **0.11 mm** |
    | `laser_frame` | 0.579 ms | **0 mm** | không được bù |

    Obstacle layer của Nav2 Humble gọi hàm này với đích là `frame_id` của chính message, tức `laser_frame`. Suy ra `time_increment` đúng cũng không giúp gì cho costmap. Cách Nav2 gọi hàm lấy từ trích đoạn nguồn trên api.nav2.org qua kết quả tìm kiếm; chưa mở được trang gốc và chưa chạy Nav2. AMCL và slam_toolbox chưa được kiểm chứng. Khử méo trước khi publish thì không phụ thuộc vào cách từng node xử lý.

### 3.5.5. Phân tích

- **Độ phức tạp**: $O(N\log M)$ với $M$ mẫu `/odom` trong bộ đệm, bộ nhớ $O(N+M)$. Trễ thêm tối đa một chu kỳ `/odom` (33 ms) để có mẫu sau khi quét xong.
- **Tham số**:
    - $t^*$: giữa vòng cho dịch chuyển nhỏ nhất, nên ít tia rơi sang bin khác nhất.
    - Nguồn tư thế: nội suy `/odom` tốt hơn twist không đổi khi xe đang tăng tốc.
    - Dạng đầu ra: `LaserScan` phải làm tròn góc, sai số ngang RMS 5.0 mm cho mỗi mét tầm đo, tối đa 8.7 mm. `PointCloud2` giữ nguyên điểm, dùng khi node phía sau hỗ trợ.
- **Điều kiện thất bại**:
    - **Trượt bánh**: `/odom` sai nên khử méo cũng sai theo. Một gyro sửa được phần quay, nhưng repo A không có IMU.
    - **Vật chuyển động**: công thức giả định vật đứng yên trong `odom`.
    - **Thiếu `/odom` đầu vòng**: node bỏ vòng quét và cảnh báo.
    - **Stamp của scan nằm trong tương lai** (đồng hồ ESP32 nhanh): node chờ `/odom` tới kịp nên ra kết quả trễ, hoặc bỏ scan khi hàng đợi 5 vòng bị đầy.
    - **Hiểu ngược chiều quét hoặc sai $\beta$**: xấu hơn không làm gì. Phải khai `clockwise` và `yaw_offset_deg` giống firmware.
    - **Xe chòng chành** (roll, pitch): mô hình phẳng không bù được.

### 3.5.6. Ví dụ tính số

**Một tia.** $v=0.2$ m/s, $\omega=0.4$ rad/s, tường bên trái $\mathbf p=(0,3)$ m, đo ở 1/4 vòng nên $\Delta t=\frac T4-\frac T2=-52.08$ ms:

$$
\Delta\mathbf p\approx-0.05208\begin{bmatrix}0.2-0.4\cdot3\\ 0.4\cdot0.128\end{bmatrix}=\begin{bmatrix}52.08\\ -2.67\end{bmatrix}\ \text{mm}
$$

Công thức chính xác cho $(52.05,\ -3.21)$ mm. Tính theo đúng bốn mũi tên của sơ đồ, gộp hai phép ở giữa thành chuyển động của xe từ $t^*$ tới $t_i$:

1. Ra thân xe: $(0,3)+(0.128,0)=(0.128,\ 3)$ m.
2. Từ $t^*$ lùi về $t_i$ là $-52.08$ ms: xe đi $0.2\cdot(-0.05208)=-10.4$ mm và xoay $0.4\cdot(-0.05208)=-0.02083$ rad $=-1.19°$.
3. Áp chuyển động đó vào điểm: $(0.128\cos1.19°+3\sin1.19°-0.0104,\ -0.128\sin1.19°+3\cos1.19°+0.0001)=(0.1801,\ 2.9968)$ m.
4. Về LiDAR: $(0.1801-0.128,\ 2.9968)=(0.0521,\ 2.9968)$ m.

So với điểm đo $(0,3)$: dời $52.05$ mm theo $x$, $-3.21$ mm theo $y$. Bức tường không dời; chỗ đứng để nhìn nó mới dời.

**Cả vòng quét** trong phòng giả lập. Mỗi ô là sai số vị trí điểm trong `odom`, RMS / lớn nhất, đơn vị mm. $v$ tính bằng m/s, $\omega$ bằng rad/s. Cột tăng tốc xuất phát từ đứng yên với 0.8 m/s² và 2 rad/s², là giới hạn gia tốc của Nav2 trong repo A (`_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml:317`).

| Cách làm | $v=0.2$ | $\omega=0.4$ | $v=0.3$, $\omega=0.4$ | Tăng tốc |
|---|---|---|---|---|
| Không khử, stamp đầu vòng (repo A, đã đồng bộ) | 24 / 42 | 126 / 292 | 143 / 314 | 55 / 152 |
| Không khử, stamp lúc nhận (repo A, chưa đồng bộ) | 26 / 44 | 152 / 331 | 140 / 313 | 97 / 185 |
| Không khử, stamp giữa vòng | 12 / 21 | 73 / 146 | 74 / 149 | 39 / 113 |
| Khử, nội suy `/odom` 30 Hz | 0 / 0 | 0 / 0 | **0.01 / 0.02** | **0.3 / 1.0** |
| Khử, twist không đổi | 0 / 0 | 0 / 0 | 0 / 0 | 16 / 38 |
| Khử, tốc độ góc sai +5 % | 0 / 0 | 3.6 / 7.3 | 3.6 / 7.2 | 1.9 / 5.5 |
| Khử, hiểu ngược chiều quét | 24 / 42 | 146 / 292 | 147 / 298 | 75 / 153 |

- **Hướng bị xoay ảo** ở cột $v=0.3$, $\omega=0.4$: $-2.4°$ với stamp đầu vòng, $+2.6°$ với stamp lúc nhận, gần $0°$ với stamp giữa vòng. Lý thuyết cho phòng tròn là $\mp\omega T/2=\mp2.39°$.
- **Khi tăng tốc**, sai số hướng của nội suy 30 Hz là 0.28 mrad, của twist không đổi là 10.9 mrad.
- **Sau khi chia lại thành `LaserScan`** ($v=0.3$, $\omega=0.4$): sai số khoảng cách từng tia giảm từ 17.7 xuống 3.2 mm (trung vị) và từ 75.2 xuống 21.8 mm (bách phân vị 90). Phần còn lại do làm tròn góc.
- **Tia trống**: 4 trên 360 tia ở ±0.4 rad/s, 30 tia ở 3.0 rad/s. Đường nối rộng 4.8° và 35.8°.

### 3.5.7. Bẫy hay gặp

| Triệu chứng | Nguyên nhân hay gặp | Cách kiểm tra |
|---|---|---|
| Khử xong méo **gấp đôi** | Ngược chiều quét, hoặc nhân nghịch đảo nhầm bên | Đổi dấu $\Delta t$ thử một lần: hết méo thì đúng là lỗi này |
| Khử xong vẫn méo như cũ | Mọi tia đang dùng cùng một $t_i$, hoặc quên tính $\lambda_i$ | In $t_i$ của tia 0 và tia 359, phải cách nhau gần $T$ |
| Khử hai lần | Node đã khử, nhưng `time_increment` của bản xuất ra khác 0 nên node sau khử tiếp | Bản xuất ra phải có `time_increment = 0` |
| Đi thẳng thì tốt, xoay thì vẫn lệch | $L$ hoặc tốc độ góc của odometry sai | Sửa `/odom` trước ([mục 1.5](01_diff_drive_odometry.md#calibration)) |
| Node báo thiếu odometry | Đòi tư thế ở cuối vòng khi mẫu `/odom` đó chưa tới | Đợi thêm một chu kỳ `/odom` rồi mới xử lý |

### 3.5.8. Tự kiểm tra

<details markdown="1">
<summary markdown="span">1. Xe chạy thẳng 0.3 m/s, không xoay. Tia đầu và tia cuối lệch nhau bao nhiêu? Có phụ thuộc khoảng cách tới tường không?</summary>

$0.3\cdot0.2083=62$ mm, giống nhau cho mọi khoảng cách, vì $\omega=0$ nên chỉ còn số hạng $v\,\Delta t$.
</details>

<details markdown="1">
<summary markdown="span">2. Xe xoay 0.2 rad/s. Từ khoảng cách nào méo vượt một ô bản đồ 5 cm?</summary>

$r=\frac{0.05}{\omega T}=\frac{0.05}{0.2\cdot0.2083}=1.2$ m. Xoay chậm một nửa thì ngưỡng xa gấp đôi.
</details>

<details markdown="1">
<summary markdown="span">3. Đồng hồ ESP32 lệch 50 ms. Vòng quét sau khi khử có còn méo không? Còn sai gì?</summary>

Nếu xe chạy đều thì không méo (Mệnh đề 4): mọi tia cùng lệch giờ như nhau nên hiệu thời gian vẫn đúng. Nhưng cả vòng quét bị đặt sai chỗ $\boldsymbol\xi\cdot50$ ms: ở 0.4 rad/s là 1.1°.
</details>

<details markdown="1">
<summary markdown="span">4. Một người đi ngang trước xe trong lúc quét. Khử méo có đưa người đó về đúng chỗ không?</summary>

Không. Công thức dựa vào việc vật đứng yên trong `odom`. Người vẫn bị đặt ở chỗ lúc tia chạm vào. Tường phía sau thì vẫn được sửa đúng.
</details>

## 3.6. Đối chiếu với các repo

| Chủ đề | Repo A hiện tại | Đề xuất |
|---|---|---|
| Tách khung | Đúng, không mất khung nguyên vẹn | Giữ nguyên |
| Gom vòng, $+\infty$ cho tia trống | Đúng | Giữ $\beta=0$, khai góc lắp trong `lidar_yaw` |
| Stamp khi mất đồng bộ | Giờ nhận gói, lệch $T+\ell$ so với chế độ thường | Trừ `scan_time` `[Đề xuất mới - chưa có trong repo gốc]` |
| `max_stamp_skew` | 1.0 s, quá rộng | Trừ `scan_time` rồi hạ xuống 0.1 đến 0.2 s `[Đề xuất mới - chưa có trong repo gốc]` |
| Méo do chuyển động | Không bù, `time_increment` = 0 | Node khử méo `[Đề xuất mới - chưa có trong repo gốc]`. Tạm thời: `time_offset: 0.104` |

**Repo B** không có LiDAR quét mà dùng cảm biến `rangefinder` một tia của MuJoCo (`_references/sorting-robot-sim/models/robot/robot.xml:112-118`), nên không có méo trong vòng quét. **Repo C** không có LiDAR.

## Nguồn

- [sensor_msgs/LaserScan (Humble)](https://docs.ros.org/en/ros2_packages/humble/api/sensor_msgs/msg/LaserScan.html): đọc trực tiếp file `LaserScan.msg` trong gói `ros-humble-sensor-msgs` 4.9.2 của RoboStack.
- [laser_geometry](https://index.ros.org/p/laser_geometry/): đọc header `laser_geometry.hpp` trong gói `ros-humble-laser-geometry` 2.4.1 của RoboStack.
- [REP 117: Informational Distance Measurements](https://reps.openrobotics.org/rep-0117/). Chỉ đọc qua kết quả tìm kiếm.
- [Nav2 Humble, `obstacle_layer.cpp`](https://api.nav2.org/nav2-humble/html/obstacle__layer_8cpp_source.html). Chỉ đọc trích đoạn qua kết quả tìm kiếm.
- [micro-ROS utilities](https://micro.ros.org/docs/tutorials/programming_rcl_rclc/micro-ROS): đồng bộ thời gian dựa trên NTP. Chỉ đọc qua kết quả tìm kiếm.
- O. Salem, E. Giacomini, L. Brizi, L. Di Giammarino, G. Grisetti, [Enhancing LiDAR performance: Robust De-skewing Exclusively Relying on Range Measurements](https://arxiv.org/abs/2303.07312), 2023: khử méo LiDAR 2D giá rẻ không cần odometry. Chỉ đọc phần tóm tắt.
