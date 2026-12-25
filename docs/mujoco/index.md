# Mô phỏng bằng MuJoCo

Trang mục lục của **tầng 4** (Bước 13 đến 16). Từ file URDF của robot tới mô phỏng đủ tin để chỉnh thuật toán trước khi đụng vào phần cứng. Đọc theo thứ tự.

```mermaid
flowchart LR
    A["01. Mô hình<br/>URDF thành MJCF"] --> B["02. Vật lý<br/>tiếp xúc, bộ giải"] --> C["03. ROS 2<br/>bridge, /clock, cảm biến"] --> D["04. Robot thật<br/>đo tham số, trễ, nhiễu"]
    D -->|"sửa tham số"| A
```

| Trang | Trả lời câu hỏi | Script |
|---|---|---|
| [Bước 13. Mô hình MJCF từ URDF (01)](01_mjcf_modeling_urdf2mjcf.md) | Mỗi thẻ XML nghĩa là gì? Vì sao URDF nạp vào thì sai? | [`mujoco_urdf2mjcf.py`](../scripts/mujoco_urdf2mjcf.py), [`mujoco_robots.py`](../scripts/mujoco_robots.py) |
| [Bước 14. Tiếp xúc và bộ giải (02)](02_physics_contacts_solvers.md) | Vì sao vật trôi khỏi tay kẹp? Bánh Mecanum mô phỏng thế nào? | [`mujoco_contact_lab.py`](../scripts/mujoco_contact_lab.py) |
| [Bước 15. Cầu nối ROS 2 (03)](03_python_cpp_ros2_bridge.md) | Làm sao để Nav2, RViz tưởng đây là robot thật? | [`mujoco_ros2_bridge_template.py`](../scripts/mujoco_ros2_bridge_template.py), [`mujoco_api_lab.py`](../scripts/mujoco_api_lab.py) |
| [Bước 16. Từ mô phỏng ra robot thật (04)](04_sim_to_real_sysid.md) | Các con số lấy ở đâu ra? Khi nào tin được mô phỏng? | [`mujoco_sysid.py`](../scripts/mujoco_sysid.py) |

**Mô hình của ba robot.** Chỉ `sorting-robot-sim` (repo B) có sẵn MJCF. Mô hình cho repo A và repo C do `mujoco_robots.py` dựng từ URDF gốc của chúng: `[Đề xuất mới - chưa có trong repo gốc]`.

!!! info "Trạng thái"
    Đủ bốn trang. Code chạy trên MuJoCo 3.17.0 (bản cuối cho Python 3.10 của Ubuntu 22.04) và 4.2.0, bridge đã chạy trên ROS 2 Humble. **Chưa có phép đo nào trên robot thật**: tham số động cơ trong các mô hình là giá trị giả định, phải đo lại theo trang 04.
