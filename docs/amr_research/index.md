# Nâng cấp và nghiên cứu AMR

Trang mục lục của **tầng 6** (Bước 21, 22). Hai nghiên cứu nối tiếp [Repo 1](../repos/01_esp32_4wd_amr_deep_dive.md): làm cho xe **ước lượng và điều khiển** tốt hơn, rồi làm cho xe **đi được mọi hướng**.

| Trang | Câu hỏi | Script |
|---|---|---|
| [Bước 21. Nâng cấp thuật toán 4WD (AMR 1)](01_algorithm_upgrades.md) | Từ Nav2 mặc định, sửa gì thì được bao nhiêu? | [`amr_upgrades_lab.py`](../scripts/amr_upgrades_lab.py), [`amr_lowlevel_lab.py`](../scripts/amr_lowlevel_lab.py) |
| [Bước 22. Chuyển sang bánh Mecanum (AMR 2)](02_mecanum_wheel_branch.md) | Đổi được gì, mất gì, sửa dòng nào? | [`mecanum_lab.py`](../scripts/mecanum_lab.py), [`mecanum_kinematics.h`](../scripts/mecanum_kinematics.h) |

Mỗi trang tách rõ **mốc baseline kiểu khóa học** (chạy được Nav2 cho xe vi sai) với **phần vượt ra ngoài**. Hãy có [số đo baseline](../roadmap.md#baseline) trước.

!!! info "Trạng thái"
    Đủ hai trang. Cả hai là `[Đề xuất mới - chưa có trong repo gốc]`: repo A thật là xe **hai bánh vi sai và một bánh tự lựa**, không phải 4WD. Mọi số liệu là mô phỏng, **chưa đo trên xe thật**.
