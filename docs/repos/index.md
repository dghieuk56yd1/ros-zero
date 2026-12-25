# Ba robot thật

Trang mục lục của **tầng 5** (Bước 17 đến 19). Mổ xẻ từng repo tham chiếu theo code thật, dựa trên [bản kiểm kê](../00_audit_inventory.md). Ba trang độc lập, cùng một khung bảy mục: chỉ quan tâm một robot thì đọc riêng trang đó, sau khi xem khung "Cần có trước" ở đầu trang.

| Trang | Robot thật sự là gì | Điều đáng đọc nhất |
|---|---|---|
| [Bước 17. Xe AMR dùng ESP32 (Repo 1)](01_esp32_4wd_amr_deep_dive.md) | hai bánh vi sai và một bánh tự lựa, ESP32 chạy micro-ROS, LiDAR qua UDP | chuỗi trễ từ vật cản tới bánh, vì sao costmap cho xe đi sát tường |
| [Bước 18. Đội AGV phân loại hàng (Repo 2)](02_sorting_robot_sim_deep_dive.md) | 40 AGV trong MuJoCo, điều phối bằng A\* theo thời gian; không có tay gắp, không có camera | lỗi quay 180° dưới gầm máng, nút thắt giao việc |
| [Bước 19. Tay máy có camera ở cổ tay (Repo 3)](03_esp32_eye_in_hand_arm_deep_dive.md) | tay 5 trục servo hobby, camera USB ở cổ tay | từ ảnh tới góc servo: IBVS, IK và sai số từng khâu |

Khung chung: (1) kiến trúc, (2) giải phẫu thuật toán, (3) hệ tọa độ, QoS và thời gian, (4) lỗi tiềm ẩn và trường hợp biên, (5) lộ trình nâng cấp 3 cấp độ, (6) giao thức đo, (7) kiểm chứng chéo trên MuJoCo.

- [Phụ lục: toàn bộ tham số YAML](yaml_parameters.md)

!!! info "Trạng thái"
    Đủ ba trang. Các con số đo trong trang lấy từ code của repo biên dịch hoặc chạy trong mô phỏng. **Chưa có phép đo nào trên robot thật.**
