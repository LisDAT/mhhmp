================================================================================
HƯỚNG DẪN CHẠY MÔ PHỎNG MỤC 2.4 - HOẠCH ĐỊNH QUỸ ĐẠO ROBOT SCARA 4-DOF
Nhóm thực hiện: Nhóm 5
================================================================================

1. YÊU CẦU PHẦN MỀM
--------------------------------------------------------------------------------
- MATLAB / Simulink (khuyến nghị phiên bản R2022b trở lên).
- Toolbox bắt buộc: Simscape và Simscape Multibody (để hiển thị mô phỏng 3D).

2. CẤU TRÚC THƯ MỤC 2.4
--------------------------------------------------------------------------------
Thư mục gồm 03 thư mục con tương ứng với 03 quỹ đạo khảo sát trong báo cáo:
  (1) Quỹ đạo 1_Đường thẳng : Quỹ đạo đường thẳng 3D nội suy đa thức bậc 3
  (2) Quỹ đạo 2_Hình vuông  : Quỹ đạo hình vuông 3D đa thức bậc 3 từng đoạn
  (3) Quỹ đạo 3_Xoắn ốc     : Quỹ đạo xoắn ốc 3D nội suy đa thức bậc 5

Trong mỗi thư mục con đều có đầy đủ các tệp:
- quydao_1_donghoc4khop.m (hoặc quydao_2_... / quydao3_...):
      Script MATLAB tính toán động học, vẽ đồ thị và tự động chạy mô phỏng 3D.
- SCARA_ROBOT_DataFile.m    : Tệp thông số hình học, khối lượng, quán tính CAD.
- SCARA_ROBOT_QDX.slx       : Mô hình Simulink / Simscape Multibody 3D (X = 1,2,3).
- Khau1_... đến Khau5_... (.STEP): 05 tệp chi tiết CAD 3D của robot SCARA.

3. CÁC BƯỚC CHẠY MÔ PHỎNG (ÁP DỤNG CHO TỪNG QUỸ ĐẠO)
--------------------------------------------------------------------------------
Ví dụ với "Quỹ đạo 1_Đường thẳng" (Quỹ đạo 2 và 3 thực hiện tương tự):

Bước 1: Mở MATLAB và đặt thư mục hiện hành (Current Folder) trỏ đúng vào thư mục
        của quỹ đạo cần chạy (ví dụ: ...\Câu 2\2.4\Quỹ đạo 1_Đường thẳng).

Bước 2: Mở và nhấn Run tệp kịch bản chính:
        - Quỹ đạo 1: quydao_1_donghoc4khop.m
        - Quỹ đạo 2: quydao_2_donghoc4khop.m
        - Quỹ đạo 3: quydao3_donghoc4khop.m

Bước 3: Quan sát kết quả (tự động hoàn toàn):
        Chương trình sẽ tự động nạp SCARA_ROBOT_DataFile.m, vẽ bộ 06 đồ thị
        động học 4 khớp (vị trí, vận tốc, gia tốc), đồng thời mở mô hình
        SCARA_ROBOT_QDX.slx và bật cửa sổ Mechanics Explorer hiển thị chuyển
        động 3D của cánh tay robot bám theo vệt quỹ đạo màu đỏ (T = 4.0 s).

        (Lưu ý: Sau khi chạy xong, có thể nhấn nút Play trên thanh điều khiển
        của Mechanics Explorer để xem lại chuyển động 3D mà không cần Run lại).

4. LƯU Ý QUAN TRỌNG KHI CHẠY
--------------------------------------------------------------------------------
- Không đổi tên hoặc tách rời 05 tệp .STEP và SCARA_ROBOT_DataFile.m khỏi thư
  mục chứa tệp .slx vì Simscape Multibody đọc trực tiếp các tệp này để dựng 3D.
- Khi chuyển sang chạy thư mục quỹ đạo tiếp theo, nên đóng cửa sổ mô phỏng cũ
  (hoặc gõ lệnh "bdclose all; clear; clc;" tại Command Window) để giải phóng
  bộ nhớ và tránh xung đột biến giữa các quỹ đạo.
- Nếu MATLAB báo lỗi không đọc được tệp .STEP do đường dẫn chứa ký tự tiếng
  Việt có dấu, vui lòng sao chép thư mục ra đường dẫn không dấu (ví dụ:
  D:\SCARA_QD1) rồi thực hiện lại từ Bước 1.
================================================================================