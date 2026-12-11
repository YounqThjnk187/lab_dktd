LAB 5 — CE212.R11 — NHÓM 8 — DUAL AXIS SOLAR TRACKER

NỘI DUNG
- Lab5_Bao_cao_FSM_Solar_Tracker.docx: báo cáo Word, chỉnh sửa được.
- Lab5_Bao_cao_FSM_Solar_Tracker.pdf: báo cáo PDF.
- FSM_State_Diagram.png: sơ đồ FSM.
- Lab5_SolarTracker/Lab5_SolarTracker.ino: firmware dựng lại từ v4.ino theo báo cáo Lab 5.
- Serial_Monitor/: 7 hình log mô phỏng T1–T7 và log văn bản đầy đủ tương ứng.
- simulation/: chương trình kiểm thử C++ và stub phần cứng.

PHẠM VI KIỂM CHỨNG
Tất cả ảnh Serial Monitor là ảnh trích từ kết quả chạy chương trình trên máy tính với stub ADC, nút nhấn, PWM, đồng hồ và WDT; không phải ảnh đo từ ESP32 thật. T1–T7 đều đạt assert trong mô phỏng. T6 không chứng minh reset/reboot vật lý; cần kiểm tra trực tiếp nếu giảng viên yêu cầu. Firmware chưa được biên dịch bằng toolchain Arduino hoặc nạp lên ESP32 trong lần kiểm thử này. Không có link video.

CHẠY LẠI MÔ PHỎNG (g++ C++17, Linux/macOS hoặc môi trường tương đương)
Tại thư mục chứa README:
  g++ -std=c++17 -I simulation/stubs simulation/test_fsm.cpp -o /tmp/lab5_test
  for i in 1 2 3 4 5 6 7; do /tmp/lab5_test "$i"; done

THỬ PHẦN CỨNG
Xem mục 8–10 trong báo cáo. Mở sketch bằng Arduino IDE, chọn ESP32 Dev Module, Serial 115200 baud, Newline. Nguồn servo 5 V ổn định và GND chung với ESP32. Khi thử HANG, tháo tải cơ khí và có phương án ngắt nguồn độc lập. Chỉ thay hình mô phỏng bằng ảnh thật sau khi tự thực nghiệm.
