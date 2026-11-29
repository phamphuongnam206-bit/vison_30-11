# Bản né vòng cung 29/11/2026 (chưa thử trên xe, đang để riêng)

Cải tiến trên firmware gốc, người dùng chọn quay về bản ổn định nên chưa dùng:

- Lúc chờ START xe vẫn tính vị trí, gửi dòng CSV 4 lần/s (web vẽ xe khi đẩy tay).
- BLE: gửi vị trí 5 lần/s khi chạy (`BleLogMs` 200). Lệnh `$ZERO`: đặt vị trí về START khi đang chờ.
- Tắt tự đổi baud (chữ "OK+CONN" của module BLE làm xe đổi baud mỗi giây).
- Lề lọc sàn VL53 20 mm (thay 30).
- Né vòng cung (pha `ORBIT`, log `#ORBIT,id,LEFT|RIGHT,r`): khi sidestep không lập được, xe chạy chậm
  tới 20 cm trước tâm hộp, dừng, xoay theo tiếp tuyến, chạy cung tròn r 150–240 mm rồi về lộ trình.
  Mô phỏng với mức sàn thật: 6/16 vị trí hộp giữa đường né được (đoạn N3 → GOAL).
- Tắt điều kiện dừng `STUCK`. Bỏ `fitStart` (START_FIX đang tắt) để có flash: 62560 / 63488 B.

Dùng lại: chép 4 file về `src/test_static_route.cpp`, `src/static_route/localize.h`, `platformio.ini`,
`test/static_route_host.cpp`, chạy `python tools/run_host_tests.py`, rồi nạp.
