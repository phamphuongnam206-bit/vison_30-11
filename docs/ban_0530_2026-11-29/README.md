# Firmware bản 05:3x ngày 29/11/2026 (đi cùng web bản 05:26, commit b7fcf9f)

Bản người dùng chạy về đích ("code lần này chạy khá ok") và dùng để đo cảm biến khi xe đứng yên.
Build 63132 / 63488 B (dựng lại từ bản lưu, cùng kích thước với lần nạp lúc đó).

So với bản ổn định (gốc):
- Lúc chờ START (và sau khi về đích) xe vẫn tính vị trí và gửi dòng CSV 4 lần/s: web thấy cảm biến, xe, map khi đứng yên.
- BLE: gửi vị trí 5 lần/s khi chạy (`BleLogMs` 200). Lệnh `$ZERO`: đặt vị trí về START khi đang chờ.
- Tắt tự đổi baud. `-fmerge-all-constants`. Lề lọc sàn VL53 30 mm. Không có né vòng cung.

Nạp: chép `test_static_route.cpp` về `src/`, `platformio.ini` về gốc dự án, rồi `pio run -e test_static_route -t upload`.
