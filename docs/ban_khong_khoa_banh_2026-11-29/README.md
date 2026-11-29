# Bản không khóa bánh (30/11/2026)

Code chính `test_static_route` sau khi bỏ hết điều kiện khóa bánh. Bản trước nằm ở `docs/ban_truoc_khong_khoa_banh_2026-11-29/`.
Cờ trong `platformio.ini`: `-DSTATIC_ROUTE_NO_STOP` (không khóa) và `-DSTATIC_ROUTE_NO_MAP` (không lưu map vào flash).

- MPU mất mẫu: xe KHÔNG dừng. Hướng tính bằng 2 encoder, MPU được reset / cấu hình lại xen kẽ 5 lần/s, có mẫu là dùng gyro lại.
  Web vẫn thấy `#WARN,MPU_STALE` (tối đa 1 dòng / 2 s). Chưa hiệu chuẩn được gyro thì cũng dùng encoder (`#WARN,NO_GYRO` / `GYRO_NOT_STILL`), vào WAIT_START chứ không FAULT.
- Bỏ: ENCODER_JUMP (mẫu nhảy bị bỏ qua), WHEEL_*_STALL_DIR, STUCK, CONTROL_TIMEOUT, SYSTICK_GUARD, MPU_INIT / RANGE_INIT FAULT.
  Không còn dây an toàn nào cắt motor: chỉ SW1, `$STOP` và về đích mới dừng xe.
- Không lưu map vào flash: không ghi flash, không dừng vòng lặp ~0,1 s; `$MAP` trả `#MAP_EMPTY`. Web vẫn nhận #HIT, #BEAM_FIT, #WARN, vị trí, CSV.
- Lọc Kalman 1-D cho 4 tia VL53 (phát hiện vật cản, tiếng vọng sàn); chỉnh vị trí theo hộp cố định vẫn dùng số đo thô.
- Khởi động 4 VL53: mỗi cảm biến thử lại, lượt 2 thử lại cảm biến lỗi; không còn FAULT, cảm biến thiếu hiện -2.
- PI: KP 0,018 / 0,022, KI 0,078 / 0,085 (tune trên web dieu_khien).
- Flash 60672 B (trước 63192), RAM 6996 B (trước 9044).
- Bám lại đường: lệch > ~30 mm hoặc > ~15° thì xe không dừng-xoay nữa mà nhắm vào điểm phía trước trên đường (pure pursuit), pha trộn dần vào công thức cũ; lệch quá 60 mm / 30° là hoàn toàn pure pursuit. Kịch bản `recover-*`: đẩy lệch 40 mm / 50° / 120° rồi xe về đúng đường và tới đích.
- Thông số đo 30/11: CPM 6,043 / 5,498 xung/mm, TRACK 90, PI KP 0,018 / 0,018, KI 0,082 / 0,081, I_MAX 40 (code chính và dieu_khien_web); HOLD_GAIN 8 (dieu_khien_web).
