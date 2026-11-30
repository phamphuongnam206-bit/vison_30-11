# Bản V3 chạy tốt trên xe (30/11/2026, nạp lúc ~17:01)

Firmware `ne_vat_can_v3` (`src/ne_vat_can_v3/`), env `ne_vat_can_v3`. **ĐÃ ĐÓNG BĂNG: không sửa bản này nữa. Phát triển tiếp ở V4** (`src/ne_vat_can_v4/`, env `ne_vat_can_v4`).

Người dùng báo sau khi chạy thử: "khá tốt, ít va chạm, đã tìm được một số đường đi". Còn vài ca đặc biệt xe đứng lại và không tìm được đường; chỉnh tay xe về lại tuyến thì xe chạy tới đích (xem "Còn lỗi" bên dưới).

## Nội dung thư mục
- `firmware.bin`, `firmware.elf`: đúng file đã nạp (65152 B; flash 64856 B = 99,0 % của 64 KB, RAM 66,6 %). **Chỉ nằm trên máy**: `.gitignore` bỏ qua `*.bin` / `*.elf`, nên git không giữ chúng.
- SHA-256 của `firmware.bin`: `f445807de98fb33cfaabe0b837019214385c18cd1193fe32ee089a594da90c6e`. Build lại từ mã nguồn trong commit rồi so mã băm để biết có đúng bản này không (`sha256sum .pio/build/ne_vat_can_v3/firmware.bin`).

## Nạp lại đúng bản này
- Từ mã nguồn: `pio run -e ne_vat_can_v3 -t upload` (ST-Link, Windows).
- Từ file có sẵn: `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program docs/ban_v3_chay_tot_2026-11-30/firmware.bin 0x08000000 verify reset exit"`.

## Cấu hình của bản này (khác lần chạy V3 trước, đã bị chạy tệ)
- Tốc độ chạy thẳng `TARGET_L` 1500 / `TARGET_R` 1370 CPS (trước 2000 / 1827: bánh trái chạm trần PWM 130, xe rung, trôi trái).
- Hạ cả hai bánh giữ tỉ lệ rẽ khi bánh ngoài vượt `WHEEL_CAP_CPS` 1850; hệ số khuếch đại lái bị chặn theo tốc độ (`GAIN_SPEED_CAP` 1500).
- Hộp trong map cũng làm xe giảm tốc (`KNOWN_SLOW` 0,55).
- Giữ xe quá `ESCAPE_MS` 800 trong vùng cảnh giác (x sa bàn ≥ 900): tự thoát sang tuyến dự phòng (`REROUTE ... ESC`).
- **TẮT**: định vị nhẹ theo map (`LOC_ENABLE` 0), né nhẹ bằng 4 tia (`NUDGE_ENABLE` 0), chế độ T1–T13 coi mọi số đo là hộp đã biết (`ZONE_A_REACTIVE` 0). Mã của ba tính năng này nằm trong nguồn nhưng biên dịch loại ra; bật `NUDGE_ENABLE` làm flash tràn 660 B.
- Hình học xe (`CAR_*` 70/50/55/55 mm, `TRACK_MM` 90) và vị trí 4 VL53 vẫn là **giả định, chưa đo** (`GEOM_MEASURED` 0, cộng 15 mm dự phòng).

## Mô phỏng (không phải kết quả trên xe)
`tools/run_host_tests.py`: V3 host ALL PASS; detour ALL PASS (LOC tắt): 4 trường hợp vật lạ về đích, lưới 56 ô: 55 về đích, 1 giữ xe (ô 1250, 450), 0 chạm / vùng cấm. Lưu ý: phép đếm chạm cũ của mô phỏng chỉ tính khi tâm hộp nằm trong xe nên bỏ sót ca xe đè lên hộp; `test/ne_vat_can_v3_nudge.cpp` đếm khe ≤ 0.

## Còn lỗi (chưa sửa ở bản này)
- Một số ca đặc biệt xe đứng yên không tìm được đường. Nghi nhiều nhất: xe lệch tuyến 20–50 mm gần hộp trong map (góc T15 ở khoảng (1305, 566): tia thẳng ≤ 45 mm → `TOO_CLOSE`, giữ xe), mọi tuyến dự phòng bị loại vì đoạn nối cắt qua T15. Chưa có log của các ca mới.
- Ở T1–T13 vẫn không có đường thoát khi bị giữ (xe không lùi, không xoay tại chỗ).
- Xe của người dùng lớn hơn xe Micromouse (repo tham khảo `justmangoou/micromouse`): không áp số liệu của repo đó.
