# Bản lưu "V4 tích hợp né" — CHẠY KHÁ trên xe (2/12/2026), trước khi phát triển tiếp ở V5

Firmware `ne_vat_can_v4_ne` (`src/ne_vat_can_v4_tich_hop_ne/`), commit `0c22687`, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02`. **ĐÓNG BĂNG: không sửa logic.** (Chỉ dữ liệu lộ trình được cập nhật khi người dùng báo "đây là map mới", xem `docs/CODE_NE_VAT_CAN.md`.) Phát triển tiếp ở `src/ne_vat_can_v5/` (V5). Các bản lưu trước: V4 (`docs/ban_v4_tich_hop_ne_2026-12-01/`, `c43d9c0`), V3 (`docs/ban_v3_chay_tot_2026-11-30/`).

## Cái gì nằm trong bản này
- V4 (lộ trình đẩy tay 1/12 tối ưu khe, vật sau vạch, LOC + đặt 0 cảm biến lúc đứng chờ ở START, `ESC_TURN`) + **`HOLD_MAX` 0,45** (cua phải gắt trước T11) + **`SIDE_PREF`** (phía né ưu tiên theo hộp T) + `FF_STRAIGHT` 0,5 (0,3 đã thử trên xe và không tốt hơn).
- Env: `ne_vat_can_v4_ne` (61992 B, 94,6 %), `ne_vat_can_v4_ne_thang` (không map, đi thẳng 100 cm rồi né, 59452 B).
- `firmware.bin` / `firmware.elf` trong thư mục này = build `ne_vat_can_v4_ne` (62288 B file; flash 61992 B). SHA-256 của `firmware.bin`: `f32d166cd5ab9b43b9e49dd9d8a09921b86410954f3ff90500f876c28a6a9e4a`. **Chỉ nằm trên máy** (`.gitignore` bỏ `*.bin` / `*.elf`).

Nạp lại: `pio run -e ne_vat_can_v4_ne -t upload`, hoặc `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program docs/ban_v4_tich_hop_ne_chay_kha_2026-12-02/firmware.bin 0x08000000 verify reset exit"`.

## Kết quả chạy thật (sân nhà; chỉ tương đương sân thi)
Người dùng chạy nhiều lượt 2/12 sau khi nạp: "chạy khá ok", nhiều lượt không va vào đâu, tốc độ nhanh hơn các bản trước; quệt nhẹ T11 (J8 chéo trái còn 19–27 mm, xe trượt ra ngoài +22…+50 mm sau cua gắt, `hold` chỉ dùng 2 tia thẳng nên không phản ứng); 1 lượt quệt nhẹ T14 và suýt quệt T15. Hold ở T11 (`TOO_CLOSE` K=11) biến mất, hold ở T5 còn ~0,2 s.

## Lỗi còn lại (V5 xử lý)
1. **Đứng lại ở T5 khi đặt START không chuẩn** (hộp trong map bị coi là vật lạ → `NO_ROOM` giữ mãi); xe phải đợi lâu ở T11 chéo trái mới né được.
2. **Vật lạ ngẫu nhiên ở T14–T17: chưa thấy xe tìm lại lộ trình** (đổi tuyến R1–R4 chưa chạy trên xe thật).
3. **Cắt cua** 14–28 mm rồi văng ra ngoài +20…+50 mm: bộ lái thiếu hệ số xe thật (chỉ ~55 % chênh tốc độ 2 bánh, trễ 0,22 s, nhận dạng từ log).
4. Người dùng không muốn xe dừng vì vật cản (chỉ dừng khi tới đích / xe lỗi): V5 `NO_STOP`.

## Phát triển tiếp ở đâu
`src/ne_vat_can_v5/` (README trong thư mục), env `ne_vat_can_v5` (chưa nạp xe); dự phòng `ne_vat_can_v5_cd`, `ne_vat_can_v5_cu` (bộ lái cũ của V4 né), `ne_vat_can_v5_giu` (giữ xe). Bản đồ code mọi phiên bản: `docs/CODE_NE_VAT_CAN.md`.
