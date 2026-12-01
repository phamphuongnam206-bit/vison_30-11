# V6 (`ne_vat_can_v6`)

**Chạy lại lộ trình đẩy tay ở tốc độ cao, BỎ QUA cảm biến VL53 (không né vật).** Tách từ `src/ne_vat_can_v5_speed/`, file riêng của V6: `v6_core.h` (bộ lái), `v6_config.h` (thông số, **giữ tune 2 bánh cũ**), `v6_route.h` (lộ trình + menu), `v6_map.h`, `v6_detour.h`, `v6_map_san.h` (map sân thật). V5, V5_SPEED và các bản khác không bị sửa.

`#HELLO` = `NE_VAT_CAN_V6` (version `6`). File vào: `ne_vat_can_v6.cpp`. **Chưa nạp xe.** Flash 63428 B / 65536 B (96,8 %).

## Bỏ qua VL53 (`V6_REPLAY 1` trong `v6_config.h`)
- VL53 vẫn được đọc để web xem (`#RC`), nhưng số đo KHÔNG được đưa vào `brain.tof[]`: brain không thấy vật nào, nên không giảm tốc, không giữ xe, không đổi tuyến, không dừng `TOF_STALE`.
- `LOC_ENABLE 0`, không vùng cảnh giác (`vigS` = vô cùng), không tuyến dự phòng. `V6_REPLAY 0` = như V5_SPEED.
- Xe chỉ dừng khi tới đích, lệnh `$STOP` / SW1, hoặc lỗi bánh (`STALL_L/R`).
- `TARGET_L` 1700 CPS. Mô phỏng TH24 (mô hình xe thật): 1500 / 1700 / 2000 CPS về đích, khe nhỏ nhất 18 / 15 / 10 mm; 2000 CPS + đặt lệch 15 mm thì chạm. Đặt START lệch góc 2° thì chạm ở mọi tốc độ (V6 không dùng cảm biến): đặt xe thẳng, để yên 3 s lúc bật.

## Nhiều lộ trình + menu
- `V6_ROUTES[]` / `V6_ROUTE_COUNT` trong `v6_route.h`, tối đa 5 lộ trình (mỗi cặp ô hộp 12 / 13 / 14 / 23 / 24 một lộ trình). **Hiện có 1 lộ trình: `TH24`** (hộp ở ô 2 và 4), số hoá từ ảnh người dùng vẽ trên map (130 điểm, 2,93 m, khe thân xe bi quan ≥ 21,7 mm tới T5). Các cặp 12 / 13 / 14 / 23: chờ ảnh / log.
- Chọn (chỉ lúc READY / STOP): lệnh `$ROUTE,<i>` (i từ 0), hoặc giữ SW1 ≥ 3 s rồi thả (chọn lộ trình kế tiếp, vòng tròn, không chạy; LED nhay i+1 lần). SW1 < 1 s = chạy, 1..3 s = PUSH.
- Sự kiện `ROUTE_SEL` = `<i> <tên> <chiều dài>_MM`, phát khi chọn và mỗi lần `RUN_START`. Chỉ số sai: log lỗi, giữ lộ trình cũ.

## Map sân thật
`v6_map_san.h` (namespace `V6Map`): sân 1800 x 1200, vùng cấm x 600..1200, y 0..600, 17 hộp cố định, 4 ô hộp ngẫu nhiên (đúng 2 ô có hộp mỗi lượt; cặp hợp lệ 12, 13, 14, 23, 24; không bao giờ 34), START (300, -65). Chỉ áp cho V6; `include/map_config.h` giữ map cũ. `buildKnownMap` chỉ nạp 17 hộp + vùng cấm (không nạp 4 ô, vì V6 bỏ qua ToF).

## Build
`pio run -e ne_vat_can_v6`. Test host của V5 dùng tên `v5_core.h` nên không chạy thẳng với thư mục này; mô phỏng TH24 dùng chương trình riêng (sim V5 + shim tên file), bật `deadMask` 4 cảm biến như firmware.
