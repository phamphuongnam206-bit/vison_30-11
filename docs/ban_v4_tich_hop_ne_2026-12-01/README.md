# Bản lưu V4 (đêm 1 → 2/12/2026), trước khi tách "V4 tích hợp né" sang `src/ne_vat_can_v4_tich_hop_ne/`

Firmware `ne_vat_can_v4` (`src/ne_vat_can_v4/`). V3 vẫn đóng băng (`docs/ban_v3_chay_tot_2026-11-30/`, tag `ne-vat-can-v3-chay-tot-2026-11-30`). Mọi phát triển tiếp theo vào V4.

## Cái gì nằm trong bản này
- V4 = V3 + lộ trình mới (người dùng đẩy tay 1/12, tối ưu khe ≥ 28 mm, cắt đuôi về y = −10, nâng 22 mm đoạn x 850..1160 qua T12) + xử lý **vật nằm sau vạch đích** (`GOAL_EXTRA_MM`, `END_*`) + sin / cos / atan2 gọn (`fsin`, `fcos`, `fatan2`; gọn flash ~4 KB) + log chẩn đoán (`LOC`, `CAL`, `NOPATH`, `TOO_CLOSE ... K=ab`).
- **LOC (định vị nhẹ theo map) + đặt 0 cảm biến lúc đứng chờ ở START (`START_CAL`)**: chỉ env `ne_vat_can_v4_loc` bật. Lý do: số đo VL53 đọc DÀI hơn map +15 … +45 mm (log nhiều lượt); `CAL` mỗi lượt 13 … 35 mm.
- **`ESC_TURN`** (mới so với bản đã nạp lần trước): bị giữ vì hộp đã biết (K=11) ở góc trước mũi mà tuyến rẽ ra xa hộp → bò 300 CPS và rẽ gắt, không đứng. Mô phỏng: 81 → 82 / 133 lượt về đích. Chưa xử lý ca J9 coi hộp ở góc T11 là vật lạ (K=01).
- **`FF_STRAIGHT`** (hệ số "nhìn trước khúc cua" khi bám tuyến chính; mặc định 0,5 = đúng như cũ). Env `ne_vat_can_v4_loc_cua` đặt 0,35 (xem dưới), chưa nạp xe.

## Env
| Env | Nội dung | Flash |
|---|---|---|
| `ne_vat_can_v4` | LOC tắt | 61352 B (93,6 %) |
| `ne_vat_can_v4_loc` | **bản đã chạy thật nhiều lượt** (LOC + START_CAL; thêm ESC_TURN thì mới nạp 2/12) | 61760 B (94,2 %) |
| `ne_vat_can_v4_loc_cua` | như `_loc` + `FF_STRAIGHT 0.35` (**thử nghiệm**) | 61764 B (94,2 %) |
| `ne_vat_can_v4_thang` | không map, đi thẳng 100 cm rồi né (thử né 1 vật) | 59360 B (90,6 %) |

`firmware.bin` / `firmware.elf` trong thư mục này = build `ne_vat_can_v4_loc` ở commit này (62056 B; flash 61760 B). SHA-256: `403c4a0f62655b1a1cd0f1e4019102c1972f13f48a49babe0cef8fbf236c9e39`. **Chỉ nằm trên máy** (`.gitignore` bỏ `*.bin` / `*.elf`). Build trên xe lần cuối nạp là 61752 B (cùng hành vi: chỉ khác phép nhân 0,5 tách thành hằng `FF_STRAIGHT`).

Nạp lại: `pio run -e ne_vat_can_v4_loc -t upload`, hoặc `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program docs/ban_v4_tich_hop_ne_2026-12-01/firmware.bin 0x08000000 verify reset exit"`.

## Kết quả chạy thật (xe thật, sân nhà; sân nhà chỉ tương đương sân thi)
`ne_vat_can_v4_loc` (chưa có ESC_TURN): 6 lượt, **4 lượt sạch** (1 lượt `DONE GOAL`, mũi qua vạch); 1 lượt quệt nhẹ T11 + đè nhẹ vạch vùng cấm sau T12 (chỗ rẽ phải); 1 lượt dừng ở T11 (`TOO_CLOSE 42 K=11`).

## Phát hiện ngày 2/12 (đã ghi vào `CLAUDE.md`)
1. **Xe cắt vào trong khúc cua** 14–28 mm ở cua phải bán kính 250–300 mm (757 mẫu / 6 lượt chạy thật): cua trước T9 / T11 (550, 871), cua sau T12 sát vùng cấm (1268, 652), cua giữa T3 / T5. Nguyên nhân là bộ lái P theo hướng + 0,5 × góc rẽ tuyến (phép tính trong `v4_config.h`, chỗ `FF_STRAIGHT`). Mô phỏng tái hiện: lệch vào trong TB 12 mm / tối đa 26 mm (FF 0,5); 5 / 16 (0,35); 1,7 / 12 (0,28). Mô phỏng 133 lượt có sai số, LOC bật: số lượt chạm hộp 62 → 37 (bias 0), 64 → 46 (bias +25 mm), về đích 91 → 87 / 106 → 106. Phụ phí: test cục bộ 1 ca khe 12 mm, lưới ô cuối sân 2 / 56 giữ xe → chỉ làm env thử.
2. **Đẩy tay 2 lượt ở READY** (motor tắt): xe KHÔNG chạm vật nào (mũi, đuôi), kể cả chỗ tính khe 0 mm → mô hình xe 70/50/55/55 thừa an toàn (hoặc vị trí lúc đẩy lệch vài chục mm). Đường đẩy sát vật hơn tuyến trong code ở mọi hộp (13–29 mm so với 29–50 mm) nên **không dùng làm tuyến** (xe tự chạy bám lệch vài chục mm). READY không chạy bộ não: không có `#EVT`; muốn xem quyết định phải vào PUSH (giữ SW1 ≥ 1 s). Tốc độ đẩy 130–170 mm/s, 5 mẫu / s là đủ.
3. Số đo VL53 so với map: ở START luôn dài hơn +15 … +45 mm; đoạn tia thẳng vào T3 / T9 khớp map ±20–30 mm (sân nhà khớp map trong code khá tốt).

## Việc tiếp theo
- Người dùng sẽ đặt 1 vật trước mặt, đẩy tay xe vào mép trái / mép phải / giữa rồi né mỗi phía (nạp `ne_vat_can_v4_thang`, vào PUSH, ghi vị trí vật bằng thước). Mục đích: học KIỂU né (lệch sớm hay muộn, lệch bao nhiêu, quay về tuyến ra sao), không lấy đường.
- Ngày mai chạy sân thật (hoặc đẩy tay 1 lần trên sân thật): xin `#RC` + `#EVT` (`CAL`, `LOC`, `TOO_CLOSE`, `NOPATH`); vật nào chạm.
- Vẫn chưa đo: kích thước xe (mũi / đuôi → trục, mép trái / phải, rộng cơ sở), vị trí 4 mắt VL53 (`CAR_*`, `TRACK_MM`, `TOF_MOUNT_*` là giả định, `GEOM_MEASURED` 0).

## Còn lỗi
- `TOO_CLOSE` ở góc hộp trong map khi xe đã lệch (K=01: J9 coi hộp ở góc T11 là vật lạ) → xe giữ, không lùi, không xoay.
- Quệt T11 / T12 / vạch vùng cấm lúc chạy tự động (nguyên nhân chính: cắt cua, xem trên).

## Phát triển tiếp ở đâu
Bản này (commit `c43d9c0`) là **bản lưu**. Phát triển tiếp ở `src/ne_vat_can_v4_tich_hop_ne/` (env `ne_vat_can_v4_ne`, `ne_vat_can_v4_ne_cua`, `ne_vat_can_v4_ne_thang`), bản sao y hệt V4 lúc lưu. Bản đồ code mọi phiên bản: `docs/CODE_NE_VAT_CAN.md`.
