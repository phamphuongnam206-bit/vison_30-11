# V5_SPEED (`ne_vat_can_v5_speed`)

**Bản chạy nhanh hơn của V5.** Thư mục là bản sao của `src/ne_vat_can_v5/` (V5 giữ nguyên, không sửa). Mọi thứ thừa hưởng từ V5 (bộ lái bù hệ số bánh, `NO_STOP`, né nhẹ, đổi tuyến T14–T17, LOC, sự kiện, tham số) xem `src/ne_vat_can_v5/README.md`.

`#HELLO` = `NE_VAT_CAN_V5_SPEED` (version `5s`). File vào: `ne_vat_can_v5_speed.cpp`. **Chưa nạp xe.**

## Khác V5 (chỉ trong `v5_config.h`)

| Tham số | V5 | V5_SPEED | Ghi chú |
|---|---|---|---|
| `TARGET_L` | 1500 CPS | **2000 CPS** | ~331 mm/s (V5 ~248 mm/s), nhanh hơn 33 % ở đoạn đường trống |
| `TARGET_R` | 1370 | 1827 | giữ tỉ lệ 2 bánh của tune cũ (1827 / 2000 như V2) |
| `WHEEL_CAP_CPS` | 1850 | 2350 | trần tốc độ bánh (`TARGET_L` + 350) |
| `AVOID_SPEED_RATIO` | 0,45 | 0,3375 | giữ tốc độ tuyệt đối như V5 khi né (675 CPS) |
| `BACK_SPEED_RATIO` | 0,55 | 0,4125 | khi quay về tuyến (825 CPS) |
| `KNOWN_SLOW` | 0,55 | 0,4125 | gần hộp trong map (825 CPS) |
| `VIG_SPEED` | 0,6 | 0,45 | vùng cảnh giác x ≥ 900 (900 CPS) |
| `TOF_ANGLE_DEG` J9 / J10 | 0° / 0° | +10° / −10° | góc thật người dùng đo (1/12) |

Các hệ số được nhân 1500/2000 nên khi né / quay về / gần hộp / vùng cảnh giác xe chạy **cùng tốc độ tuyệt đối với V5**; V5_SPEED chỉ nhanh hơn ở đoạn đường trống.

## Lịch sử tốc độ
- Sáng 1/12: tạo ở 1700 CPS. Quét mô phỏng 1500 / 1700 / 1850 / 2000 CPS (3 mô hình bánh: lý tưởng; xe thật trễ 0,22 s hệ số 0,55; pin đầy 0,22 s / 0,85): 1850 và 2000 trượt test (lượt trôi odometry không qua vạch đích, 4 ca T14..T17 của người dùng chạm); 1700 + hệ số nhân 1500/1700 thì PASS hết (với góc J9 / J10 = 0°).
- Trưa 1/12: người dùng yêu cầu **2000 CPS** và **không cần mô phỏng** → chưa chạy lại test ở 2000.
- Xe thật 30/11 (V3): đặt 2600 thì chỉ đạt 1400–2100 CPS, bánh trái chạm trần PWM 130. Log 1/12 (pin tốt) ước tính 2000 CPS cần ~105 PWM bánh trái → còn dư ~25 PWM.

## Kiểm thử
- Ở 1700 CPS, góc 0°: `tools/run_host_tests.py` (detour + nostop, LOC tắt / bật, 3 mô hình bánh) PASS hết.
- Sau khi đổi góc J9 / J10 = ±10° (vẫn 1700): 1 ô lưới cuối sân chạm, 1 test nostop trượt (mô hình xe thật); 1 lượt map chậm hơn V5 (15,4–15,7 s so với 14,0–14,4 s) vì 2 tia xoè thấy hộp hai bên nhiều hơn nên giảm tốc "gần hộp". Với góc 0°: 13,4–13,6 s.
- **Trạng thái hiện tại (2000 CPS + góc ±10°): chưa kiểm thử.**

Chế độ giữ xe (`ne_vat_can_v5_host`, `NO_STOP=0`) **không chạy** cho V5_SPEED: không có env giữ xe cho bản này. Muốn giữ xe thì dùng `ne_vat_can_v5_giu`.

## Env và nạp
- Env: `ne_vat_can_v5_speed` (`platformio.ini`). Flash 64872 B / 65536 (99,0 %), RAM 13812 B.
- Nạp: `pio run -e ne_vat_can_v5_speed -t upload`

## Rủi ro
- **Chưa chạy trên xe; 2000 CPS chưa kiểm thử mô phỏng.**
- Pin yếu: bánh chạm trần PWM (`PWM_MAX` 130) → rẽ thiếu, trôi (lỗi đâm T15 ngày 30/11 ở 2000 CPS). Kiểm pin trước; so sánh với `ne_vat_can_v5` (1500).
- Flash chỉ còn ~664 B.
