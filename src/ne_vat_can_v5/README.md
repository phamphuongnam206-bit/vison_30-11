# V5 (`ne_vat_can_v5`)

**Nơi phát triển tiếp của firmware né vật cản (2/12/2026).** Bắt đầu từ bản sao của "V4 tích hợp né" (`src/ne_vat_can_v4_tich_hop_ne/`, commit `0c22687`, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02`, env `ne_vat_can_v4_ne`, **đã chạy khá trên xe → ĐÓNG BĂNG, không sửa**). V4 (`c43d9c0`) và V3 (`a6ba9f5`) cũng đóng băng. Bản đồ mọi phiên bản: `docs/CODE_NE_VAT_CAN.md`.

`#HELLO` = `NE_VAT_CAN_V5`, sự kiện `V5_MODE`. Tên file header giữ dạng `v5_*.h`.

## V5 sửa gì (3 vấn đề thật từ log và lời người dùng)

| Vấn đề thật | Nguyên nhân (đo được) | V5 làm gì |
|---|---|---|
| Xe **cắt vào trong khúc cua** 14–28 mm rồi văng ra ngoài +20…+50 mm (quệt T11, T14, T15, vạch vùng cấm sau T12) | Xe thật chỉ tạo ~50–66 % chênh tốc độ 2 bánh so với lệnh, trễ ~0,22 s (nhận dạng từ log 2/12: gyro = 1,0 × chênh tốc độ bánh thật; hệ số hiệu dụng ~0,5) → bộ lái cũ lệnh thiếu rồi bù trễ | `DIFF_COMP` (nhân chênh lệnh khi bám tuyến), `ADAPT_COMP` (tự ước lượng hệ số xe từ gyro, bù = clamp(0,88 / G, 1, 2,2)), `YAW_LEAD` (dự báo hướng, bù trễ 0,45 s), `HOLD_GAIN` 10, `FF_STRAIGHT` 0,3 |
| Xe **đứng lại ở T5** (và chờ lâu ở T11 chéo trái) khi đặt START không chuẩn; vật lạ ở T14–T17 xe không tìm lại lộ trình | Hộp trong map bị coi là vật lạ khi xe lệch ≥ 15 mm → `NO_ROOM` giữ mãi | `ZONE_A_TOL_MM` / `ZONE_A_NEAR_MM` (vùng T1–T13: số đo ngắn hơn dự kiến ≤ 120 mm hoặc điểm đo cách hộp ≤ 140 mm vẫn là hộp trong map), `SIDE_PREF` (phía né ưu tiên theo hộp), đổi tuyến R1–R4 ở vùng cảnh giác (T14–T17) |
| **Yêu cầu người dùng 2/12: xe chỉ dừng khi tới đích hoặc xe lỗi (mất đọc encoder / cảm biến…), KHÔNG dừng vì vật cản** | — | `NO_STOP 1`: bị chặn → bò `CREEP_CPS` 300, rẽ gắt ra bên thoáng (`ESC`), ép né phía khả thi nhất (`FORCED`), không giữ xe. Env `ne_vat_can_v5_giu` = giữ xe như V4 né |
| Vật nằm sau vạch → đổi tuyến nhầm / dừng ngay trên vạch | (đã sửa ở V4, V5 siết lại) | `END_OBJ_IGNORE_MM` 35, `END_PAST_MM` 55 |
| Encoder không chuẩn (2 bánh thỉnh thoảng nhích ra) | — | LOC (định vị nhẹ theo map) bật mặc định nhưng chỉ sau 60 mm đầu (`LOC_FROM_S_MM`), 4 tia → né nhẹ (`NUDGE`) |

### Khi nào xe DỪNG (V5, `NO_STOP 1`)
Bộ não (`v5_core.h`) **không bao giờ tự dừng** vì vật cản. Chỉ dừng ở (firmware `ne_vat_can_v5.cpp`):
- tới đích (`DONE` / `GOAL`, `FINISHED` ở env `_thang`);
- lỗi xe: `TOF_STALE` (2 tia thẳng mất mẫu > 1,5 s, trước đó bò chậm từ 0,3 s), `STALL_L` / `STALL_R` (bánh có PWM mà không có xung encoder > 0,8 s);
- lệnh người dùng: SW1, `$STOP`.

Hệ quả có chủ ý: khi **không còn cung né khả thi** (vật nằm giữa hành lang hẹp), xe không đứng nữa nên **có thể quệt vật rồi đi tiếp**. Nếu thi thấy quệt bị trừ nặng hơn đứng lại thì nạp `ne_vat_can_v5_giu`.

## Env

| Env | Nội dung | Flash |
|---|---|---|
| `ne_vat_can_v5` | **Chính**: tất cả ở trên, LOC bật, tự thích nghi bật | 64844 B (98,9 %) |
| `ne_vat_can_v5_cd` | như chính nhưng hệ số bù CỐ ĐỊNH 1,6 (`-DADAPT_COMP=0`): dự phòng nếu tự thích nghi chạy lạ trên xe | 64476 B (98,4 %) |
| `ne_vat_can_v5_cu` | bộ lái CŨ của V4 né (không bù, không dự báo, `HOLD_GAIN` 8, `FF` 0,5, LOC từ đầu) + sửa vật sau vạch: so sánh A/B | 64164 B (97,9 %) |
| `ne_vat_can_v5_giu` | **giữ xe** (`NO_STOP=0`, không né nhẹ, không `ZONE_A`): hết chỗ né thì đứng trước vật | 62760 B (95,8 %) |
| `ne_vat_can_v5_thang` | không map, đi thẳng 100 cm rồi né (thử né 1 vật, đẩy tay: giữ SW1 ≥ 1 s) | 62772 B (95,8 %) |

Giới hạn flash 65536 B (dùng cả 2 trang 62–63, V5 không lưu map). **Env chính chỉ còn 692 B trống: mọi tính năng thêm phải cắt chỗ khác.** Nạp: `pio run -e ne_vat_can_v5 -t upload`. Nạp lại bản đã chạy khá: `pio run -e ne_vat_can_v4_ne -t upload`.

## Bộ lái V5 (bám tuyến)

```
hWant = atan2(yTarget - y, REJOIN_LOOKAHEAD_MM) + FF_STRAIGHT * turnAhead        (turnAhead = góc rẽ tuyến phía trước)
errCtl = errDeg - YAW_LEAD_S * hRate                                              (hRate = tốc độ quay hướng đã lọc, τ 0,08 s)
diff   = HOLD_GAIN * errCtl * min(v, 1500) / 400   (chặn ±HOLD_MAX * v)
bánh   : L = v - diff * comp, R = (v + diff * comp) * kr                          (comp = hệ số bù, chỉ khi bám tuyến chính)
comp   : ADAPT_COMP 1: G = tốc độ quay gyro / chênh lệnh đã lọc trễ (τ 0,22 s), trung bình chậm (τ 2,5 s), comp = clamp(0,88 / G, 1, 2,2); 0: DIFF_COMP 1,6
```
Nhận dạng xe thật (log 2/12): chênh tốc độ bánh đáp ứng bậc 1, trễ τ ≈ 0,22 s, hệ số tĩnh G ≈ 0,5…0,66 → bán kính cong nhỏ nhất thật 200–240 mm (thiết kế 100–150 mm). Mô phỏng dùng `SIM_LAG=0.22 SIM_DIFF_GAIN=0.55` ("xe thật") và `0.85` ("pin đầy") ngoài mô hình lý tưởng (0,12 / 1,0).

## Né nhẹ (`NUDGE`) và vùng T1–T13 (`ZONE_A_REACTIVE`)
- `NUDGE_ENABLE 1`: 4 tia riêng → lệch ngang tuyến tối đa `NUDGE_MAX_MM` 20 mm xa vật gần (2 bên bằng nhau → đi giữa), chỉ lệch khi bản đồ còn chỗ (`NUDGE_MAP_GAP_MM`). **Tắt** trong vùng cảnh giác (x sa bàn ≥ 900) và trên tuyến dự phòng (`NUDGE_IN_VIGIL 0`, `NUDGE_ON_DETOUR 0`): mô phỏng cho thấy lệch thêm ở đó làm xe quệt T14 / T15 khi đổi tuyến.
- `ZONE_A_REACTIVE 1`: trước vùng cảnh giác (T1–T13) mọi số đo gần hộp / vùng cấm / biên sân là hộp trong map: chỉ né nhẹ, không đánh giá cung né cứng / `NO_ROOM`. Vật lạ thật ở vùng này (ngắn hơn dự kiến > 120 mm) vẫn đi đường đánh giá cũ.

## Dùng cho sân thật (mỗi sân / mỗi lần đẩy tay lại)
**Map hiện tại = sân nhà, đã lưu dự phòng ở `docs/map_nha_2026-12-01/`. Chỉ ghi map mới khi người dùng nói rõ "đây là map mới"**; dữ liệu sân thật áp cho MỌI phiên bản (V1…V5), không chỉ V5.
1. Đẩy tay bằng `do_map` (`pio run -e do_map -t upload`) → copy log (các dòng `#MAPPT`).
2. `python tools/route_tool.py <file_log> --gap 28 --write --all` (đọc `#MAPPT`, tối ưu khe thân xe ≥ 28 mm, lệch ≤ 45 mm so với đường đẩy, cắt đuôi y = -10, tính `SIDE_PREF`; **tự lưu map cũ vào `docs/map_cu_<ngày_giờ>/`** rồi ghi lộ trình vào V1, V2, V3, V4, V4 tích hợp né, V5). Không `--write` thì chỉ in báo cáo (khe nhỏ nhất từng hộp, bán kính cong nhỏ nhất, cảnh báo < 100 mm). Chỉ V5: bỏ `--all`. Khôi phục map cũ: `python tools/route_tool.py --restore docs/<thư mục>`; xem các map đã lưu: `--list`.
3. Cập nhật `include/map_config.h` nếu vị trí hộp khác; kiểm tuyến dự phòng `v5_detour.h` (R1–R4, toạ độ sa bàn).
4. `python tools/run_host_tests.py --no-web` rồi `pio run -e ne_vat_can_v5` rồi **mới nạp** (`-t upload`).
Không cần chỉnh thông số: bộ lái tự thích nghi hệ số xe, `LOC` kéo vị trí về map.

## Kiểm thử (máy tính, chưa kiểm xe thật)
`python tools/run_host_tests.py --no-web` (mỗi chương trình biên dịch 1 lần, chạy 3 mô hình bánh: lý tưởng, xe thật 0,22 s / 0,55, pin đầy 0,22 s / 0,85):

| Test | Chế độ | Nội dung |
|---|---|---|
| `test/ne_vat_can_v5_host.cpp` | **giữ xe** (`-DNO_STOP=0 -DZONE_A_REACTIVE=0 -DNUDGE_ENABLE=0`) | nhánh dự phòng: hộp giữa đường, hộp lệch, hai bên chặt (HOLD `NO_ROOM`), thiếu dữ liệu ToF, đi thẳng 100 cm, lộ trình 73 điểm + vật lạ 138 ca |
| `test/ne_vat_can_v5_detour.cpp` | mặc định | vùng cảnh giác T14–T17: 4 ca vật lạ người dùng gợi ý + lưới 56 ô cuối sân (về đích, không chạm vật lạ, không vào vùng cấm), LOC tắt / bật |
| `test/ne_vat_can_v5_nostop.cpp` | mặc định (`NO_STOP 1`) | mọi lượt phải `DONE` (không HOLD / STOP), không đứng yên > 1 s, không chạy lùi: sân trống hai bên chặt / thiếu ToF / không map, đặt lệch START ±30 mm ±3° (27), odometry trôi (8), lệch + trôi (12), vật lạ trên lộ trình (138), lưới cuối sân (56), 4 ca người dùng |
| `test/ne_vat_can_v5_nudge.cpp`, `_map.cpp` | công cụ so sánh (không trong `run_host_tests.py`) | `-s`: tổng hợp 133 lượt có sai số (trôi, đặt lệch, hộp lệch ±15 / ±25 mm); `-p x y góc [trôi]`: 1 lượt in sự kiện |

Số liệu mô phỏng chính (thân xe BI QUAN 70/50/55/55; thật nhỏ hơn, chưa đo):
- Đặt chuẩn, không vật lạ: về đích, khe nhỏ nhất T3 12–21 mm, T9 18–20 mm, T14 32–38 mm.
- Tuyến dự phòng: 4 / 4 ca người dùng gợi ý về đích, lưới 56 / 56 ô sạch (cả 3 mô hình bánh, LOC tắt / bật). Khe nhỏ nhất tới hộp T14 / T15 / T16 trong 4 ca đó: 0–22 mm (có tổ hợp mô hình bánh + LOC cho khe 0,0 = quệt mép, tâm hộp không vào thân xe): không có biên an toàn lớn.
- Chế độ giữ xe (`ne_vat_can_v5_giu`) so với NO_STOP, mô hình xe thật: 27 lượt đặt lệch START ±30 mm ±3°: giữ xe 10 / 27 tới đích (17 lượt `HOLD NO_ROOM`, đúng kiểu "đứng ở T5"), NO_STOP 27 / 27; 138 vật lạ đặt trên lộ trình: 35 → 138 tới đích; lưới 56 ô cuối sân: 54 → 56.
- Cái giá của NO_STOP: ở các bộ lệch nặng xe tới đích nhưng quệt hộp (27 lượt lệch ±30 mm ±3°: 20–23 lượt quệt, 2–6 lượt vào vùng cấm; vật lạ đè lên hành lang hẹp: ~75 % quệt). 133 lượt có sai số (`ne_vat_can_v5_nudge -s`): NO_STOP về đích 129–132 / 133, chạm hộp 48–59; chế độ giữ xe về đích 90–107, chạm 36–51 (ít chạm hơn vì xe đứng lại, nhưng 20–30 % lượt không tới đích).

## Giới hạn đã biết (cần xe thật)
- Chưa nạp V5 lên xe. Bộ tự thích nghi và nhận dạng xe dựa trên log 2/12 (1 bộ pin, 1 sân).
- Kích thước xe và vị trí 4 mắt VL53 chưa đo (`CAR_*`, `TRACK_MM`, `TOF_MOUNT_*` là giả định; `GEOM_MEASURED` 0 → tự lái vẫn BẬT (`V4_AUTO_STEER 1`) nhưng cộng thêm `GEOM_MARGIN_MM` 15 mm khe; `-DV4_AUTO_STEER=0` = LOG_ONLY).
- Vật lạ ở cửa hành lang cuối (x 1250–1350, y ~550) không có chỗ né: xe không dừng mà đi qua và quệt. Vật sau vạch: mặt vật cách vạch < 35 mm vẫn tính là vật chặn.
- Pin yếu (< ~6 V) làm xe reset / mất BLE / thiếu PWM: kiểm tra pin trước khi nghi code.

## Quy ước làm việc
- Mọi thay đổi mới vào thư mục này. **Không** sửa `src/ne_vat_can_v3/`, `src/ne_vat_can_v4/`, `src/ne_vat_can_v4_tich_hop_ne/` (đã chạy thật).
- Mỗi thay đổi hành vi: có test mô phỏng, rồi nạp xe từng thay đổi một.
- Khi một bản chạy tốt trên xe thật: commit + tag + thêm `docs/ban_<tên>_<ngày>/README.md`. Không tự nạp xe, không tự push.
