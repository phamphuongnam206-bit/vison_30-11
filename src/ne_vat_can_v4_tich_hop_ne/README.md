# V4 tích hợp né (`ne_vat_can_v4_tich_hop_ne`)

**Trạng thái: ĐÓNG BĂNG, đã nạp, chạy khá trên xe (2/12)** — commit `0c22687`, tag `ne-vat-can-v4-ne-chay-kha-2026-12-02`, ghi chú và firmware `docs/ban_v4_tich_hop_ne_chay_kha_2026-12-02/`. Không sửa logic; phát triển tiếp ở **V5** (`src/ne_vat_can_v5/`). Bản đồ mọi phiên bản: [docs/CODE_NE_VAT_CAN.md](../../docs/CODE_NE_VAT_CAN.md). Đây là "V4 né vật cản".

Bắt đầu là bản sao y hệt V4 (`src/ne_vat_can_v4/`, commit `c43d9c0`, tag `ne-vat-can-v4-2026-12-01`); V4 và V3 (`src/ne_vat_can_v3/`) cũng giữ nguyên, không sửa.

Mục tiêu của bản này: giảm **cắt cua** (xe tự chạy cắt vào trong khúc cua 14–28 mm) và tích hợp **kiểu né** học từ người đẩy tay (khi gặp một vật: lệch sớm hay muộn, lệch bao nhiêu, quay về tuyến ra sao).

## Khác V4 (đã tích hợp)
| Thay đổi | Trạng thái | Ghi chú |
|---|---|---|
| `SIDE_PREF`: mỗi hộp T có **phía né ưu tiên** (xa hộp đó, để còn quay về tuyến): T1 phải, T2/T3/T4/T9/T10/T12 trái, T5–T8/T11/T13–T17 phải. Bảng `SIDE_PREF_S/V` ở cuối `v4_route.h`, tính từ hình học tuyến + `map_config.h`; dùng khi vật lạ cách hộp ≤ 400 mm dọc tuyến, cả 2 cung đều khả thi, và chỉ trên tuyến chính (đổi tuyến R1–R4 vẫn hoạt động cho T14–T17) | **BẬT** | Test vật lạ đặt giữa tuyến gần T1…T15 (27 ca): xe đều GIỮ XE vì tuyến đi giữa các hộp quá hẹp, không phía nào đủ chỗ → ưu tiên chưa phát huy; nó chỉ có tác dụng ở chỗ rộng. Không làm xấu test nào |
| `HOLD_MAX` 0,45 (V4: 0,3) | **BẬT** | Log thật: ở cua phải gắt trước T11 (hướng tuyến 48° → 0° trong ~85 mm, R ≈ 100 mm) lệnh bánh trong chạm đúng mức chặn `HOLD_MAX` 0,3 (tỉ lệ 527/1073), xe không bám kịp, lệch hướng 27° và trượt ra ngoài +25 mm sát T11. Mô phỏng (độ trễ bánh 0,5 s): chạm hộp 73 → 67, về đích 86 → 87 |
| `FF_STRAIGHT` | **0,5 (= V4)** | Đã thử 0,3 và nạp xe 2/12: **không tốt hơn**. Mô phỏng đầu dùng độ trễ bánh 0,12 s nên cho thấy 0,3 tốt; log thật cho thấy bánh trong giảm tốc chậm (~0,5 s), với `SIM_LAG` 0,5: 0,3 là tệ nhất (chạm hộp 73 → 89–100) |
| `LANE_FIT`, `TIE_NEED` | tắt | Không đổi kết quả đo được |

Mô phỏng có thêm `SIM_LAG` (`test/ne_vat_can_v4_sim.h`, mặc định 0,12 s): đặt 0,5 cho sát log thật hơn.

**Học từ 9 lượt đẩy tay né 1 vật (T3, 2/12):** thông số né của xe (bắt đầu lệch khi mũi cách mặt vật 175–230 mm, bán kính cong nhỏ nhất 86 mm, góc quay 45–55°) nằm trong khoảng bạn làm (40–205 mm; 66–190 mm; 45–60°). Khác ở chỗ: bạn lệch vừa đủ qua mép gần (56–86 mm) còn xe lệch 150–200 mm. Nguyên nhân: bạn thấy được mép vật, còn xe chỉ có 2 tia thẳng hình nón ±12,5° nên không biết mép nào gần hơn.

**Vật nằm chính giữa mũi (log 2/12 + mô phỏng):** xe thấy ở ~450 mm nhưng chỉ coi bằng chứng "đủ gần để né" ở ≤ 320 mm (`CONFIRM_RANGE_MM`) nên vừa chậm vừa chờ ~1,5 s trước khi né. Nới `CONFIRM_RANGE_MM` lên 380 / 450 rút còn 1,4 / 1,3 s nhưng làm hỏng test né cục bộ → chưa đổi.

## File
| File | Làm gì |
|---|---|
| `ne_vat_can_v4_ne.cpp` | Phần cứng, máy trạng thái, chế độ đẩy tay (PUSH), telemetry. `#HELLO` = `NE_VAT_CAN_V4_NE` |
| `v4_core.h` | Bộ não (phân loại vật lạ / hộp đã biết, đánh giá 2 cung, giữ xe, đổi tuyến, LOC, bộ lái) |
| `v4_config.h` | Mọi thông số (có chú thích) |
| `v4_route.h` | Lộ trình chính (117 điểm) |
| `v4_map.h` | Hộp trong `include/map_config.h` → tọa độ odometry |
| `v4_detour.h` | Tuyến dự phòng R1–R4 + `armMainRoute()` |

Tên file header vẫn là `v4_*.h` (giống V4) để dùng lại các test `test/ne_vat_can_v4_*.cpp` bằng cách đổi `-I`.

## Env
| Env | Nội dung | Flash |
|---|---|---|
| `ne_vat_can_v4_ne` | **Chính**: LOC bật + đặt 0 cảm biến lúc đứng chờ ở START + `HOLD_MAX` 0,45 + `SIDE_PREF` (`FF_STRAIGHT` 0,5). Đã nạp, chạy khá 2/12 | 61992 B (94,6 %) |
| `ne_vat_can_v4_ne_thang` | Không map, đi thẳng 100 cm rồi né — để thử né 1 vật | 59384 B (90,6 %) |

Nạp: `pio run -e ne_vat_can_v4_ne -t upload`. Test: `python tools/run_host_tests.py --no-web` (có vòng test "V4 tích hợp né").

## Quy ước làm việc
- **Không sửa logic ở đây** (đã chạy khá trên xe, đóng băng) và không sửa `src/ne_vat_can_v3/`, `src/ne_vat_can_v4/`. Mọi thay đổi mới vào `src/ne_vat_can_v5/`.
- Chỉ DỮ LIỆU sân (lộ trình, bảng `SIDE_PREF`) được cập nhật khi người dùng báo "đây là map mới" (`tools/route_tool.py --all`, tự lưu map cũ).
- Mỗi thay đổi hành vi ở bản mới: có test mô phỏng, rồi nạp xe từng thay đổi một (V3 lần đầu chạy tệ vì đổi nhiều thứ cùng lúc).

## Việc còn mở (làm ở V5)
1. Dữ liệu đẩy tay né 1 vật (nạp `ne_vat_can_v5_thang`, vào PUSH, nhắm vào mép trái / mép phải / giữa vật, ghi vị trí vật bằng thước) → chỉnh các tham số né.
2. Chạy sân thật: xin `#RC` + `#EVT` (`CAL`, `LOC`, `TOO_CLOSE`, `NOPATH`), ghi vật nào bị chạm.
3. Đo kích thước xe và vị trí 4 mắt VL53, điền `v5_config.h`, đặt `GEOM_MEASURED` 1.
