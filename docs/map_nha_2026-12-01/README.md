# MAP SÂN NHÀ (dự phòng) — dùng tới 2/12/2026, TRƯỚC khi có map thật

Đây là map đang nằm trong mã nguồn tới hết 1/12/2026 (sa bàn nhà, chỉ tương đương sân thi): giữ lại để khôi phục khi cần. **Map mới (sân thật) chỉ được ghi vào khi người dùng nói rõ "đây là map mới"**; lúc đó `tools/route_tool.py --write --all` tự lưu map đang dùng vào `docs/map_cu_<ngày_giờ>/` (hoặc `--name`) rồi mới ghi, và `--restore <thư mục>` đưa map cũ về.

Trong bản lưu này:
- V1 `ne_vat_can` và V2: lộ trình 73 điểm (đẩy tay 30/11, commit `d42ea39`).
- V3: lộ trình 75 điểm (tối ưu khe 30/11).
- V4, V4 tích hợp né, V5: lộ trình 117 điểm (đẩy tay `do_map` 1/12, tối ưu khe thân xe ≥ 28 mm, cắt đuôi y = −10, nâng 22 mm đoạn x 850..1160 qua T12) + bảng `SIDE_PREF` (V4 tích hợp né, V5).
- Tuyến dự phòng R1–R4 (`v*_detour.h`) và `v*_map.h` của từng bản; vị trí hộp sa bàn `include/map_config.h` (sửa lần cuối 30/11, commit `dda062d`).

---

# Map dang dung (luu lai: luu tay)

Luu luc 2026-12-01 06:04 boi `tools/route_tool.py`. Gom lo trinh cua cac ban V1 / V2 / V3 / V4 / V4 tich hop ne / V5, `*_map.h`, `*_detour.h` (tuyen du phong) va `include/map_config.h` (vi tri hop sa ban).

Khoi phuc (ghi de len cay hien tai; map dang dung se duoc luu lai truoc): `python tools/route_tool.py --restore docs/map_nha_2026-12-01`

File:
- `src/ne_vat_can_route.h`
- `src/ne_vat_can_v2/v2_route.h`
- `src/ne_vat_can_v2/v2_map.h`
- `src/ne_vat_can_v3/v3_route.h`
- `src/ne_vat_can_v3/v3_map.h`
- `src/ne_vat_can_v3/v3_detour.h`
- `src/ne_vat_can_v4/v4_route.h`
- `src/ne_vat_can_v4/v4_map.h`
- `src/ne_vat_can_v4/v4_detour.h`
- `src/ne_vat_can_v4_tich_hop_ne/v4_route.h`
- `src/ne_vat_can_v4_tich_hop_ne/v4_map.h`
- `src/ne_vat_can_v4_tich_hop_ne/v4_detour.h`
- `src/ne_vat_can_v5/v5_route.h`
- `src/ne_vat_can_v5/v5_map.h`
- `src/ne_vat_can_v5/v5_detour.h`
- `include/map_config.h`
