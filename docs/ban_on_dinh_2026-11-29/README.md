# Bản ổn định 29/11/2026

Bản này đã chạy tốt trên xe thật (sau khi sạc pin; lỗi trước đó do pin chỉ còn 4 V).

- **Firmware**: `test_static_route.cpp`, `platformio.ini`, `static_route_host.cpp` trong thư mục này
  (63192 B flash). Lúc chờ START không gửi vị trí; có tự đổi baud.
- **Web**: repo `web_code`, tag git `ban-on-dinh-2026-11-29` (nội dung = commit `3abeea8`, 03:55),
  trang `xem_xe.html` ("Xem xe chạy").

Quay về bản này:
1. Firmware: chép 3 file về `src/test_static_route.cpp`, `platformio.ini`, `test/static_route_host.cpp`,
   rồi `pio run -e test_static_route -t upload`.
2. Web: `git checkout ban-on-dinh-2026-11-29 -- .` trong repo web, commit, push.
