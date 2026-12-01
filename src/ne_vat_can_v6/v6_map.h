#pragma once
// V6: vat da biet = 17 hop co dinh + vung cam cua V6Map (v6_map_san.h; KHONG them 4 vi tri hop, V6 bo qua VL53), doi sang he toa do odometry luc bam SW1 (xe o START, huong ROUTE_START_DEG).
// Hinh chu nhat thang truc: dung khi huong START la boi so 90 do (ROUTE_START_DEG = 90).
#include "v6_map_san.h"   // V6: map san that 1/12 (khong dung include/map_config.h)
#include "v6_core.h"

namespace Ne {
constexpr int KnownMax = V6Map::FIXED_COUNT + V6Map::SLOT_COUNT + 1;   // du cho 17 hop + vung cam (con du dia)

// sa ban -> odometry: lx = (mx - sx) cos + (my - sy) sin, ly = -(mx - sx) sin + (my - sy) cos
inline void mapToLocal(float mx, float my, float sx, float sy, float sh, float &lx, float &ly) {
    const float c = Ne::fcos(sh), s = Ne::fsin(sh), dx = mx - sx, dy = my - sy;
    lx = dx * c + dy * s; ly = -dx * s + dy * c;
}
inline void localToMap(float lx, float ly, float sx, float sy, float sh, float &mx, float &my) {
    const float c = Ne::fcos(sh), s = Ne::fsin(sh);
    mx = sx + lx * c - ly * s; my = sy + lx * s + ly * c;
}
inline KnownRect rectToLocal(float x0, float y0, float x1, float y1, float sx, float sy, float sh) {
    float ax, ay, bx, by; mapToLocal(x0, y0, sx, sy, sh, ax, ay); mapToLocal(x1, y1, sx, sy, sh, bx, by);
    return {fminf(ax, bx), fminf(ay, by), fmaxf(ax, bx), fmaxf(ay, by)};
}
// out[KnownMax]; tra ve so vat. arena: bien san (0..MAP_WIDTH x ARENA_Y_MIN_MM..MAP_HEIGHT) o toa do odometry.
inline int buildKnownMap(KnownRect *out, KnownRect &arena, float sx, float sy, float sh) {
    int n = 0;
    const float h = V6Map::BOX / 2.0f;
    for (const auto &b : V6Map::FIXED) out[n++] = rectToLocal(b.x - h, b.y - h, b.x + h, b.y + h, sx, sy, sh);
    const auto &f = V6Map::FORBIDDEN;
    out[n++] = rectToLocal(f.xmin, f.ymin, f.xmax, f.ymax, sx, sy, sh);
    arena = rectToLocal(0, ARENA_Y_MIN_MM, V6Map::MAP_WIDTH, V6Map::MAP_HEIGHT, sx, sy, sh);
    return n;
}
}  // namespace Ne
