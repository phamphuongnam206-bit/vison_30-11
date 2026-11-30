#pragma once
// Vat da biet cho V3 (Micromouse: chi vat KHONG co trong map moi la vat la): 13 hop co dinh + 4 vi tri hop ngau nhien +
// vung cam trong include/map_config.h, doi sang he toa do odometry luc bam SW1 (xe o START, huong ROUTE_START_DEG).
// Hinh chu nhat thang truc: dung khi huong START la boi so 90 do (ROUTE_START_DEG = 90).
#include "map_config.h"
#include "v4_core.h"

namespace Ne {
constexpr int KnownMax = StaticMap::FIXED_COUNT + StaticMap::POSSIBLE_COUNT + 1;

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
    for (const auto &b : StaticMap::FIXED_OBSTACLES)
        out[n++] = rectToLocal(b.x - b.width / 2.0f, b.y - b.length / 2.0f, b.x + b.width / 2.0f, b.y + b.length / 2.0f, sx, sy, sh);
    for (const auto &b : StaticMap::POSSIBLE_OBSTACLES)
        out[n++] = rectToLocal(b.x - b.width / 2.0f, b.y - b.length / 2.0f, b.x + b.width / 2.0f, b.y + b.length / 2.0f, sx, sy, sh);
    const auto &f = StaticMap::FORBIDDEN;
    out[n++] = rectToLocal(f.xmin, f.ymin, f.xmax, f.ymax, sx, sy, sh);
    arena = rectToLocal(0, ARENA_Y_MIN_MM, StaticMap::MAP_WIDTH, StaticMap::MAP_HEIGHT, sx, sy, sh);
    return n;
}
}  // namespace Ne
