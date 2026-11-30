#pragma once
// "Canh ban do" + chon lo trinh cho ne_vat_can (che do lo trinh). Xe biet sa ban (include/map_config.h):
//   T1..T17 co dinh (ALL_BOXES_FIXED), vung cam (gach cheo), tuong. VAT NGAU NHIEN chi nam trong 2 O VANG
//   (o goc phai + o dich: RANDOM_ZONE x 1200..1800, y 0..1200), khong biet cho nao, co the 1 hoac 2 vat.
//  - MapGuard::look(): 1 mau VL53 -> diem cham tren sa ban -> vat da biet hay vat la, co nam tren lo trinh dang di khong.
//      vat da biet: diem cham sat T1..T17 / vung cam / tuong (noi rong KNOWN_TOL_MM + 25% khoang do: non cam bien 25 do).
//      Trong o vang, cam bien THANG thay vat sat tam lo trinh ma o do lo trinh cach vat da biet xa hon -> van la vat la
//      (vat ngau nhien co the dat sat T15 / vung cam).
//  - RouteSet: lo trinh 1 (day tay) + lo trinh 2 (vong tren T14) + lo trinh 3 (dai y ~ 680 giua T14 / T15). Ca 3 chung
//      doan dau cua lo trinh 1, re ra o diem re rieng (src/ne_vat_can_route.h), deu xuong dich.
//      Vat la trong o vang (thay <= OBJ_SEE_MM, 2 mau khop nhau) duoc ghi tam; lo trinh nao di sat vat (< CORRIDOR_MM)
//      = bi chan. Lo trinh dang di bi chan -> chon lo trinh khong bi chan, it ton nhat (lui x 3 + quang duong con lai):
//      cho re con o phia truoc -> doi luon; da qua -> Brain lui bam lo trinh ve cho re (REROUTE) roi doi (REROUTED).
//      Khong con lo trinh trong -> Brain ne (lan ne phai trong vien, ngoai vung cam, cach vat) hoac dung NO_ROOM.
//  - laneFree(): lan ne co an toan khong (vien, vung cam, vat co dinh, vat la da ghi).
// He toa do: "local" = odometry xe (goc tai cho bam SW1, huong 0 = mui xe); "map" = sa ban (mm).
#include <stdio.h>
#include "ne_vat_can_core.h"
#include "map_config.h"

namespace Ne {

struct MapGuard {
    static constexpr int MaxObj = 4;
    const Route *route = nullptr;
    float sx = 0, sy = 0, sh = 0;   // tu the xe luc bam SW1 tren sa ban (START)
    // vat la da thay trong o vang: tam uoc tinh (sa ban), tong trong so, sai so nho nhat, so mau khop, lan cap nhat cuoi
    float ox[MaxObj] = {}, oy[MaxObj] = {}, ow[MaxObj] = {}, oerr[MaxObj] = {};
    uint8_t on[MaxObj] = {};
    uint32_t oseq[MaxObj] = {}, seq = 0;
    int nObj = 0;

    void clearObjects() { nObj = 0; seq = 0; for (auto &v : on) v = 0; }
    bool confirmed(int k) const { return on[k] >= TOF_CONFIRM_COUNT; }
    void toMap(float lx, float ly, float &mx, float &my) const {
        const float c = cosf(sh), s = sinf(sh);
        mx = sx + lx * c - ly * s; my = sy + lx * s + ly * c;
    }
    static float rectDist(float px, float py, float x0, float y0, float x1, float y1) {
        const float dx = px < x0 ? x0 - px : px > x1 ? px - x1 : 0;
        const float dy = py < y0 ? y0 - py : py > y1 ? py - y1 : 0;
        return hypotf(dx, dy);
    }
    static bool inZone(float mx, float my, float m) {
        return mx >= RANDOM_ZONE_X0 - m && mx <= RANDOM_ZONE_X1 + m && my >= RANDOM_ZONE_Y0 - m && my <= RANDOM_ZONE_Y1 + m;
    }
    // Khoang cach tu diem (sa ban) toi vat da biet gan nhat: hop T1..T13, vung cam, tuong trai / phai / tren.
    // Day san duoi mo o o xuat phat (0..600) va dich (1200..1800); vung cam che phan giua.
    // withPossible: tinh ca 4 hop T14..T17
    static float clearance(float mx, float my, bool withPossible = false) {
        float d = fminf(fminf(mx, float(StaticMap::MAP_WIDTH) - mx), float(StaticMap::MAP_HEIGHT) - my);
        d = fminf(d, my + 200.0f);   // khong di xuong qua 20 cm duoi vach xuat phat / dich
        for (const auto &o : StaticMap::FIXED_OBSTACLES)
            d = fminf(d, rectDist(mx, my, o.x - 0.5f * o.width, o.y - 0.5f * o.length, o.x + 0.5f * o.width, o.y + 0.5f * o.length));
        const auto &f = StaticMap::FORBIDDEN;
        d = fminf(d, rectDist(mx, my, f.xmin, f.ymin, f.xmax, f.ymax));
        if (withPossible)
            for (const auto &o : StaticMap::POSSIBLE_OBSTACLES)
                d = fminf(d, rectDist(mx, my, o.x - 0.5f * o.width, o.y - 0.5f * o.length, o.x + 0.5f * o.width, o.y + 0.5f * o.length));
        return d;
    }
    // Tia (ox, oy) huong (dx, dy) cat hinh chu nhat: quang duong, 1e9 neu khong cat
    static float rayRect(float ox, float oy, float dx, float dy, float x0, float y0, float x1, float y1) {
        float t0 = 0, t1 = 1e9f;
        const float o[2] = {ox, oy}, d[2] = {dx, dy}, lo[2] = {x0, y0}, hi[2] = {x1, y1};
        for (int k = 0; k < 2; ++k) {
            if (fabsf(d[k]) < 1e-6f) { if (o[k] < lo[k] || o[k] > hi[k]) return 1e9f; continue; }
            float ta = (lo[k] - o[k]) / d[k], tb = (hi[k] - o[k]) / d[k];
            if (ta > tb) { const float t = ta; ta = tb; tb = t; }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            if (t0 > t1) return 1e9f;
        }
        return t0;
    }
    // Tia (sa ban) toi vat da biet gan nhat (hop co dinh, vung cam, tuong trai / phai / tren). Chi xet vat trong
    // khoang `range` quanh goc tia (nhanh). Mep duoi (sau vach dich) khong co vat: 1e9.
    static float rayKnown(float ox, float oy, float a, float range) {
        const float dx = cosf(a), dy = sinf(a);
        float t = 1e9f;
        auto box = [&](float x0, float y0, float x1, float y1) {
            if (x1 < ox - range || x0 > ox + range || y1 < oy - range || y0 > oy + range) return;
            t = fminf(t, rayRect(ox, oy, dx, dy, x0, y0, x1, y1));
        };
        for (const auto &o : StaticMap::FIXED_OBSTACLES)
            box(o.x - 0.5f * o.width, o.y - 0.5f * o.length, o.x + 0.5f * o.width, o.y + 0.5f * o.length);
        if (ALL_BOXES_FIXED)
            for (const auto &o : StaticMap::POSSIBLE_OBSTACLES)
                box(o.x - 0.5f * o.width, o.y - 0.5f * o.length, o.x + 0.5f * o.width, o.y + 0.5f * o.length);
        const auto &f = StaticMap::FORBIDDEN;
        box(f.xmin, f.ymin, f.xmax, f.ymax);
        box(-40, -200, 0, StaticMap::MAP_HEIGHT + 40);                                        // tuong trai
        box(StaticMap::MAP_WIDTH, -200, StaticMap::MAP_WIDTH + 40, StaticMap::MAP_HEIGHT + 40); // tuong phai
        box(-40, StaticMap::MAP_HEIGHT, StaticMap::MAP_WIDTH + 40, StaticMap::MAP_HEIGHT + 40); // tuong tren
        return t;
    }
    // Cam bien i NEN do bao nhieu (mm tu dau xe) neu phia truoc chi co vat da biet: gan nhat cua 5 tia trong non 25 do
    float expect(const Pose &car, unsigned i, float range) const {
        static const float my[4] = {25, 25, -25, -25}, yaw[4] = {35.43f * Rad, 0, 0, -35.43f * Rad};
        const float c = cosf(car.h), s = sinf(car.h);
        float mx, mmy; toMap(car.x + 45 * c - my[i] * s, car.y + 45 * s + my[i] * c, mx, mmy);
        const float a = car.h + yaw[i] + sh;
        float t = 1e9f;
        for (int k = -2; k <= 2; ++k) t = fminf(t, rayKnown(mx, mmy, a + k * 6.25f * Rad, range));
        return t - (CAR_FRONT_MM - 45);
    }
    // Khoang cach tu diem (sa ban) toi vat la da xac nhan gan nhat (hop 100 x 100 quanh tam uoc tinh)
    float objDist(float mx, float my) const {
        float d = 1e9f;
        for (int k = 0; k < nObj; ++k)
            if (confirmed(k)) d = fminf(d, rectDist(mx, my, ox[k] - 50, oy[k] - 50, ox[k] + 50, oy[k] + 50));
        return d;
    }

    // 1 mau VL53 (mmFront = mm tu dau xe, da tru OFFSET) da phan loai
    struct Hit {
        float mx = 0, my = 0;     // diem cham (sa ban)
        float dist = 0, a = 0;    // khoang tu mat cam bien, huong tia (sa ban)
        float ps = 0, pd = 0;     // diem cham tren lo trinh dang di: quang duong, lech ngang
        bool zone = false;        // trong o vang
        bool foreign = false;     // vat la (khong phai vat da biet)
        bool onRoute = false;     // vat la nam tren lo trinh dang di, phia truoc <= 500 mm -> Brain ne
    };
    Hit look(const Pose &car, unsigned i, float mmFront, float carS) const {
        static const float my[4] = {25, 25, -25, -25}, yaw[4] = {35.43f * Rad, 0, 0, -35.43f * Rad};
        Hit h;
        const float c = cosf(car.h), s = sinf(car.h);
        const float sxl = car.x + 45 * c - my[i] * s, syl = car.y + 45 * s + my[i] * c;   // mat cam bien
        h.dist = mmFront + (CAR_FRONT_MM - 45);
        const float a = car.h + yaw[i];
        const float hx = sxl + h.dist * cosf(a), hy = syl + h.dist * sinf(a);              // diem cham (local)
        toMap(hx, hy, h.mx, h.my);
        h.a = a + sh;
        h.zone = inZone(h.mx, h.my, RANDOM_ZONE_MARGIN_MM);
        const bool fr = route && route->n >= 2 && route->frenetOf(hx, hy, h.ps, h.pd);
        bool known = clearance(h.mx, h.my, ALL_BOXES_FIXED) <= KNOWN_TOL_MM + 0.25f * h.dist;
        if (known && h.zone && fr && (i == 1 || i == 2)) {
            // cam bien thang: diem cham lech tam lo trinh |pd| (+- tan 12,5 do x khoang do) van gan tam hon vat da biet
            // gan nhat cua lo trinh o do -> khong the la vat da biet
            float px, py, pth, qx, qy; route->at(h.ps, px, py, pth); toMap(px, py, qx, qy);
            if (fabsf(h.pd) + 0.22f * h.dist < clearance(qx, qy, ALL_BOXES_FIXED) - 15.0f) known = false;
        }
        h.foreign = !known;
        h.onRoute = h.foreign && fr && fabsf(h.pd) <= CORRIDOR_MM && h.ps - carS <= 500;
        return h;
    }
    // Ghi vat la (trong o vang, du gan): tam hop = diem cham + 50 mm theo tia. Sai so ~ non cam bien (tan 12,5 do x khoang
    // do) + 20 mm: mau gan tin hon (trong so 1 / sai so^2), mau khop vat cu neu cach <= 50 + sai so ca hai.
    // Tra ve chi so vat (-1: het cho).
    int record(const Hit &h) {
        ++seq;
        const float cx = h.mx + 50 * cosf(h.a), cy = h.my + 50 * sinf(h.a);
        const float err = 0.22f * h.dist + 20, w = 1.0f / (err * err);
        int best = -1; float bd = 1e9f;
        for (int k = 0; k < nObj; ++k) {
            const float d = hypotf(cx - ox[k], cy - oy[k]);
            if (d <= 50 + err + oerr[k] && d < bd) { bd = d; best = k; }
        }
        if (best >= 0) {   // cung vat: trung binh co trong so
            const float f = w / (ow[best] + w);
            ox[best] += (cx - ox[best]) * f; oy[best] += (cy - oy[best]) * f;
            ow[best] += w; oerr[best] = fminf(oerr[best], err);
            if (on[best] < 255) ++on[best];
            oseq[best] = seq;
            return best;
        }
        int k = nObj < MaxObj ? nObj++ : -1;
        if (k < 0)   // day: thay vat chua xac nhan cu nhat (mau nhieu le)
            for (int j = 0; j < MaxObj; ++j)
                if (!confirmed(j) && seq - oseq[j] > 30 && (k < 0 || oseq[j] < oseq[k])) k = j;
        if (k < 0) return -1;
        ox[k] = cx; oy[k] = cy; ow[k] = w; oerr[k] = err; on[k] = 1; oseq[k] = seq;
        return k;
    }
    // Lan ne co an toan khong: diem tam xe tren lo trinh lech side*hug (doan dau / cuoi xien dan) cach vat >= CAR_CLEAR_MM
    bool laneFree(int side, float hug, float s0, float s1) const {
        if (!route || route->n < 2) return true;
        for (float s = s0; s <= s1; s += 20) {
            const float ramp = fminf(1.0f, fminf((s - s0) / 120.0f, (s1 - s) / 160.0f) + 0.15f);
            float px, py, th; route->at(s, px, py, th);
            const float lat = side * hug * ramp, lx = px - lat * sinf(th), ly = py + lat * cosf(th);
            float mx, mmy; toMap(lx, ly, mx, mmy);
            if (clearance(mx, mmy, ALL_BOXES_FIXED) < CAR_CLEAR_MM) return false;   // T14..T17 co dinh: tinh luon
            if (objDist(mx, mmy) < CAR_CLEAR_MM) return false;                      // vat la da ghi
        }
        return true;
    }
    // Khoang cach tu diem (sa ban) toi VIEN (trai / phai / tren, duoi vach xuat phat / dich 200 mm) va VUNG CAM
    static float edgeClear(float mx, float my) {
        float d = fminf(fminf(mx, float(StaticMap::MAP_WIDTH) - mx), float(StaticMap::MAP_HEIGHT) - my);
        d = fminf(d, my + 200.0f);
        const auto &f = StaticMap::FORBIDDEN;
        return fminf(d, rectDist(mx, my, f.xmin, f.ymin, f.xmax, f.ymax));
    }
    // NO_STOP (khong lan ne nao an toan): diem lan = khe ho nho nhat (tam xe) - CAR_CLEAR_MM, cao hon = tot hon.
    // Lan cham VIEN / VUNG CAM (khong bao gio duoc ra / vao) tru them 10000 -> luon xep sau moi lan chi sat hop / vat la.
    float laneScore(int side, float hug, float s0, float s1) const {
        if (!route || route->n < 2) return 0;
        float hard = 1e9f, soft = 1e9f;
        for (float s = s0; s <= s1; s += 20) {
            const float ramp = fminf(1.0f, fminf((s - s0) / 120.0f, (s1 - s) / 160.0f) + 0.15f);
            float px, py, th; route->at(s, px, py, th);
            const float lat = side * hug * ramp, lx = px - lat * sinf(th), ly = py + lat * cosf(th);
            float mx, mmy; toMap(lx, ly, mx, mmy);
            hard = fminf(hard, edgeClear(mx, mmy));
            soft = fminf(soft, fminf(clearance(mx, mmy, ALL_BOXES_FIXED), objDist(mx, mmy)));
        }
        return hard < CAR_CLEAR_MM ? hard - CAR_CLEAR_MM - 10000.0f : soft - CAR_CLEAR_MM;
    }
    // NO_STOP: xe o (s, d, h) so voi lo trinh dang chay (Frenet, nhu Brain). Khoang cach tu 3 diem sau duoi xe (giua, 2 goc)
    // lui them TAIL_LOOK_MM toi vat gan nhat THEO BAN DO: vien, vung cam, hop T1..T17, vat la da ghi (mm, sa ban).
    // Lui ma muc nay < TAIL_EDGE_MM -> Brain thoi lui (sau xe khong co cam bien: ban do thay mat).
    float tailEdge(float s, float d, float h) const {
        if (!route || route->n < 2) return 1e9f;
        const float fi = s / Route::Step;
        int i = int(fi); if (i < 0) i = 0; if (i > route->n - 2) i = route->n - 2;
        const float u = clampf(fi - i, 0, 1);
        const float px = route->x[i] + (route->x[i + 1] - route->x[i]) * u, py = route->y[i] + (route->y[i + 1] - route->y[i]) * u;
        const float th = route->th[i], cx = px - d * sinf(th), cy = py + d * cosf(th), hh = th + h;
        const float c = cosf(hh), sn = sinf(hh), back = CAR_REAR_MM + TAIL_LOOK_MM, half = 0.5f * StaticMap::ROBOT_WIDTH;
        float best = 1e9f;
        for (int e = -1; e <= 1; ++e) {
            float mx, my; toMap(cx - back * c - e * half * sn, cy - back * sn + e * half * c, mx, my);
            best = fminf(best, fminf(clearance(mx, my, ALL_BOXES_FIXED), objDist(mx, my)));   // vien, vung cam, hop, vat la
        }
        return best;
    }
};

static inline bool laneCb(void *ctx, int side, float hug, float s0, float s1) {
    return static_cast<MapGuard *>(ctx)->laneFree(side, hug, s0, s1);
}
static inline float laneScoreCb(void *ctx, int side, float hug, float s0, float s1) {
    return static_cast<MapGuard *>(ctx)->laneScore(side, hug, s0, s1);
}
static inline float tailEdgeCb(void *ctx, float s, float d, float h) {
    return static_cast<MapGuard *>(ctx)->tailEdge(s, d, h);
}

struct RouteSet {
    static constexpr int N = 3, MaxPts = 200;
    static constexpr float NoDiv = 1e9f;
    Route r[N];
    float sDiv[N] = {NoDiv, NoDiv, NoDiv};   // cho re cua lo trinh k (quang duong tren lo trinh 1)
    bool has[N] = {};
    int cur = 0, pending = -1, reroutes = 0;
    Route *active = &r[0];
    MapGuard guard;
    float sb[MapGuard::MaxObj][N];                    // lo trinh k di sat vat la j toi quang duong sb (< 0: khong)
    float bx[MapGuard::MaxObj], by[MapGuard::MaxObj]; // tam vat luc tinh sb (bdone: da tinh)
    bool bdone[MapGuard::MaxObj];
    float hardS[N];      // Brain da xac nhan vat chan THANG phia truoc tren lo trinh k o quang duong nay (< 0: chua)
    uint8_t okCount[4] = {};   // so mau lien tiep cam bien thang chi thay vat da biet (tang toc gan dich)
    bool known[4] = {};        // mau vua roi cua cam bien i khop ban do (vat da biet) -> Tof::sample(isKnown)
    char msg[24] = "";   // su kien cho firmware (#EVT,ROUTE,<msg>); firmware gui roi xoa (msg[0] = 0)
    const float (*p1)[2] = nullptr; int m1 = 0;
    float pts[MaxPts][2];   // dem dung lo trinh 2, 3

    // Lo trinh 1 (sa ban) + tu the xe luc bam SW1 (START)
    bool build(const float (*pts1)[2], int m, float sx, float sy, float sh) {
        guard.sx = sx; guard.sy = sy; guard.sh = sh;
        p1 = pts1; m1 = m;
        for (int k = 0; k < N; ++k) { has[k] = false; sDiv[k] = NoDiv; }
        if (!r[0].build(pts1, m, sx, sy, sh)) return false;
        has[0] = true;
        reset();
        return true;
    }
    // Lo trinh k = lo trinh 1 toi diem gan (brx, bry) nhat, roi duoi tail
    bool addAlt(int k, const float (*tail)[2], int m2, float brx, float bry) {
        if (k <= 0 || k >= N || !has[0] || !tail || m2 <= 0) return false;
        int bi = 0; float bd = 1e18f;
        for (int i = 0; i < m1; ++i) {
            const float d = (p1[i][0] - brx) * (p1[i][0] - brx) + (p1[i][1] - bry) * (p1[i][1] - bry);
            if (d < bd) { bd = d; bi = i; }
        }
        int n = 0;
        for (int i = 0; i <= bi && n < MaxPts; ++i, ++n) { pts[n][0] = p1[i][0]; pts[n][1] = p1[i][1]; }
        for (int i = 0; i < m2 && n < MaxPts; ++i, ++n) { pts[n][0] = tail[i][0]; pts[n][1] = tail[i][1]; }
        if (!r[k].build(pts, n, guard.sx, guard.sy, guard.sh)) return false;
        // quang duong toi diem re tren lo trinh 1: diem mau gan nhat
        const float c = cosf(guard.sh), s = sinf(guard.sh), dx = brx - guard.sx, dy = bry - guard.sy;
        const float lx = dx * c + dy * s, ly = -dx * s + dy * c;
        float best = 1e18f;
        for (int i = 0; i < r[0].n; ++i) {
            const float q = (r[0].x[i] - lx) * (r[0].x[i] - lx) + (r[0].y[i] - ly) * (r[0].y[i] - ly);
            if (q < best) { best = q; sDiv[k] = i * Route::Step; }
        }
        has[k] = true;
        return true;
    }
    void reset() {
        guard.clearObjects();
        for (auto &row : sb) for (auto &v : row) v = -1;
        for (auto &v : bdone) v = false;
        for (auto &v : hardS) v = -1;
        for (auto &v : okCount) v = 0;
        for (auto &v : known) v = false;
        for (auto &rt : r) rt.idx = 0;
        cur = 0; active = &r[0]; guard.route = active; pending = -1; reroutes = 0; msg[0] = 0;
        if (P.goalAt > 0) P.goalAt = r[0].length() - 10;
    }
    void switchTo(int k) {
        r[k].idx = active->idx < r[k].n ? active->idx : r[k].n - 1;
        cur = k; active = &r[k]; guard.route = active;
        if (P.goalAt > 0) P.goalAt = r[k].length() - 10;   // dich cua lo trinh k
    }
    // Lo trinh k co vat la (da xac nhan) tu quang duong s0 tro di khong
    bool blockedFrom(int k, float s0) const {
        if (hardS[k] >= s0) return true;
        for (int j = 0; j < guard.nObj; ++j)
            if (guard.confirmed(j) && sb[j][k] >= s0) return true;
        return false;
    }
    // Tinh lai: lo trinh k di sat vat j (< CORRIDOR_MM tu hop 100 x 100) toi quang duong nao
    void updateBlock(int j) {
        bx[j] = guard.ox[j]; by[j] = guard.oy[j]; bdone[j] = true;
        const float x0 = bx[j] - 50, y0 = by[j] - 50, x1 = bx[j] + 50, y1 = by[j] + 50;
        for (int k = 0; k < N; ++k) {
            sb[j][k] = -1;
            if (!has[k]) continue;
            for (int i = 0; i < r[k].n; ++i) {
                float mx, my; guard.toMap(r[k].x[i], r[k].y[i], mx, my);
                if (fabsf(mx - bx[j]) > 50 + CORRIDOR_MM || fabsf(my - by[j]) > 50 + CORRIDOR_MM) continue;
                if (MapGuard::rectDist(mx, my, x0, y0, x1, y1) < CORRIDOR_MM) sb[j][k] = i * Route::Step;
            }
        }
    }
    // Lo trinh tot nhat de doi sang (khong bi chan): tra k (-1 neu khong co), back = lui bao nhieu (0 = doi luon).
    // objS: vat chan lo trinh dang di o quang duong nay (< 0: khong biet) - nam tren doan chung thi lo trinh k cung bi chan.
    int best(float carS, float &back, float objS = -1) const {
        int bk = -1; float bc = 1e18f;
        for (int k = 0; k < N; ++k) {
            if (!has[k] || k == cur) continue;
            const float sw = fminf(sDiv[cur], sDiv[k]);          // het doan chung (lo trinh 1 la goc)
            const float b = carS <= sw - 30 ? 0 : carS - (sw - 30);
            if (b > REROUTE_MAX_BACK_MM) continue;
            if (objS >= 0 && objS < sw + 80) continue;            // vat o doan chung / ngay cho re
            if (blockedFrom(k, fminf(carS, sw - 30))) continue;
            const float cst = 3 * b + r[k].length() - fminf(carS, sw);
            if (cst < bc) { bc = cst; bk = k; back = b; }
        }
        return bk;
    }
    // Moi mau VL53 moi (mmFront <= 0: khong thay vat): tra ve true = BO QUA (vat da biet / ben canh lo trinh).
    // carS = quang duong xe tren lo trinh.
    bool onSample(const Pose &car, unsigned i, float mmFront, float carS) {
        if (!MAP_GUARD) return false;
        if (i < 4) known[i] = false;
        if (i == 1 || i == 2) {   // cam bien thang: so do khop ban do (chi thay tuong / vat co dinh, hoac khong thay gi)?
            bool ok = true;
            if (mmFront > 0 && mmFront <= 900) {
                const bool expl = mmFront >= guard.expect(car, i, mmFront + 300) - BOOST_TOL_MM;
                ok = expl || (P.goalAt > 0 && mmFront > P.goalAt - carS + 100);   // vat sau vach dich: khong tinh
                // khong giam toc vi vat da biet CHI ngoai o vang (trong o vang vat ngau nhien co the nam sat tuong / hop
                // co dinh, so do trung: giam toc truoc moi vat nhu ban chay tot 30/11)
                if (expl) {
                    const MapGuard::Hit hz = guard.look(car, i, mmFront, carS);
                    known[i] = !MapGuard::inZone(hz.mx, hz.my, 100);
                }
            }
            okCount[i] = ok ? uint8_t(okCount[i] < 255 ? okCount[i] + 1 : 255) : 0;
        }
        if (!(mmFront > 0)) return false;
        const MapGuard::Hit h = guard.look(car, i, mmFront, carS);
        // vat la trong o vang (diem cham trong san, du gan de tin vi tri): ghi lai, tinh lo trinh nao bi chan
        if (h.foreign && h.zone && h.my >= RANDOM_ZONE_Y0 && h.dist <= OBJ_SEE_MM) {
            const int j = guard.record(h);
            if (j >= 0 && guard.confirmed(j) && (!bdone[j] || hypotf(guard.ox[j] - bx[j], guard.oy[j] - by[j]) > 25)) {
                const bool fresh = !bdone[j];
                updateBlock(j);
                if (fresh) snprintf(msg, sizeof(msg), "OBJ_%d_%d", int(lroundf(guard.ox[j])), int(lroundf(guard.oy[j])));
            }
        }
        return !h.onRoute;
    }
    // Moi buoc dieu khien (straight = Brain dang di thang theo lo trinh): vat la da ghi nam tren lo trinh dang di phia
    // truoc, cho re cua lo trinh khac (khong bi chan) con o phia truoc -> doi luon (khong lui, khong ne)
    void onStep(float carS, bool straight) {
        if (!MAP_GUARD || !straight || pending >= 0 || !blockedFrom(cur, carS)) return;
        float back = 0; const int k = best(carS, back);
        if (k >= 0 && back <= 0) { switchTo(k); snprintf(msg, sizeof(msg), "R%d_AHEAD", k + 1); }
    }
    // Brain hoi luc SAP NE (vat la chan thang phia truoc, da xac nhan <= 18 cm): co lo trinh khac khong bi chan ->
    // true + back = lui bao nhieu ve cho re (~0: cho re ngay truoc mat, dung roi doi). Vat chi nam BEN CANH lo trinh
    // (khoang do khong giam khi xe tien) khong lam Brain ne nen khong lam doi duong.
    bool tryReroute(float carS, float &back) {
        if (!MAP_GUARD) return false;
        const float objS = carS + CAR_FRONT_MM + AVOID_START_TOF[1];   // vat chan o khoang nay tren lo trinh dang di
        hardS[cur] = fmaxf(hardS[cur], objS);
        if (pending >= 0 || reroutes >= 3) return false;
        if (carS > active->length() - 80) return false;   // sat dich: khong lui
        float b = 0; const int k = best(carS, b, objS);
        if (k < 0) return false;
        pending = k; ++reroutes; back = fmaxf(b, 1.0f);
        return true;
    }
    // Brain lui xong (su kien REROUTED): doi sang lo trinh da chon
    void onRerouted() {
        if (pending < 0) return;
        switchTo(pending); pending = -1;
        snprintf(msg, sizeof(msg), "R%d_REROUTED", cur + 1);
    }
    // Tang toc gan dich duoc khong: 2 cam bien thang deu >= 2 mau lien tiep chi thay vat da biet, khong co vat la
    // da ghi tren lo trinh phia truoc, khong dang cho lui doi duong
    bool clearAhead() const {
        return pending < 0 && okCount[1] >= 2 && okCount[2] >= 2 && !blockedFrom(cur, active->idx * Route::Step);
    }
};

static inline bool rerouteCb(void *ctx, float carS, float &back) {
    return static_cast<RouteSet *>(ctx)->tryReroute(carS, back);
}
static inline bool boostCb(void *ctx) { return static_cast<RouteSet *>(ctx)->clearAhead(); }

}  // namespace Ne
