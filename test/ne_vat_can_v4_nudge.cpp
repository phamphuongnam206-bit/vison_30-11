// Kiem thu NE NHE V4.2 (src/ne_vat_can_v4, NUDGE_*): xe bam tuyen chinh tren MAP that (17 hop + vung cam), khong vat la, khi xe / hop / odometry khong chuan.
// Mo phong cac loi thay trong log chay that 30/11: xe troi lech trai so voi odometry, dat START lech, hop dat lech vai chuc mm.
// Do: ve dich (MUI qua vach), cham hop, vao vung cam, giu xe; so sanh -DNUDGE_ENABLE=0 / 1.
// Build: g++ -O2 -std=c++17 -Wall -DGEOM_MEASURED=1 -Isrc/ne_vat_can_v4 -Iinclude -Itest test/ne_vat_can_v4_nudge.cpp -o v4n && ./v4n [-v]
// GIA DINH MO PHONG (chua do tren xe): xem test/ne_vat_can_v4_sim.h.
#include <cstdlib>
#include <string>
#include <algorithm>
#include "ne_vat_can_v4_sim.h"
#include "map_config.h"
#include "v4_detour.h"
#include "v4_map.h"

using namespace Ne;
static int fails = 0;
static bool verbose = false;
static void check(bool ok, const char *m) { std::printf("  %s %s\n", ok ? "PASS" : "FAIL", m); if (!ok) ++fails; }

static Sim::Box fromMap(float mx, float my, float half = 50) { return {my - ROUTE_START_Y, ROUTE_START_X - mx, half}; }
static void toMap(float lx, float ly, float &mx, float &my) { mx = ROUTE_START_X - ly; my = ROUTE_START_Y + lx; }

static Route route;
static Brain br;
static KnownRect known[KnownMax];
static KnownRect arena;
static int kn = 0;
static std::vector<Sim::Box> mapBoxes;
static Params saved;

struct Out {
    Sim::Trace t;
    bool contactMap = false, forb = false, finish = false;
    float noseX = 0, noseY = 0, minGap = 1e9f;
    int worst = 0;   // hop gan nhat (1-based)
};

static unsigned rngState = 1;
static float rnd() { rngState = rngState * 1664525u + 1013904223u; return float((rngState >> 8) & 0xFFFF) / 65535.0f * 2.0f - 1.0f; }   // [-1, 1]

// ex, ey, eth: xe that lech khoi START (hop that dich nguoc lai). drift: do/m xe that quay them so voi odometry (+ = trai). jit: moi hop that lech ngau nhien +-jit mm.
static Out run(float ex, float ey, float eth, float drift, float jit, unsigned seed, const std::vector<Sim::Box> &extra = {}) {
    P = saved;
    P.turnAt = 20000; P.turnOnObstacle = 0; P.hugWidth = ROUTE_HUG_WIDTH_MM;
    br = Brain();
    armMainRoute(route, br, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    br.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
    const float th = eth * Rad, c = cosf(th), s = sinf(th);
    rngState = seed * 7919u + 13u;
    std::vector<Sim::Box> boxes;
    for (const Sim::Box &b0 : mapBoxes) {
        Sim::Box b = b0;
        if (jit > 0) { b.cx += jit * rnd(); b.cy += jit * rnd(); }
        const float dx = b.cx - ex, dy = b.cy - ey; boxes.push_back({c * dx + s * dy, -s * dx + c * dy, b.half});
    }
    const size_t nMap = boxes.size();
    for (const Sim::Box &b : extra) { const float dx = b.cx - ex, dy = b.cy - ey; boxes.push_back({c * dx + s * dy, -s * dx + c * dy, b.half}); }
    Sim::Options o; o.route = &route; o.verbose = verbose; o.odoDriftDegPerM = drift; if (const char *bs = getenv("NVC_BIAS")) o.rangeBiasMm = float(atof(bs));
    Out r;
    r.t = Sim::run(br, boxes, o);
    for (size_t b = 0; b < nMap; ++b) {
        r.contactMap |= r.t.boxGap[b] <= 0.01f;   // carGap = 0: 1 diem vien xe nam TRONG hop (< 0 chi khi tam hop nam trong xe)
        if (r.t.boxGap[b] < r.minGap) { r.minGap = r.t.boxGap[b]; r.worst = int(b) + 1; }
    }
    auto nvc = [&](const Pose &p, float u, float v, float &mx, float &my) {
        const float lx0 = p.x + u * cosf(p.h) - v * sinf(p.h), ly0 = p.y + u * sinf(p.h) + v * cosf(p.h);
        toMap(ex + c * lx0 - s * ly0, ey + s * lx0 + c * ly0, mx, my);
    };
    for (const Pose &p : r.t.path)
        for (float u : {CAR_FRONT_MM, -CAR_REAR_MM}) for (float v : {CAR_LEFT_MM, -CAR_RIGHT_MM}) {
            float mx, my; nvc(p, u, v, mx, my);
            if (mx > 600 && mx < 1200 && my > 0 && my < 600) r.forb = true;
        }
    if (!r.t.path.empty()) nvc(r.t.path.back(), CAR_FRONT_MM, 0, r.noseX, r.noseY);
    r.finish = r.t.end == "DONE" && r.noseY <= -30 && r.noseX >= 1200 && r.noseX <= 1800;
    return r;
}

struct Tally {
    int n = 0, fin = 0, hold = 0, hit = 0, forb = 0, bad = 0;
    float worstGap = 1e9f; int worstBox = 0;
    void add(const Out &r) {
        ++n; fin += r.finish; hold += r.t.end == "HOLD"; hit += r.contactMap; forb += r.forb;
        bad += r.contactMap || r.forb;
        if (r.minGap < worstGap) { worstGap = r.minGap; worstBox = r.worst; }
    }
    void print(const char *name) const {
        std::printf("  %-44s %3d luot: ve dich %3d, giu xe %3d, CHAM hop %3d, vung cam %3d | khe nho nhat %5.1f mm (T%d)\n", name, n, fin, hold, hit, forb, worstGap, worstBox);
    }
};

int main(int argc, char **argv) {
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    const bool list = argc > 1 && !strcmp(argv[1], "-l");
    saved = P;
    kn = buildKnownMap(known, arena, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    for (const auto &b : StaticMap::FIXED_OBSTACLES) mapBoxes.push_back(fromMap(float(b.x), float(b.y)));
    for (const auto &b : StaticMap::POSSIBLE_OBSTACLES) mapBoxes.push_back(fromMap(float(b.x), float(b.y)));
    std::printf("NUDGE_ENABLE = %d, NUDGE_MAX_MM = %.0f\n", NUDGE_ENABLE, NUDGE_MAX_MM);
    if (argc > 4 && !strcmp(argv[1], "-p")) {   // ./v4n -p <lech_x> <lech_y> <lech_goc> [drift]: 1 luot dat lech, in tung su kien
        verbose = true;
        const Out r = run(float(atof(argv[2])), float(atof(argv[3])), float(atof(argv[4])), argc > 5 ? float(atof(argv[5])) : 0, 0, 0);
        std::printf("%s %s mui(%.0f,%.0f) s=%.0f %s cham=%d vungcam=%d khe=%.1f (T%d) maxlech=%.0f\n", r.t.end.c_str(), r.t.why.c_str(), r.noseX, r.noseY, r.t.s, r.finish ? "VE-DICH" : "", r.contactMap, r.forb, r.minGap, r.worst, r.t.maxAbsY);
        if (argc > 6) {   // them doi so thu 6 (so hop T): in duong di (moi 50 ms) khi xe cach hop do < 60 mm
            const int tb = atoi(argv[6]) - 1;
            for (size_t k = 0; k < r.t.path.size(); ++k) {
                const Pose &q = r.t.path[k];
                const float g = Sim::carGap(q, mapBoxes[tb]);
                float mx, my; toMap(q.x, q.y, mx, my);
                if (g < 60) std::printf("   t=%5.2f xe(%4.0f,%4.0f) h=%6.1f  khe T%d = %5.1f\n", k * 0.05f, mx, my, 90 + q.h / Rad, tb + 1, g);
            }
        }
        return 0;
    }
    if (argc > 4 && !strcmp(argv[1], "-d")) {   // ./v4n -d <drift do/m> <jit mm> <seed>: 1 luot, in su kien
        verbose = true;
        const Out r = run(0, 0, 0, float(atof(argv[2])), float(atof(argv[3])), unsigned(atoi(argv[4])));
        std::printf("%s %s mui(%.0f,%.0f) %s cham=%d vungcam=%d khe=%.1f (T%d) maxlech=%.0f\n", r.t.end.c_str(), r.t.why.c_str(), r.noseX, r.noseY, r.finish ? "VE-DICH" : "", r.contactMap, r.forb, r.minGap, r.worst, r.t.maxAbsY);
        return 0;
    }

    if (argc > 1 && !strcmp(argv[1], "-s")) {   // 1 dong tom tat (de quet tham so)
        Tally nom, a, b, c, d, e, f;
        const Out r0 = run(0, 0, 0, 0, 0, 0); nom.add(r0);
        float g[3] = {1e9f, 1e9f, 1e9f};
        for (size_t k = 0; k < mapBoxes.size(); ++k) { if (k == 2) g[0] = r0.t.boxGap[k]; if (k == 8) g[1] = r0.t.boxGap[k]; if (k == 13) g[2] = r0.t.boxGap[k]; }
        for (float d : {-1.5f, -1.0f, 1.0f, 1.5f}) a.add(run(0, 0, 0, d, 0, 0));
        for (float ex : {-30.f, 0.f, 30.f}) for (float ey : {-30.f, 0.f, 30.f}) for (float eth : {-3.f, 0.f, 3.f}) b.add(run(ex, ey, eth, 0, 0, 0));
        for (unsigned sd = 1; sd <= 24; ++sd) { c.add(run(0, 0, 0, 0, 15, sd)); d.add(run(0, 0, 0, 1.0f, 15, sd)); e.add(run(0, 0, 0, 0, 25, sd)); }
        for (unsigned sd = 1; sd <= 30; ++sd) { rngState = sd * 31u + 5u; f.add(run(30 * rnd(), 30 * rnd(), 3 * rnd(), 1.5f * rnd(), 15, sd)); }
        auto pr = [](const char *n, const Tally &t) { std::printf(" %s:%d/%d/%d/%d", n, t.fin, t.hit, t.hold, t.forb); };
        std::printf("nom %s T3=%.0f T9=%.0f T14=%.0f |", r0.finish ? "OK" : "XX", g[0], g[1], g[2]);
        pr("drift", a); pr("dat", b); pr("hop15", c); pr("hop15+d", d); pr("hop25", e); pr("tong", f);
        const int bad = a.hit + b.hit + c.hit + d.hit + e.hit + f.hit, fin = a.fin + b.fin + c.fin + d.fin + e.fin + f.fin, tot = a.n + b.n + c.n + d.n + e.n + f.n;
        std::printf(" | TONG ve-dich %d/%d cham %d\n", fin, tot, bad);
        return 0;
    }
    // ---- 1. khong sai so
    Tally t0;
    {
        const Out r = run(0, 0, 0, 0, 0, 0);
        t0.add(r);
        std::vector<std::pair<float, int>> g;
        for (size_t b = 0; b < mapBoxes.size(); ++b) g.push_back({r.t.boxGap[b], int(b) + 1});
        std::sort(g.begin(), g.end());
        std::printf("1. xe + hop + odometry chuan:  %s, khe nho nhat voi tung hop: ", r.finish ? "VE-DICH" : r.t.end.c_str());
        for (int k = 0; k < 6; ++k) std::printf("T%d=%.0f ", g[k].second, g[k].first);
        std::printf(" | lech ngang toi da khoi tuyen %.0f mm\n", r.t.maxAbsY);
        check(r.finish && !r.contactMap && !r.forb, "chuan: ve dich, khong cham hop, khong vao vung cam");
        check(r.t.maxAbsY <= NUDGE_MAX_MM + 15, "chuan: lech khoi tuyen nhe (khong qua NUDGE_MAX + 15 mm)");
    }
    // ---- 2. xe troi so voi odometry (do / m)
    Tally td; Tally tdPos, tdNeg;
    for (float d : {-2.0f, -1.5f, -1.0f, -0.5f, 0.5f, 1.0f, 1.5f, 2.0f}) { const Out r = run(0, 0, 0, d, 0, 0); td.add(r); (d > 0 ? tdPos : tdNeg).add(r); }
    std::printf("2. odometry troi:\n"); tdNeg.print("xe troi PHAI 0.5..2 do/m"); tdPos.print("xe troi TRAI 0.5..2 do/m (giong log that)");
    // ---- 3. dat lech START
    Tally tp, tpd;
    for (float ex : {-30.f, 0.f, 30.f}) for (float ey : {-30.f, 0.f, 30.f}) for (float eth : {-3.f, 0.f, 3.f}) {
        const Out a = run(ex, ey, eth, 0, 0, 0);
        tp.add(a);
        if (list) std::printf("    lech x%+.0f y%+.0f g%+.0f: %-5s %-12s mui(%4.0f,%5.0f) s=%.0f cham=%d vungcam=%d khe=%.1f (T%d)\n", ex, ey, eth, a.t.end.c_str(), a.t.why.c_str(), a.noseX, a.noseY, a.t.s, a.contactMap, a.forb, a.minGap, a.worst);
        tpd.add(run(ex, ey, eth, 1.0f, 0, 0));
    }
    std::printf("3. dat lech START +-30 mm / +-3 do:\n"); tp.print("odometry chuan"); tpd.print("+ xe troi trai 1 do/m");
    // ---- 4. hop that dat lech +-15 mm so voi map
    Tally tj, tjd, tj2;
    for (unsigned sd = 1; sd <= 24; ++sd) { tj.add(run(0, 0, 0, 0, 15, sd)); tjd.add(run(0, 0, 0, 1.0f, 15, sd)); tj2.add(run(0, 0, 0, 0, 25, sd)); }
    std::printf("4. hop that lech ngau nhien so voi map (24 mau):\n"); tj.print("hop lech +-15 mm"); tjd.print("hop lech +-15 mm + troi trai 1 do/m"); tj2.print("hop lech +-25 mm");
    // ---- 5. tong hop kho: dat lech + troi + hop lech
    Tally th;
    for (unsigned sd = 1; sd <= 30; ++sd) { rngState = sd * 31u + 5u; th.add(run(30 * rnd(), 30 * rnd(), 3 * rnd(), 1.5f * rnd(), 15, sd)); }
    std::printf("5. tong hop (dat lech + troi +-1.5 do/m + hop lech +-15 mm, 30 mau):\n"); th.print("tat ca sai so cung luc");

    // Cong cu so sanh (khong nam trong run_host_tests.py): so lieu in o tren de doc, khong co nguong PASS cho cac ca sai so (xe that khong bao dam du khe).
    std::printf(fails ? "ne_vat_can_v4_nudge: %d FAIL\n" : "ne_vat_can_v4_nudge: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
