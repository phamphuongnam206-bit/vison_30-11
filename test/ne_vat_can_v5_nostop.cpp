// Kiem thu V5 KHONG DUNG (NO_STOP 1 = mac dinh cua V5, yeu cau nguoi dung 2/12): xe CHI dung khi toi dich hoac khi XE LOI (mat cam bien thang lau,
// banh ket, mat encoder / gyro); KHONG giu / dung xe vi vat can. Vat can khong ne duoc thi xe bo cham (CREEP_CPS), quay ra ben thoang (ESC), va di tiep.
// Do: moi lan chay phai den DONE (toi dich), khong HOLD / STOP / TIMEOUT; khong dung yen lau (stillTime); khong chay lui; dem cham hop / vung cam de THEO DOI
// (khong co nguong rong cho cac ca vat ep len hanh lang hep: ne duoc ve mat vat ly la khong the, xe cham nhe roi di tiep).
// Build: g++ -O2 -std=c++17 -Wall -DGEOM_MEASURED=1 -Isrc/ne_vat_can_v5 -Iinclude -Itest test/ne_vat_can_v5_nostop.cpp -o v5n && ./v5n [-v]
// Mo hinh banh: SIM_LAG / SIM_DIFF_GAIN (xem test/ne_vat_can_v5_sim.h). GIA DINH MO PHONG (chua do tren xe): than xe 70/50/55/55 (bi quan), 5 tia.
#include <cstdlib>
#include <string>
#include <algorithm>
#include "ne_vat_can_v5_sim.h"
#include "map_config.h"
#include "v5_detour.h"
#include "v5_map.h"

#if !NO_STOP
#error "ne_vat_can_v5_nostop chi danh cho NO_STOP 1 (che do giu xe NO_STOP=0 co test rieng: ne_vat_can_v5_host)"
#endif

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

static bool forward(const Sim::Trace &t) { return !t.negWheel && !t.reversed && !t.has("REVERSE") && !t.has("RETRY_LEFT") && !t.has("RETRY_RIGHT"); }

// Thoi gian dung yen lien tuc dai nhat (s): quang duong < 2 mm trong 0,1 s. Bo 0,6 s dau (xe dung o START) va 0,3 s cuoi (dung o dich).
static float stillTime(const Sim::Trace &t) {
    float best = 0, cur = 0;
    const size_t n = t.path.size();
    for (size_t k = 12; k + 6 < n; ++k) {   // moi mau 50 ms
        const float d = hypotf(t.path[k].x - t.path[k - 2].x, t.path[k].y - t.path[k - 2].y);
        if (d < 2.0f) { cur += 0.05f; best = fmaxf(best, cur); } else cur = 0;
    }
    return best;
}

// ===================== PHAN 1: san trong 1500 mm (cac ca truoc day GIU XE) =====================
static Sim::Trace field(const char *name, const std::vector<Sim::Box> &boxes, Sim::Options o = Sim::Options(), const KnownRect *kr = nullptr, int krn = 0, bool map = true) {
    std::printf("%s\n", name);
    P = saved; P.goalAt = 1500; P.turnAt = 20000; P.turnOnObstacle = 0;
    static Brain b; b = Brain();
    if (map) b.setMap(kr, krn, -400, -700, 2600, 700);
    b.autoSteer = true;
    o.verbose = verbose;
    const Sim::Trace t = Sim::run(b, boxes, o);
    std::printf("  ket thuc %s %s s=%.0f t=%.1fs | ne %d, khe min %.0f, dung yen lau nhat %.2f s, lenh lui %s\n", t.end.c_str(), t.why.c_str(), t.s, t.t, t.avoids,
                t.minGap > 1e8f ? -1.f : t.minGap, stillTime(t), forward(t) ? "khong" : "CO");
    return t;
}

// ===================== PHAN 2..4: map that =====================
struct Out {
    Sim::Trace t;
    bool contactU = false, contactMap = false, forb = false, finish = false;
    float noseX = 0, noseY = 0, still = 0, gapU = 1e9f, minMap = 1e9f;
    int worst = 0;   // hop map gan xe nhat (1-based, theo thu tu map_config)
};

// ex, ey, eth: xe that lech khoi START (hop that dich nguoc lai); drift: do / m xe that quay them so voi odometry (+ = trai); extra: vat la (toa do SW1).
static Out run(const std::vector<Sim::Box> &extra, float ex = 0, float ey = 0, float eth = 0, float drift = 0) {
    P = saved;
    P.turnAt = 20000; P.turnOnObstacle = 0; P.hugWidth = ROUTE_HUG_WIDTH_MM;
    br = Brain();
    armMainRoute(route, br, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    br.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
    const float th = eth * Rad, c = cosf(th), s = sinf(th);
    std::vector<Sim::Box> boxes;
    for (const Sim::Box &b : mapBoxes) { const float dx = b.cx - ex, dy = b.cy - ey; boxes.push_back({c * dx + s * dy, -s * dx + c * dy, b.half}); }
    const size_t nMap = boxes.size();
    for (const Sim::Box &b : extra) { const float dx = b.cx - ex, dy = b.cy - ey; boxes.push_back({c * dx + s * dy, -s * dx + c * dy, b.half}); }
    Sim::Options o; o.route = &route; o.verbose = verbose; o.odoDriftDegPerM = drift;
    if (const char *bs = getenv("NVC_BIAS")) o.rangeBiasMm = float(atof(bs));
    Out r;
    r.t = Sim::run(br, boxes, o);
    for (size_t b = 0; b < boxes.size(); ++b) {
        if (b < nMap) { r.contactMap |= r.t.boxGap[b] <= 0.01f; if (r.t.boxGap[b] < r.minMap) { r.minMap = r.t.boxGap[b]; r.worst = int(b) + 1; } }
        else { r.contactU |= r.t.boxGap[b] <= 0.01f; r.gapU = fminf(r.gapU, r.t.boxGap[b]); }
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
    r.still = stillTime(r.t);
    return r;
}

static void line(const char *name, const Out &r) {
    std::printf("    %-24s %-5s %-7s mui(%4.0f,%5.0f) %s%s%s%s gap vat la %.1f, hop map min %.1f (T%d), dung yen %.2f s\n", name, r.t.end.c_str(), r.t.why.c_str(), r.noseX, r.noseY,
                r.finish ? "VE-DICH " : "KHONG-QUA-VACH ", r.contactU ? "[CHAM VAT LA] " : "", r.contactMap ? "[CHAM HOP MAP] " : "", r.forb ? "[VUNG CAM] " : "",
                r.gapU > 1e8f ? -1.f : r.gapU, r.minMap, r.worst, r.still);
}

struct Tally {
    int n = 0, fin = 0, done = 0, hit = 0, forb = 0;
    float still = 0;
    std::string notDone;
    bool list = false;   // in tung luot khong ve dich / vao vung cam
    void add(const Out &r, const char *tag = "") {
        ++n; fin += r.finish; done += r.t.end == "DONE"; hit += r.contactMap || r.contactU; forb += r.forb; still = fmaxf(still, r.still);
        if (r.t.end != "DONE") { char d[80]; snprintf(d, sizeof(d), " %s%s/%s", tag, r.t.end.c_str(), r.t.why.c_str()); notDone += d; }
        if (list && (!r.finish || r.forb)) line(tag, r);
    }
    void print(const char *name) const {
        std::printf("  %-46s %3d luot: DONE %3d (ve dich %3d), cham %3d, vung cam %3d, dung yen lau nhat %.2f s%s\n", name, n, done, fin, hit, forb, still,
                    notDone.empty() ? "" : (" | KHONG DEN DICH:" + notDone).c_str());
    }
};

int main(int argc, char **argv) {
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    saved = P;
    kn = buildKnownMap(known, arena, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    for (const auto &b : StaticMap::FIXED_OBSTACLES) mapBoxes.push_back(fromMap(float(b.x), float(b.y)));
    // SIM_EMPTY="14,16": cac o vat ngau nhien de TRONG tren san mo phong (bo nao van coi ca 4 o la hop da biet, nhu tren xe)
    const char *empty = getenv("SIM_EMPTY");
    for (const auto &b : StaticMap::POSSIBLE_OBSTACLES) {
        char id[8]; snprintf(id, sizeof(id), "%d", b.id);
        bool skip = false;
        if (empty) for (const char *q = empty; *q; ) { const char *e = strchr(q, ','); const size_t n = e ? size_t(e - q) : strlen(q);
            if (n == strlen(id) && !strncmp(q, id, n)) skip = true; q += n + (e ? 1 : 0); }
        if (!skip) mapBoxes.push_back(fromMap(float(b.x), float(b.y)));
    }
    if (empty) std::printf("SIM_EMPTY=%s\n", empty);
    std::printf("NO_STOP=%d ZONE_A_REACTIVE=%d NUDGE_ENABLE=%d LOC_ENABLE=%d ADAPT_COMP=%d\n", NO_STOP, ZONE_A_REACTIVE, NUDGE_ENABLE, LOC_ENABLE, ADAPT_COMP);

    // ---- 1. SAN TRONG: khong du cho / khong du du lieu -> khong duoc giu xe ----
    {
        const auto ok = field("[V5 khong dung] hop giua, map san trong (ne duoc binh thuong)", {{700, 0, 50}});
        check(ok.end == "DONE" && ok.why == "GOAL" && ok.avoids == 1 && ok.minGap >= 15 && forward(ok), "van NE binh thuong khi co cho: 1 lan ne, khe >= 15 mm, toi GOAL");
        static const KnownRect walls[] = {{550, 150, 900, 260}, {550, -260, 900, -150}};
        const std::vector<Sim::Box> b = {{700, 0, 50}, {650, 205, 55}, {800, 205, 55}, {650, -205, 55}, {800, -205, 55}};
        const auto t = field("[V5 khong dung] hai ben chat (hop MAP 2 ben)", b, Sim::Options(), walls, 2);
        check(t.end == "DONE" && t.why == "GOAL" && forward(t) && stillTime(t) <= 1.0f, "het cho ne: KHONG giu xe (cu: HOLD NO_ROOM), bo cham + ESC, toi GOAL");
        const std::vector<Sim::Box> b2 = {{700, 0, 50}, {640, 190, 50}, {640, -190, 50}};
        const auto u = field("[V5 khong dung] hai ben chat (vat la 2 ben)", b2);
        check(u.end == "DONE" && u.why == "GOAL" && forward(u) && stillTime(u) <= 1.0f, "KHONG giu xe (cu: HOLD NO_ROOM / NO_SIDE_DATA), toi GOAL");
        Sim::Options o1; o1.deadMask = 1 | 8;
        const auto v = field("[V5 khong dung] J8 + J11 tat, hop giua", {{700, 0, 50}}, o1);
        check(v.end == "DONE" && v.why == "GOAL" && forward(v) && stillTime(v) <= 1.0f, "thieu du lieu 2 ben: KHONG giu xe (cu: NO_SIDE_DATA), toi GOAL");
        Sim::Options o2; o2.errMask = 1 | 8;
        const auto w = field("[V5 khong dung] J8 + J11 loi do (ma 7), hop giua", {{700, 0, 50}}, o2);
        check(w.end == "DONE" && w.why == "GOAL" && forward(w) && stillTime(w) <= 1.0f, "kenh cheo loi do: KHONG giu xe, toi GOAL");
        const auto x = field("[V5 khong dung] khong co map, hop giua", {{700, 0, 50}}, Sim::Options(), nullptr, 0, false);
        check(x.end == "DONE" && x.why == "GOAL" && forward(x) && stillTime(x) <= 1.0f, "NO_MAP: KHONG giu xe (cu: NO_SIDE_DATA), toi GOAL");
        Sim::Options o3; o3.staleMask = 8; o3.staleAfterMs = 500;
        const auto y = field("[V5 khong dung] J11 ngung gui mau, hop giua", {{700, 0, 50}}, o3);
        check(y.end == "DONE" && y.why == "GOAL" && y.minGap >= 15 && forward(y), "mat 1 tia cheo: ne ben con du lieu, toi GOAL, khe >= 15 mm");
    }

    // ---- 2. MAP THAT, khong vat la: dat lech START (xe that lech khoi START), toa do SW1 ----
    {
        Tally ta; ta.list = true;
        for (float ex : {-30.f, 0.f, 30.f}) for (float ey : {-30.f, 0.f, 30.f}) for (float eth : {-3.f, 0.f, 3.f}) ta.add(run({}, ex, ey, eth), "dat-lech:");
        std::printf("[V5 khong dung] map that, KHONG vat la\n"); ta.print("dat lech START +-30 mm / +-3 do");
        check(ta.done == ta.n && ta.fin >= ta.n - 3, "dat lech START: moi luot DONE (khong giu xe o T5 / T11 ...), >= n-3 luot mui qua vach (xe lech goc 3 do + 30 mm: cuoi tuyen lech > 100 mm)");
        check(ta.still <= 1.0f, "khong dung yen > 1 s");
        Tally td;
        for (float d : {-2.0f, -1.5f, -1.0f, -0.5f, 0.5f, 1.0f, 1.5f, 2.0f}) td.add(run({}, 0, 0, 0, d), "troi:");
        td.print("odometry troi 0,5..2 do / m (2 phia)");
        check(td.done == td.n && td.fin == td.n, "odometry troi (banh nhich ra / encoder lech): moi luot DONE va mui qua vach");
        check(td.still <= 1.0f, "khong dung yen > 1 s");
        Tally tb; tb.list = true;
        for (float ex : {-30.f, 0.f, 30.f}) for (float ey : {-30.f, 30.f}) for (float eth : {-3.f, 3.f}) tb.add(run({}, ex, ey, eth, ex > 0 ? 1.0f : -1.0f), "lech+troi:");
        tb.print("dat lech + odometry troi 1 do / m (xau nhat)");
        check(tb.done == tb.n && tb.fin >= tb.n - 3, "dat lech + troi: moi luot DONE, >= n-3 luot mui qua vach");
    }

    // ---- 3. VAT LA tren lo trinh: moi vi tri s (50 mm) x 3 do lech ----
    {
        Tally tr;
        for (float s = 100; s <= 2350; s += 50)
            for (float off : {0.f, 40.f, -40.f}) {
                const int k = int(s / Route::Step);
                run({});   // dam bao route da dung
                const Sim::Box b = {route.x[k] - off * sinf(route.th[k]), route.y[k] + off * cosf(route.th[k]), 50};
                char tag[40]; snprintf(tag, sizeof(tag), "s%.0f/%+.0f:", s, off);
                tr.add(run({b}), tag);
            }
        std::printf("[V5 khong dung] map that + 1 vat la dat tren lo trinh (s 100..2350, lech 0 / +-40)\n"); tr.print("vat la tren lo trinh");
        check(tr.done == tr.n && tr.fin >= tr.n - 8, "moi luot DONE (khong HOLD / STOP) du vat dat o dau, >= n-8 luot mui qua vach");
        check(tr.still <= 1.5f, "khong dung yen > 1,5 s (bo cham + quay ra, khong dung)");
        std::printf("  GHI CHU: %d / %d luot CHAM vat (mo phong bi quan: than xe 70/50/55/55; vat de len hanh lang hep thi khong ne duoc)\n", tr.hit, tr.n);
    }

    // ---- 4. LUOI O 100 mm o cuoi san (vat la, tam o) ----
    {
        Tally tg; std::string bad;
        const bool v0 = verbose; verbose = false;
        for (int cy = 950; cy >= 50; cy -= 100)
            for (int cx = 1250; cx <= 1750; cx += 100) {
                bool occ = false;
                for (const auto &b : StaticMap::FIXED_OBSTACLES) if (abs(b.x - cx) < 100 && abs(b.y - cy) < 100) occ = true;
                for (const auto &b : StaticMap::POSSIBLE_OBSTACLES) if (abs(b.x - cx) < 100 && abs(b.y - cy) < 100) occ = true;
                if (occ) continue;
                char tag[40]; snprintf(tag, sizeof(tag), "(%d,%d):", cx, cy);
                const Out r = run({fromMap(float(cx), float(cy))});
                tg.add(r, tag);
                if (r.contactU || r.forb) { char d[48]; snprintf(d, sizeof(d), " (%d,%d)%s%s", cx, cy, r.contactU ? "C" : "", r.forb ? "V" : ""); bad += d; }
            }
        verbose = v0;
        std::printf("[V5 khong dung] vat la o cuoi san (luoi 100 mm)\n"); tg.print("luoi o cuoi san");
        std::printf("  o cham vat la (C) / vung cam (V):%s\n", bad.empty() ? " khong" : bad.c_str());
        check(tg.done == tg.n && tg.fin == tg.n, "moi o: DONE (khong giu xe) va mui qua vach");
        check(tg.forb <= 1, "vao vung cam <= 1 o (xem danh sach tren)");
        int ok4 = 0, graze = 0;
        for (const auto &c : {std::pair<float, float>{1260, 680}, {1281, 443}, {1285, 277}, {1287, 137}}) {
            const Out r = run({fromMap(c.first, c.second)});
            char nm[40]; snprintf(nm, sizeof(nm), "TH (%.0f,%.0f)", c.first, c.second); line(nm, r);
            // minMap >= 0: khong co tam hop nam trong than xe (cham that). minMap = 0,0: 1 diem vien cua than xe BI QUAN (70/50/55/55) cham mep hop (quet), tuy mo hinh banh / LOC
            ok4 += r.finish && !r.contactU && r.minMap >= 0 && !r.forb;
            graze += r.contactMap;
        }
        check(ok4 == 4, "4 truong hop vat la cua nguoi dung (T14..T17): ve dich, KHONG cham vat la, KHONG de tam hop vao than xe, khong vung cam");
        if (graze) std::printf("  GHI CHU: %d / 4 truong hop quet mep hop map (khe 0,0 mm theo than xe bi quan; xe that nho hon, do chua do)\n", graze);
    }
    std::printf(fails ? "ne_vat_can_v5_nostop: %d FAIL\n" : "ne_vat_can_v5_nostop: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
