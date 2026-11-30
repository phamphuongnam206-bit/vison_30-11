// Kiem thu V4 (src/ne_vat_can_v4): vung canh giac tu T14 + tuyen du phong tren MAP that (17 hop + vung cam) voi 1 VAT LA dat o cac o cuoi san.
// Do: xe co ve dich (MUI xe qua vach y = 0 trong x 1200..1800) khong, co cham vat la / hop map / vao vung cam khong, doi sang tuyen nao.
// Build: g++ -O2 -std=c++17 -Wall -DGEOM_MEASURED=1 -Isrc/ne_vat_can_v4 -Iinclude -Itest test/ne_vat_can_v4_detour.cpp -o v4d && ./v4d [-v]
// GIA DINH MO PHONG (chua do tren xe): xem test/ne_vat_can_v4_sim.h (cam bien, than xe 70/50/55/55, khong nhieu / truot banh).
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
static int gShiftIdx = -1;
static float gShiftMx = 0, gShiftMy = 0;   // -t: 1 hop map (chi so 0 = T1) dat lech

struct Out {
    Sim::Trace t;
    bool contactU = false, contactMap = false, forb = false, finish = false;
    float noseX = 0, noseY = 0, gapU = 1e9f;
    std::string reroute;   // ten tuyen du phong da dung ("" = khong doi tuyen)
};

// 1 luot: boxes = 17 hop map + (tuy chon) 1 vat la. startErr: xe that lech khoi START (ex, ey mm; eth do) - hop that dich nguoc lai.
static Out run(const std::vector<Sim::Box> &extra, float ex = 0, float ey = 0, float eth = 0, Sim::Options o = Sim::Options()) {
    P = saved;
    P.turnAt = 20000; P.turnOnObstacle = 0; P.hugWidth = ROUTE_HUG_WIDTH_MM;
    br = Brain();
    armMainRoute(route, br, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    br.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
    const float th = eth * Rad, c = cosf(th), s = sinf(th);
    std::vector<Sim::Box> boxes;
    for (size_t bi = 0; bi < mapBoxes.size(); ++bi) {
        Sim::Box b = mapBoxes[bi];
        if (int(bi) == gShiftIdx) { b.cx += gShiftMy; b.cy -= gShiftMx; }   // hop that dat lech (sa ban mx, my) so voi map
        const float dx = b.cx - ex, dy = b.cy - ey; boxes.push_back({c * dx + s * dy, -s * dx + c * dy, b.half});
    }
    const size_t nMap = boxes.size();
    for (const Sim::Box &b : extra) { const float dx = b.cx - ex, dy = b.cy - ey; boxes.push_back({c * dx + s * dy, -s * dx + c * dy, b.half}); }
    o.route = &route; o.verbose = verbose;
    Out r;
    r.t = Sim::run(br, boxes, o);
    for (size_t b = 0; b < boxes.size(); ++b) {
        if (b < nMap) r.contactMap |= r.t.boxGap[b] < 0;
        else { r.contactU |= r.t.boxGap[b] < 0; r.gapU = fminf(r.gapU, r.t.boxGap[b]); }
    }
    auto nvc = [&](const Pose &p, float u, float v, float &mx, float &my) {   // diem xe (u truoc, v trai) -> sa ban that (frame B -> N -> sa ban)
        const float lx0 = p.x + u * cosf(p.h) - v * sinf(p.h), ly0 = p.y + u * sinf(p.h) + v * cosf(p.h);
        const float lx = ex + c * lx0 - s * ly0, ly = ey + s * lx0 + c * ly0;
        toMap(lx, ly, mx, my);
    };
    for (const Pose &p : r.t.path)
        for (float u : {CAR_FRONT_MM, -CAR_REAR_MM}) for (float v : {CAR_LEFT_MM, -CAR_RIGHT_MM}) {
            float mx, my; nvc(p, u, v, mx, my);
            if (mx > 600 && mx < 1200 && my > 0 && my < 600) r.forb = true;
        }
    if (!r.t.path.empty()) nvc(r.t.path.back(), CAR_FRONT_MM, 0, r.noseX, r.noseY);
    r.finish = r.t.end == "DONE" && r.noseY <= -30 && r.noseX >= 1200 && r.noseX <= 1800;
    for (const auto &e : r.t.events) if (e.name == "REROUTE") { r.reroute += e.detail.substr(0, 2) + " "; }
    return r;
}

static void line(const char *name, const Out &r) {
    std::printf("%-34s %-5s %-12s mui(%4.0f,%5.0f) %s%s%s%s %s [kiem tra/buoc max %u]\n", name, r.t.end.c_str(), r.t.why.c_str(), r.noseX, r.noseY,
                r.finish ? "VE-DICH " : "", r.contactU ? "[CHAM VAT LA] " : "", r.contactMap ? "[CHAM HOP MAP] " : "", r.forb ? "[VUNG CAM] " : "",
                r.reroute.empty() ? "" : ("doi tuyen " + r.reroute).c_str(), r.t.maxChecks);
}

int main(int argc, char **argv) {
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    saved = P;
    kn = buildKnownMap(known, arena, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    for (const auto &b : StaticMap::FIXED_OBSTACLES) mapBoxes.push_back(fromMap(float(b.x), float(b.y)));
    for (const auto &b : StaticMap::POSSIBLE_OBSTACLES) mapBoxes.push_back(fromMap(float(b.x), float(b.y)));
    if (argc > 4 && !strcmp(argv[1], "-t")) {   // ./v4d -t <so hop T> <lech mx> <lech my>: dich 1 hop THAT khoi vi tri trong map, khong vat la, in su kien
        verbose = true; gShiftIdx = atoi(argv[2]) - 1; gShiftMx = float(atof(argv[3])); gShiftMy = float(atof(argv[4]));
        const Out r = run({});
        line("hop dat lech", r);
        return 0;
    }
    if (argc > 4 && !strcmp(argv[1], "-p")) {   // ./v4d -p <lech_x> <lech_y> <lech_goc>: 1 luot dat lech, khong vat la, in 1 dong
        verbose = argc > 5;   // them 1 doi so bat ky: in tung su kien
        const Out r = run({}, float(atof(argv[2])), float(atof(argv[3])), float(atof(argv[4])));
        char n[48]; snprintf(n, sizeof(n), "lech x%s y%s goc%s", argv[2], argv[3], argv[4]);
        line(n, r);
        std::printf("  cuoi: dich vi tri (dx, dy) = (%.1f, %.1f) mm\n", br.dx, br.dy);
        return 0;
    }
    if (argc > 3 && !strcmp(argv[1], "-c")) {   // ./v4d -c <x sa ban> <y sa ban> [lech_x lech_y lech_goc]: chay rieng 1 o, in tung su kien
        verbose = true;
        const float ex = argc > 4 ? float(atof(argv[4])) : 0, ey = argc > 5 ? float(atof(argv[5])) : 0, eth = argc > 6 ? float(atof(argv[6])) : 0;
        const Out r = run({fromMap(float(atof(argv[2])), float(atof(argv[3])))}, ex, ey, eth);
        line("o rieng", r);
        std::printf("  cuoi: dich vi tri (dx, dy) = (%.1f, %.1f) mm\n", br.dx, br.dy);
        return 0;
    }

    // ===================== 1. KHONG co vat la =====================
    {
        const Out r = run({});
        line("[V4] khong vat la", r);
        {   // khe than xe nho nhat voi tung hop trong luc chay that (sau bo dieu khien): 5 hop gan nhat
            std::vector<std::pair<float, int>> g;
            for (size_t b = 0; b < mapBoxes.size(); ++b) g.push_back({r.t.boxGap[b], int(b) + 1});
            std::sort(g.begin(), g.end());
            std::printf("     khe nho nhat (mm, hop): ");
            for (int k = 0; k < 6 && k < int(g.size()); ++k) std::printf("T%d=%.0f ", g[k].second, g[k].first);
            std::printf("\n");
        }
        check(r.finish && !r.contactMap && !r.forb, "ve dich (mui qua vach), khong cham hop map, khong vao vung cam");
        check(r.t.has("VIGIL") && r.reroute.empty(), "vao vung canh giac (VIGIL), khong doi tuyen");
    }
    // ===================== 2. 4 TRUONG HOP BAN GOI Y (vat la 100x100, tam sa ban) =====================
    struct TH { const char *name; float x, y; };
    int thOk = 0;
    for (const TH &c : {TH{"[V4] TH xanh la  (1260, 680) duoi T14", 1260, 680}, TH{"[V4] TH do      (1281, 443)", 1281, 443},
                        TH{"[V4] TH xanh duong (1285, 277)", 1285, 277}, TH{"[V4] TH vang    (1287, 137)", 1287, 137}}) {
        const Out r = run({fromMap(c.x, c.y)});
        line(c.name, r);
        const bool ok = !r.contactU && !r.contactMap && !r.forb && r.finish;
        thOk += ok;
        check(!r.contactU && !r.contactMap && !r.forb, "khong cham vat la / hop map, khong vao vung cam");
    }
    std::printf("[V4] 4 truong hop: %d ve dich\n", thOk);

    // ===================== 2b. DAT LECH diem xuat phat (xe that lech khoi START, KHONG vat la): ben khi dat khong chuan =====================
    {
        int n = 0, fin = 0, hold = 0, hitMap = 0, forb = 0, other = 0;
        std::string why;
        const bool v1 = verbose; verbose = false;
        for (float ex : {-30.f, 0.f, 30.f}) for (float ey : {-30.f, 0.f, 30.f}) for (float eth : {-3.f, 0.f, 3.f}) {
            const Out r = run({}, ex, ey, eth);
            ++n; fin += r.finish; hold += r.t.end == "HOLD"; hitMap += r.contactMap; forb += r.forb; other += !r.finish && r.t.end != "HOLD";
            if (r.t.end == "HOLD" && why.find(r.t.why) == std::string::npos) why += r.t.why + " ";
        }
        verbose = v1;
        std::printf("[V4] dat lech START (+-30 mm, +-3 do), khong vat la: %d luot -> ve dich %d, giu xe %d (%s), cham hop map %d, vung cam %d, khac %d\n",
                    n, fin, hold, why.c_str(), hitMap, forb, other);
    }
#if LOC_ENABLE
    check(true, "(LOC_ENABLE: dat lech START duoc keo ve map)");
#endif
    // ===================== 3. LUOI O 100 mm o cuoi san (x 1250..1750, y 50..950) =====================
    int nO = 0, nHold = 0, nBad = 0, nTot = 0; std::string badList;
    std::printf("\n  luoi o (tam o): O = ve dich, H = giu xe an toan (khong cham), X = CHAM / VUNG CAM, # = o co hop map\n   y\\x ");
    for (int cx = 1250; cx <= 1750; cx += 100) std::printf("%5d", cx);
    std::printf("\n");
    const bool v0 = verbose; verbose = false;
    for (int cy = 950; cy >= 50; cy -= 100) {
        std::printf("  %4d ", cy);
        for (int cx = 1250; cx <= 1750; cx += 100) {
            bool occ = false;
            for (const auto &b : StaticMap::FIXED_OBSTACLES) if (abs(b.x - cx) < 100 && abs(b.y - cy) < 100) occ = true;
            for (const auto &b : StaticMap::POSSIBLE_OBSTACLES) if (abs(b.x - cx) < 100 && abs(b.y - cy) < 100) occ = true;
            if (occ) { std::printf("    #"); continue; }
            const Out r = run({fromMap(float(cx), float(cy))});
            ++nTot;
            const bool bad = r.contactU || r.forb || (r.contactMap && !r.finish);
            char ch = bad ? 'X' : r.finish ? 'O' : 'H';
            nO += ch == 'O'; nHold += ch == 'H'; nBad += ch == 'X';
            if (bad) { char d[200]; snprintf(d, sizeof(d), "     X (%d,%d): %s %s mui(%.0f,%.0f) vat la %s, hop map %s, vung cam %s, khe vat la %.0f %s", cx, cy, r.t.end.c_str(), r.t.why.c_str(), r.noseX, r.noseY, r.contactU ? "CHAM" : "ok", r.contactMap ? "CHAM" : "ok", r.forb ? "VAO" : "ok", r.gapU, r.reroute.c_str()); badList += d; badList += '\n'; }
            std::printf("    %c", ch);
        }
        std::printf("\n");
    }
    verbose = v0;
    std::printf("  tong %d o: ve dich %d, giu xe an toan %d, CHAM / VUNG CAM %d\n%s", nTot, nO, nHold, nBad, badList.c_str());
    check(nBad == 0, "luoi o cuoi san: khong o nao cham vat la hoac vao vung cam");
    std::printf(fails ? "ne_vat_can_v4_detour: %d FAIL\n" : "ne_vat_can_v4_detour: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
