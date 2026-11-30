// Chay ne_vat_can (ban cu, -DSIM_OLD_CORE) hoac V2 tren MAP that (include/map_config.h) theo lo trinh 73 diem, ghi JSON
// (toa do sa ban) de ve len trang web so sanh. Moi tinh huong: duong di cua xe, su kien, ket thuc, khe ho voi tung hop.
//   V2 : g++ -O2 -std=c++17 -DGEOM_MEASURED=1 -Isrc/ne_vat_can_v2 -Iinclude -Itest test/ne_vat_can_v2_map.cpp -o m2 && ./m2 v2.json
//   cu : g++ -O2 -std=c++17 -DSIM_OLD_CORE -I<thu muc co ne_vat_can_core.h + config cua d42ea39> -Isrc -Iinclude -Itest
//        test/ne_vat_can_v2_map.cpp -o m1 && ./m1 cu.json
#include <cstdlib>
#include <string>
#include "ne_vat_can_v2_sim.h"
#include "map_config.h"
#ifdef SIM_OLD_CORE
#include "ne_vat_can_route.h"
#else
#include "v2_route.h"
#include "v2_map.h"
#endif

using namespace Ne;
static Route route;

// sa ban <-> he toa do luc bam SW1 (START 300,-65, huong 90 do): lx = my - StartY, ly = StartX - mx
static Sim::Box fromMap(float mx, float my, float half = 50) { return {my - ROUTE_START_Y, ROUTE_START_X - mx, half}; }
static void toMap(float lx, float ly, float &mx, float &my) { mx = ROUTE_START_X - ly; my = ROUTE_START_Y + lx; }

struct Scenario { std::string group, name; bool fixed; float s = -1, off = 0; };

int main(int argc, char **argv) {
    route.build(ROUTE_POINTS, ROUTE_POINT_COUNT, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    P.goalAt = route.length() - 10; P.turnAt = 20000; P.turnOnObstacle = 0; P.hugWidth = ROUTE_HUG_WIDTH_MM;
    std::vector<Sim::Box> mapBoxes;
    for (const auto &b : StaticMap::FIXED_OBSTACLES) mapBoxes.push_back(fromMap(b.x, b.y));
    for (const auto &b : StaticMap::POSSIBLE_OBSTACLES) mapBoxes.push_back(fromMap(b.x, b.y));
#ifndef SIM_OLD_CORE
    static KnownRect known[KnownMax]; KnownRect arena;
    const int kn = buildKnownMap(known, arena, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    static const KnownRect none[1] = {{-9999, -9999, -9998, -9998}};
#endif
    std::vector<Scenario> sc;
    sc.push_back({"map", "Map that, khong hop la", true});
    for (float s : {700.f, 1300.f, 1900.f}) for (float off : {0.f, 40.f}) {
        char n[64]; snprintf(n, sizeof(n), "Map that + hop la s=%.0f lech %+.0f", s, off);
        sc.push_back({"map", n, true, s, off});
    }
    for (float s : {600.f, 1250.f, 1700.f}) for (float off : {0.f, 40.f, -40.f}) {
        char n[64]; snprintf(n, sizeof(n), "Chi bien san + hop la s=%.0f lech %+.0f", s, off);
        sc.push_back({"open", n, false, s, off});
    }
    FILE *f = argc > 1 ? fopen(argv[1], "w") : stdout;
#ifdef SIM_OLD_CORE
    fprintf(f, "{\"variant\":\"cu\",\"route\":[");
#else
    fprintf(f, "{\"variant\":\"v2\",\"route\":[");
#endif
    for (int i = 0; i < route.n; ++i) { float mx, my; toMap(route.x[i], route.y[i], mx, my); fprintf(f, "%s[%.0f,%.0f]", i ? "," : "", mx, my); }
    fprintf(f, "],\"scenarios\":[");
    int idx = 0;
    for (const Scenario &c : sc) {
        std::vector<Sim::Box> boxes = c.fixed ? mapBoxes : std::vector<Sim::Box>{};
        int extra = -1;
        if (c.s >= 0) {
            const int k = int(c.s / Route::Step);
            boxes.push_back({route.x[k] - c.off * sinf(route.th[k]), route.y[k] + c.off * cosf(route.th[k]), 50});
            extra = int(boxes.size()) - 1;
        }
        static Brain br; br = Brain();
#ifndef SIM_OLD_CORE
        if (c.fixed) br.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
        else br.setMap(none, 1, arena.x0, arena.y0, arena.x1, arena.y1);
#endif
        Sim::Options o; o.route = &route;
        const Sim::Trace r = Sim::run(br, boxes, o);
        float gapMap = 1e9f; int gapId = 0;
        for (size_t b = 0; b < boxes.size(); ++b) if (int(b) != extra && r.boxGap[b] < gapMap) { gapMap = r.boxGap[b]; gapId = int(b) + 1; }
        const float gapExtra = extra >= 0 ? r.boxGap[extra] : -1;
        std::fprintf(stderr, "%-36s %-4s %-13s s=%5.0f t=%5.1fs ne=%d lui=%d khe la=%5.0f khe map=%5.0f (#%d)\n", c.name.c_str(), r.end.c_str(),
                     r.why.c_str(), r.s, r.t, r.avoids, r.reversed, gapExtra, gapMap > 1e8f ? -1.f : gapMap, gapId);
        fprintf(f, "%s{\"group\":\"%s\",\"name\":\"%s\",\"end\":\"%s\",\"why\":\"%s\",\"s\":%.0f,\"t\":%.1f,\"avoids\":%d,\"reversed\":%s,"
                   "\"gapExtra\":%.0f,\"gapMap\":%.0f,\"gapMapId\":%d,\"maxY\":%.0f,\"extra\":",
                idx++ ? "," : "", c.group.c_str(), c.name.c_str(), r.end.c_str(), r.why.c_str(), r.s, r.t, r.avoids, r.reversed ? "true" : "false",
                gapExtra, gapMap > 1e8f ? -1.f : gapMap, gapId, r.maxAbsY);
        if (extra >= 0) { float mx, my; toMap(boxes[extra].cx, boxes[extra].cy, mx, my); fprintf(f, "[%.0f,%.0f]", mx, my); }
        else fprintf(f, "null");
        fprintf(f, ",\"path\":[");
        for (size_t i = 0; i < r.path.size(); ++i) { float mx, my; toMap(r.path[i].x, r.path[i].y, mx, my); fprintf(f, "%s[%.0f,%.0f]", i ? "," : "", mx, my); }
        fprintf(f, "],\"events\":[");
        for (size_t i = 0; i < r.events.size(); ++i) {
            const Sim::Event &e = r.events[i];
            float mx, my; toMap(e.x, e.y, mx, my);
            std::string d;
            for (char ch : e.detail) { if (ch == '"' || ch == '\\') d += '\\'; d += ch; }
            fprintf(f, "%s{\"t\":%.2f,\"x\":%.0f,\"y\":%.0f,\"s\":%.0f,\"n\":\"%s\",\"v\":\"%s\"}", i ? "," : "", e.t, mx, my, e.s, e.name.c_str(), d.c_str());
        }
        fprintf(f, "]}");
    }
    fprintf(f, "]}\n");
    if (f != stdout) fclose(f);
    return 0;
}
