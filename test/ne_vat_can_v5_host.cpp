// Kiem thu V4 (src/ne_vat_can_v5/v5_core.h) tren may tinh. Hinh hoc MO PHONG (test/ne_vat_can_v5_sim.h) trung voi v5_config.h,
// nen build voi -DGEOM_MEASURED=1 (bat tu danh lai; tren xe that GEOM_MEASURED = 0 -> LOG_ONLY toi khi do xong).
// Build: g++ -O2 -std=c++17 -Wall -DGEOM_MEASURED=1 -Isrc/ne_vat_can_v5 -Iinclude -Itest test/ne_vat_can_v5_host.cpp -o v4 && ./v4
// ./v4 -v: in tung su kien. ./v4 log <thu muc>: ghi 3 log mau (giong firmware) de thu nut "Tai log lan chay" cua web.
// NVC2_GAP=<mm> ./v4: thu do nhay khe yeu cau AVOID_GAP_MM.
#include <cstdlib>
#include "ne_vat_can_v5_sim.h"
#include "v5_route.h"
#include "v5_map.h"

using namespace Ne;
static int fails = 0;
static bool verbose = false;
static void check(bool ok, const char *m) { std::printf("  %s %s\n", ok ? "PASS" : "FAIL", m); if (!ok) ++fails; }

// San trong (duong thang): map = san rong, khong hop -> vung ngoai tuyen "da biet"
static void openField(Brain &br, const KnownRect *r = nullptr, int n = 0) { br.setMap(r, n, -400, -700, 2600, 700); }

static void summary(const Sim::Trace &t, const char *extra = "") {
    std::printf("  ket thuc %s %s s=%.0f y=%.1f t=%.1fs | ne %d, khe min %.0f, lech max %.0f, trong/ngoai min %.2f, banh min %.0f CPS, "
                "lenh lui %s, s nhay max %.0f, rect/buoc max %u, tia thang min khi ne %.0f %s\n",
                t.end.c_str(), t.why.c_str(), t.s, t.finalY, t.t, t.avoids, t.minGap > 1e8f ? -1.f : t.minGap, t.maxAbsY, t.minRatio,
                t.minWheel > 1e8f ? -1.f : t.minWheel, t.negWheel || t.reversed ? "CO" : "khong", t.maxSJump, t.maxChecks, t.minStraightOut > 1e8f ? -1.f : t.minStraightOut, extra);
    for (const char *n : {"OBS", "STAY", "SIDE_L", "SIDE_R", "AVOID_PLAN", "DECIDE", "STOP_BEFORE", "REJOIN_AT"})
        if (const Sim::Event *e = t.first(n)) std::printf("     %-11s s=%5.0f %s\n", n, e->s, e->detail.c_str());
}
static bool forward(const Sim::Trace &t) { return !t.negWheel && !t.reversed && !t.has("REVERSE") && !t.has("RETRY_LEFT") && !t.has("RETRY_RIGHT"); }

static Sim::Trace straight(const char *name, const std::vector<Sim::Box> &boxes, Sim::Options o = Sim::Options(),
                           const KnownRect *known = nullptr, int kn = 0, bool map = true, bool autoSteer = true) {
    std::printf("%s\n", name);
    static Brain br;
    br = Brain();
    if (map) openField(br, known, kn);
    br.autoSteer = autoSteer;
    o.verbose = verbose;
    const Sim::Trace t = Sim::run(br, boxes, o);
    summary(t);
    return t;
}

int main(int argc, char **argv) {
    verbose = argc > 1 && !strcmp(argv[1], "-v");
    if (const char *g = getenv("NVC2_GAP")) P.avoidGap = float(atof(g));   // thu do nhay: khe yeu cau
    const Params saved = P;
    // ===================== DUONG THANG (san trong, dich o 1500 mm) =====================
    P.goalAt = 1500; P.turnAt = 20000; P.turnOnObstacle = 0;
    {
        const auto t = straight("[V5] duong trong", {});
        check(t.why == "GOAL" && t.avoids == 0 && !t.has("OBS") && !t.has("DECIDE"), "toi GOAL, khong danh gia / ne");
        check(forward(t), "khong lenh lui");
    }
    {
        const auto t = straight("[V5] hop giua duong x=700", {{700, 0, 50}});
        check(t.why == "GOAL" && t.avoids == 1 && t.rejoined, "ne 1 lan, nhap lai tuyen, toi GOAL");
        check(t.minGap >= 15, "than xe khong cham hop (khe >= 15 mm)");
        check(forward(t) && t.minRatio >= BACK_ARC_INNER - 0.01f, "chay toi, banh trong >= BACK_ARC_INNER x banh ngoai");
        check(fabsf(t.finalY) <= 25, "cuoi duong lech <= 25 mm");
    }
    auto avoidSide = [](const Sim::Trace &t) {
        for (const auto &e : t.events) if (e.name == "AVOID_LEFT") return +1; else if (e.name == "AVOID_RIGHT") return -1;
        return 0;
    };
    for (int s : {+1, -1}) {   // lech 40 mm: o khoang om cua ca J9 va J10 cung thay mat hop -> co the khong phan biet duoc
        char n[64]; snprintf(n, sizeof(n), "[V5] hop lech %s 40 mm", s > 0 ? "TRAI" : "PHAI");
        const auto t = straight(n, {{700, s * 40.f, 50}});
        const Sim::Event *l = t.first("SIDE_L"), *r = t.first("SIDE_R"), *o = t.first("OBS");
        const int side = avoidSide(t);
        check(side != 0 && t.avoids == 1 && forward(t) && t.why == "GOAL" && t.minGap >= 15, "chon 1 cung kha thi, ne 1 lan, khong lui, toi GOAL, khe >= 15 mm");
        if (side == -s) check(true, "chon ben DOI DIEN ngay");
        else std::printf("  GHI CHU: chon cung phia hop (van kha thi). Bang chung khong phan biet duoc: %s | %s | OBS %s\n",
                         l ? l->detail.c_str() : "-", r ? r->detail.c_str() : "-", o ? o->detail.c_str() : "-");
    }
    for (int s : {+1, -1}) {   // lech 100 mm: kenh thang ben kia khong thay hop -> phai chon ben doi dien
        char n[64]; snprintf(n, sizeof(n), "[V5] hop lech %s 100 mm (chan 1 phan)", s > 0 ? "TRAI" : "PHAI");
        const auto t = straight(n, {{700, s * 100.f, 50}});
        check(avoidSide(t) == -s, s > 0 ? "chon PHAI ngay (ben doi dien)" : "chon TRAI ngay (ben doi dien)");
        check(t.avoids == 1 && forward(t) && t.why == "GOAL" && t.minGap >= 15, "ne 1 lan, khong lui / doi phia, toi GOAL, khe >= 15 mm");
    }
    {
        const auto t = straight("[V5] hop ngoai tuyen y=+200 (than xe qua du ho)", {{700, 200, 50}});
        check(t.why == "GOAL" && t.avoids == 0, "bam tuyen, khong ne");
        const auto u = straight("[V5] hop sat tuyen y=-150 (khe than xe 45 mm)", {{700, -150, 50}});
        check(u.why == "GOAL" && u.avoids == 0 && u.minGap >= 25, "bam tuyen qua hop sat ben, khong ne");
    }
    {   // hai ben chat: hop CO TRONG MAP o 2 ben lan ne
        static const KnownRect walls[] = {{550, 150, 900, 260}, {550, -260, 900, -150}};
        std::vector<Sim::Box> b = {{700, 0, 50}, {650, 205, 55}, {800, 205, 55}, {650, -205, 55}, {800, -205, 55}};
        const auto t = straight("[V5] hai ben chat (hop map o y=+-150..260)", b, Sim::Options(), walls, 2);
        check(t.end == "HOLD" && t.why == "NO_ROOM" && t.avoids == 0, "giu xe (khong dung han), ly do NO_ROOM, khong ne");
        check(t.minGap > 0 && forward(t), "dung truoc vat, khong cham, khong lui");
        // hai ben chat do vat LA (khong co trong map)
        std::vector<Sim::Box> b2 = {{700, 0, 50}, {640, 190, 50}, {640, -190, 50}};
        const auto u = straight("[V5] hai ben chat (vat la 2 ben)", b2);
        check(u.end == "HOLD" && (u.why == "NO_ROOM" || u.why == "NO_SIDE_DATA") && u.minGap > 0 && forward(u), "giu xe truoc vat co ly do, khong cham");
    }
    {   // thieu / cu / loi du lieu ToF
        Sim::Options o; o.deadMask = 1 | 8;
        const auto t = straight("[V5] J8 + J11 tat, hop giua", {{700, 0, 50}}, o);
        check(t.end == "HOLD" && t.why == "NO_SIDE_DATA" && t.minGap > 0 && forward(t), "giu xe NO_SIDE_DATA, khong cham");
        Sim::Options e; e.errMask = 1 | 8;
        const auto u = straight("[V5] J8 + J11 loi do (ma 7), hop giua", {{700, 0, 50}}, e);
        check(u.end == "HOLD" && u.why == "NO_SIDE_DATA" && u.minGap > 0, "giu xe NO_SIDE_DATA (kenh loi = chua biet)");
        Sim::Options s; s.staleMask = 8; s.staleAfterMs = 500;
        const auto v = straight("[V5] J11 ngung gui mau, hop giua", {{700, 0, 50}}, s);
        const Sim::Event *sr = v.first("SIDE_R");
        check(sr && sr->detail.find("DIAG_STALE") == 0, "SIDE_R bi loai: DIAG_STALE");
        check(v.has("AVOID_LEFT") && !v.has("AVOID_RIGHT") && v.why == "GOAL" && v.minGap >= 15, "ne TRAI (ben con du lieu), toi GOAL");
        const auto w = straight("[V5] khong co map (vung ngoai tuyen chua biet)", {{700, 0, 50}}, Sim::Options(), nullptr, 0, false);
        check(w.end == "HOLD" && w.why == "NO_SIDE_DATA" && w.minGap > 0, "giu xe NO_SIDE_DATA (NO_MAP)");
        const Sim::Event *nm = w.first("SIDE_L");
        check(nm && nm->detail.find("NO_MAP") == 0, "SIDE_L ghi NO_MAP");
    }
    {   // che do quan sat
        const auto t = straight("[V5] LOG_ONLY (hinh hoc chua do): hop giua", {{700, 0, 50}}, Sim::Options(), nullptr, 0, true, false);
        const Sim::Event *pl = t.first("AVOID_PLAN");
        check(pl && pl->detail.find("LOG_ONLY") != std::string::npos && t.has("SIDE_L") && t.has("SIDE_R"), "ghi SIDE_L / SIDE_R / AVOID_PLAN ... LOG_ONLY");
        check(t.end == "HOLD" && t.why == "LOG_ONLY" && t.avoids == 0 && t.minGap > 0 && forward(t), "khong danh lai, giu xe truoc vat (LOG_ONLY)");
        const Sim::Event *sb = t.first("STOP_BEFORE");
        check(sb && sb->detail.find("v=") != std::string::npos && t.first("OBS")->detail.find("v=") != std::string::npos, "ghi toc do luc danh gia (OBS) va luc dung (STOP_BEFORE)");
        Sim::Options o; o.push = true;
        const auto u = straight("[V5] day tay (observe): hop lech trai 100 mm", {{700, 100, 50}}, o);
        const Sim::Event *pp = u.first("AVOID_PLAN");
        check(pp && pp->detail[0] == 'R' && pp->detail.find("PUSH") != std::string::npos && u.avoids == 0 && u.why == "GOAL",
              "day tay: ghi du dinh ne PHAI (PUSH), khong dung, ghi toi GOAL");
    }
    {   // 2 luot lien tiep cung 1 Brain: luot 2 khong giu trang thai cua luot 1
        Brain br; openField(br);
        Sim::Options o;
        const auto a = Sim::run(br, {{700, 0, 50}}, o);
        const auto b = Sim::run(br, {{900, -40, 50}}, o);
        Brain fresh; openField(fresh);
        const auto c = Sim::run(fresh, {{900, -40, 50}}, o);
        std::printf("[V5] 2 luot lien tiep: luot 1 %s, luot 2 %s s=%.1f (%zu su kien) / chay rieng %s s=%.1f (%zu su kien)\n", a.why.c_str(),
                    b.why.c_str(), b.s, b.events.size(), c.why.c_str(), c.s, c.events.size());
        bool same = b.events.size() == c.events.size() && b.why == c.why && fabsf(b.s - c.s) < 0.01f;
        for (size_t i = 0; same && i < b.events.size(); ++i) same = b.events[i].name == c.events[i].name && b.events[i].detail == c.events[i].detail;
        check(same, "luot 2 giong het chay rieng (khong dung log / trang thai luot 1)");
    }

    // ===================== DI THANG 100 CM (env ne_vat_can_v5_thang): ne -> ve duong -> re phai -> FINAL_MM =====================
    {
        const Params keep = P;
        P = saved; P.goalAt = 0; P.turnAt = TURN_AT_MM; P.turnOnObstacle = 0;
        struct T { const char *name; std::vector<Sim::Box> b; int side; };   // side: +1 ne trai, -1 ne phai, 0 khong ne, 2 ne ben nao cung duoc
        for (const T &c : {T{"[V4 thang 100 cm] duong trong", {}, 0}, T{"[V4 thang 100 cm] hop giua x=600", {{600, 0, 50}}, 2},
                           T{"[V4 thang 100 cm] hop lech trai 100 mm x=600", {{600, 100, 50}}, -1},
                           T{"[V4 thang 100 cm] hop lech phai 100 mm x=600", {{600, -100, 50}}, +1},
                           T{"[V4 thang 100 cm] hop ben canh y=+200", {{600, 200, 50}}, 0}}) {
            std::printf("%s\n", c.name);
            static Brain br; br = Brain();
            br.setMap(nullptr, 0, -TEST_FIELD_BACK_MM, -TEST_FIELD_RIGHT_MM, TEST_FIELD_AHEAD_MM, TEST_FIELD_LEFT_MM);
            Sim::Options o; o.verbose = verbose;
            const auto t = Sim::run(br, c.b, o);
            summary(t);
            const int side = avoidSide(t);
            check(t.why == "FINISHED" && fabsf(t.finalH + TURN_RIGHT_DEG) <= 5, "di 100 cm -> re phai 90 do -> FINAL_MM -> dung (FINISHED)");
            check(c.side == 2 ? side != 0 : side == c.side, c.side == 0 ? "khong ne" : c.side == 2 ? "ne 1 ben" : "ne ben doi dien voi hop");
            if (!c.b.empty()) check(t.minGap >= 15 && forward(t), "khong cham hop (khe >= 15 mm), khong lui");
        }
        P = keep;
    }

    // ===================== LO TRINH 73 DIEM + MAP THAT =====================
    static Route route;
    check(route.build(ROUTE_POINTS, ROUTE_POINT_COUNT, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad), "dung lo trinh 73 diem");
    P = saved;
    P.goalAt = route.length() - 10; P.turnAt = 20000; P.turnOnObstacle = 0; P.hugWidth = ROUTE_HUG_WIDTH_MM;
    static KnownRect known[KnownMax]; KnownRect arena;
    const int kn = buildKnownMap(known, arena, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad);
    std::vector<Sim::Box> mapBoxes;
    for (int k = 0; k < kn - 1; ++k) mapBoxes.push_back({0.5f * (known[k].x0 + known[k].x1), 0.5f * (known[k].y0 + known[k].y1), 0.5f * (known[k].x1 - known[k].x0)});
    std::printf("lo trinh: %d diem, dai %.0f mm, map %d vat (%zu hop + vung cam)\n", route.n, route.length(), kn, mapBoxes.size());
    auto onRoute = [&](float s, float off) {
        const int k = int(s / Route::Step);
        return Sim::Box{route.x[k] - off * sinf(route.th[k]), route.y[k] + off * cosf(route.th[k]), 50};
    };
    auto runRoute = [&](const char *name, std::vector<Sim::Box> boxes, bool withMap, Sim::Options o = Sim::Options()) {
        std::printf("%s\n", name);
        static Brain br; br = Brain();
        if (withMap) br.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
        o.route = &route; o.verbose = verbose;
        const auto t = Sim::run(br, boxes, o);
        summary(t);
        return t;
    };
    {
        const auto t = runRoute("[V4 lo trinh] map that, khong vat la", mapBoxes, true);
        int worst = 0; for (size_t b = 1; b < t.boxGap.size(); ++b) if (t.boxGap[b] < t.boxGap[worst]) worst = int(b);
        std::printf("  khe nho nhat voi hop map: %.0f mm (hop thu %d trong danh sach map_config: %s)\n", t.boxGap[worst], worst < 13 ? worst + 1 : worst + 1,
                    worst < 13 ? "co dinh" : "vi tri ngau nhien");
        check(t.why == "GOAL" && t.avoids == 0 && !t.has("DECIDE") && fabsf(t.finalY) <= 25, "toi GOAL, khong ne hop trong map");
        check(t.minGap >= 0 && forward(t), "khong cham hop map, khong lui");
    }
    int goals = 0, stops = 0, total = 0, bad = 0;
    std::string goalList;
    const bool v0 = verbose; verbose = false;
    for (float s = 100; s <= 2350; s += 50)
        for (float off : {0.f, 40.f, -40.f}) {
            std::vector<Sim::Box> b = mapBoxes; b.push_back(onRoute(s, off));
            char n[80]; snprintf(n, sizeof(n), "[V4 lo trinh] map that + hop la s=%.0f lech %+.0f", s, off);
            const auto t = runRoute(n, b, true);
            ++total;
            const bool goal = t.why == "GOAL", stopOk = t.end == "HOLD" && (t.why == "NO_ROOM" || t.why == "NO_SIDE_DATA" || t.why == "TOO_CLOSE");
            goals += goal; stops += stopOk;
            // V5: vat o 350 mm cuoi tuyen (s >= 2000): khong kip quay ve tuyen truoc vach, ve dich lech <= 130 mm (hanh lang rong 200 mm) la dat; V4 cu o ca nay DUNG xe (NO_ROOM)
            const float finalTol = s >= 2000 ? 130.0f : 25.0f;
            const bool ok = (goal || stopOk) && t.minGap >= 0 && forward(t) && (!goal || (fabsf(t.finalY) <= finalTol && (t.avoids == 0 || t.rejoined || s >= 2000) && t.maxSJump < 40));
            if (!ok) { ++bad; std::printf("  FAIL ca nay: %s %s khe %.0f\n", t.end.c_str(), t.why.c_str(), t.minGap); }
            if (goal) { char g[32]; snprintf(g, sizeof(g), " %.0f/%+.0f", s, off); goalList += g; }
        }
    verbose = v0;
    std::printf("[V4 lo trinh] ne xong toi GOAL o (s/lech): %s\n", goalList.c_str());
    std::printf("[V4 lo trinh] map that + hop la: %d ca -> GOAL %d, dung co ly do %d, sai %d\n", total, goals, stops, bad);
    check(bad == 0, "moi ca: toi GOAL (ne, nhap lai dung doan) hoac dung truoc vat voi NO_ROOM / NO_SIDE_DATA / TOO_CLOSE; khong cham, khong lui");
    if (!goals) std::printf("  GHI CHU: map that (17 hop + vung cam + bien san): tuyen 73 diem di trong hanh lang hep, khong vi tri nao du cho vong qua hop la -> V4 dung co ly do\n");
    {   // lo trinh, chi bien san (khong hop): nhu test ban cu
        int ok = 0, n = 0, safe = 0, avoided = 0;
        for (float s : {600.f, 1250.f, 1700.f})
            for (float off : {0.f, 40.f, -40.f}) {
                static const KnownRect none[1] = {{-9999, -9999, -9998, -9998}};
                std::printf("[V4 lo trinh] chi bien san + hop la s=%.0f lech %+.0f\n", s, off);
                static Brain br; br = Brain(); br.setMap(none, 1, arena.x0, arena.y0, arena.x1, arena.y1);
                Sim::Options o; o.route = &route; o.verbose = verbose;
                const auto t = Sim::run(br, {onRoute(s, off)}, o);
                summary(t);
                avoided += t.avoids >= 1;
                ++n; ok += t.why == "GOAL" && t.avoids >= 1 && t.rejoined && t.minGap >= 10 && forward(t) && t.maxSJump < 40 && fabsf(t.finalY) <= 25;
                safe += (t.why == "GOAL" && t.minGap >= 10) || (t.end == "HOLD" && t.minGap > 0 && (t.why == "NO_ROOM" || t.why == "NO_SIDE_DATA" || t.why == "TOO_CLOSE"));
                safe -= !forward(t);
            }
        std::printf("[V4 lo trinh] chi bien san: %d / %d ca ne xong, nhap lai dung doan, toi GOAL; %d ca dung truoc vat (khong du can cu cung)\n", ok, n, n - avoided);
        check(safe == n, "lo trinh chi bien san: moi ca toi GOAL (khe >= 10) hoac dung truoc vat co ly do; khong cham, khong lui");
        check(ok == avoided && ok > 0, "moi ca DA OM CUA (co cung kha thi): nhap lai dung doan (s khong nhay > 40 mm), toi GOAL lech <= 25 mm, khe >= 10");
    }
    if (argc > 2 && !strcmp(argv[1], "log")) {   // log mau (giong firmware) de thu nut "Tai log lan chay" cua web
        struct L { const char *file; bool map, autoSteer; float s, off; };
        static const KnownRect none[1] = {{-9999, -9999, -9998, -9998}};
        for (const L &l : {L{"v4_ne_goal.txt", false, true, 1250, 0}, L{"v4_log_only.txt", false, false, 1250, 0},
                           L{"v4_map_that_dung.txt", true, true, 1300, 40}}) {
            static Brain br; br = Brain();
            if (l.map) br.setMap(known, kn, arena.x0, arena.y0, arena.x1, arena.y1);
            else br.setMap(none, 1, arena.x0, arena.y0, arena.x1, arena.y1);
            br.autoSteer = l.autoSteer;
            Sim::Options o; o.route = &route; o.makeLog = true;
            std::vector<Sim::Box> b = l.map ? mapBoxes : std::vector<Sim::Box>{};
            b.push_back(onRoute(l.s, l.off));
            const auto t = Sim::run(br, b, o);
            const std::string path = std::string(argv[2]) + "/" + l.file;
            FILE *f = fopen(path.c_str(), "w");
            fprintf(f, "#ID,NE_VAT_CAN_V4,2,UT1,38400,800,READY,ne_vat_can_v4.cpp,ne_vat_can_v4,ENC|IMU|TOF4|MOTOR|AVOID\n");
            for (int k = 0; k < 3; ++k) fprintf(f, "#RC,%d,READY,300,-65,900,0,0,0,0,0,0,0,-1,-1,-1,-1,0,0,READY\n", 400 + k * 200);
            const unsigned end = 1000 + unsigned(t.t * 1000) + 10;
            for (size_t k = 0; k < t.log.size(); ++k) {
                fprintf(f, "%s\n", t.log[k].c_str());
                if (k == 0) fprintf(f, "#EVT,1000,V4_MODE,%s\n", l.autoSteer ? "AUTO_STEER" : "LOG_ONLY");
                if (!strncmp(t.log[k].c_str(), "#EVT", 4) && (strstr(t.log[k].c_str(), ",STOP,") || strstr(t.log[k].c_str(), ",DONE,")))
                    fprintf(f, "#EVT,%u,STEP_US,max=0 over10ms=0 checks=%u\n", end, t.maxChecks);   // firmware: ngay sau DONE / STOP
            }
            for (int k = 1; k <= 3; ++k) fprintf(f, "#RC,%u,%s,0,0,900,0,0,0,0,0,0,0,-1,-1,-1,-1,0,0,%s\n", end + k * 200, t.end == "DONE" ? "DONE" : "STOP", t.why.c_str());
            fclose(f);
            std::printf("log mau %s: %zu dong (%s %s)\n", path.c_str(), t.log.size(), t.end.c_str(), t.why.c_str());
        }
    }
    P = saved;
    std::printf(fails ? "ne_vat_can_v5: %d FAIL\n" : "ne_vat_can_v5: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
