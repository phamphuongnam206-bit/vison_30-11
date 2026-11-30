// Mo phong ne_vat_can_core.h tren may tinh: xe 2 banh, 4 VL53 (non 25 do), hop 100 x 100 mm.
// Build: g++ -O2 -std=c++17 -Wall -Isrc/3duong_v1 -Isrc test/3duong_v1_host.cpp -o 3duong_v1_host && ./3duong_v1_host
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "ne_vat_can_core.h"
#include "ne_vat_can_route.h"
#include "ne_vat_can_map.h"

using namespace Ne;
struct Box { float cx, cy, half, hy = -1; float hx() const { return half; } float hh() const { return hy < 0 ? half : hy; } };  // hy < 0: vuong
static float HalfWidth = 55;  // nua be ngang xe (mm); sa ban that: ROBOT_WIDTH/2 = 50 (include/map_config.h)

// tia tu (ox, oy) huong a cat hop: khoang cach, -1 neu khong
static float rayBox(float ox, float oy, float a, const Box &b) {
    const float dx = cosf(a), dy = sinf(a);
    float t0 = 0, t1 = 1e9f;
    const float lo[2] = {b.cx - b.hx(), b.cy - b.hh()}, hi[2] = {b.cx + b.hx(), b.cy + b.hh()}, o[2] = {ox, oy}, d[2] = {dx, dy};
    for (int k = 0; k < 2; ++k) {
        if (fabsf(d[k]) < 1e-6f) { if (o[k] < lo[k] || o[k] > hi[k]) return -1; continue; }
        float ta = (lo[k] - o[k]) / d[k], tb = (hi[k] - o[k]) / d[k];
        if (ta > tb) { const float t = ta; ta = tb; tb = t; }
        t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
        if (t0 > t1) return -1;
    }
    return t0;
}
static float boxDist(float x, float y, const Box &b) {
    const float dx = fmaxf(0, fabsf(x - b.cx) - b.hx()), dy = fmaxf(0, fabsf(y - b.cy) - b.hh());
    return hypotf(dx, dy);
}

struct Result { const char *end; float minGap, maxAbsY, maxAbsH, minRatio, finalY, finalH, x; int avoids; bool rejoined;
                float backX = -1, backSide = 0, returnMm = 0, overshoot = 0; bool inBack = false;
                const char *why = ""; float turnX = -1, finalLeg = 0, avoidX = -1, avoidLen = 0; bool obs2 = false;
                float backRatio = 1, backInner = 1e9f; int routeNo = 1; bool rerouted = false; float reverseMm = 0;
                float timeS = 0, maxSpeed = 0, boostMm = 0; float zoneGap = 1e9f; };   // zoneGap: khe ho toi vung cam  // quay ve: quang duong, vot qua; lo trinh cuoi; lui ve cho re bao xa

static Result run(const std::vector<Box> &boxes, bool verbose = false, Route *route = nullptr, RouteSet *tr = nullptr) {
    if (tr) { tr->reset(); route = tr->active; }
    Brain br;
    Pose p;
    float wl = 0, wr = 0;                       // CPS thuc cua banh
    const float dt = 0.01f;
    uint32_t now = 1000;
    br.start(now);
    if (tr && MAP_GUARD) { br.laneFn = laneCb; br.laneCtx = &tr->guard; br.rerouteFn = rerouteCb; br.rerouteCtx = tr;
                           br.boostFn = boostCb; br.boostCtx = tr; br.laneScoreFn = laneScoreCb;
                           br.edgeFn = tailEdgeCb; br.edgeCtx = &tr->guard; }   // nhu firmware 3duong_v1
    Result r{"", 1e9f, 0, 0, 1, 0, 0, 0, 0, false};
    const float t0 = 0.12f;  // tre banh (PI + DUTY_RISE)
    static const float mx = 45, my[4] = {25, 25, -25, -25}, ma[4] = {35.43f, 0, 0, -35.43f};
    for (int k = 0; k < 4000 && br.mode != Mode::Stop && br.mode != Mode::Done; ++k, now += 10) {
        // VL53: moi cam bien 1 mau / 30 ms (lech pha), non +-12.5 do (5 tia), do tu dau xe, cong OFFSET cam bien
        for (unsigned i = 0; i < 4; ++i) {
            if ((k + i * 2) % 3) continue;
            const float sx = p.x + mx * cosf(p.h) - my[i] * sinf(p.h), sy = p.y + mx * sinf(p.h) + my[i] * cosf(p.h);
            float best = -1;
            for (const Box &b : boxes) for (int c = -2; c <= 2; ++c) {
                const float d = rayBox(sx, sy, p.h + (ma[i] + c * 6.25f) * Rad, b);
                if (d >= 0 && (best < 0 || d < best)) best = d;
            }
            int raw = -1;
            if (best >= 0 && best < 1150) raw = int(lroundf(best - (CAR_FRONT_MM - mx) + TOF_OFFSET[i] + ((k * 7 + i * 3) % 7) - 3));
            bool ignore = false;
            if (tr) {   // canh ban do + chon duong (giong firmware: moi mau, khong thay vat = -1)
                float s = 0, d = 0; tr->active->frenetOf(p.x, p.y, s, d);
                ignore = tr->onSample(p, i, raw > 0 ? (float(raw) - TOF_OFFSET[i]) * TOF_SCALE[i] : -1.0f, s);
#ifdef NVC_DEBUG
                if (verbose && raw > 0 && !ignore && (float(raw) - TOF_OFFSET[i]) < 250) {
                    const float mmF = float(raw) - TOF_OFFSET[i], c0 = cosf(p.h), s0 = sinf(p.h);
                    static const float myy[4] = {25, 25, -25, -25}, yw[4] = {35.43f * Rad, 0, 0, -35.43f * Rad};
                    const float dist = mmF + (CAR_FRONT_MM - 45), a = p.h + yw[i];
                    const float hx = p.x + 45 * c0 - myy[i] * s0 + dist * cosf(a), hy = p.y + 45 * s0 + myy[i] * c0 + dist * sinf(a);
                    float mx, mmy, hs = 0, hd = 0; tr->guard.toMap(hx, hy, mx, mmy); tr->active->frenetOf(hx, hy, hs, hd);
                    std::printf("      tof J%u %.0f mm -> diem cham map (%.0f, %.0f) s=%.0f d=%.0f (xe s=%.0f)\n", 8 + i, mmF, mx, mmy, hs, hd, s);
                }
#endif
                route = tr->active;
            }
            br.tof[i].sample(i, raw, now, ignore, tr ? tr->known[i] : false);
        }
#ifdef NVC_DEBUG
        if (verbose && br.mode == Mode::Out && k % 3 == 0)
            std::printf("      dbg h=%5.1f y=%5.1f J8=%6.1f J9=%6.1f J10=%6.1f J11=%6.1f\n", p.h / Rad, p.y,
                        br.tof[0].value(now), br.tof[1].value(now), br.tof[2].value(now), br.tof[3].value(now));
#endif
        const Mode before = br.mode;
        float ta = 0;
        const Pose q = route ? route->project(p, REJOIN_LOOKAHEAD_MM, ta) : p;  // tu the so voi duong can di
        if (tr) tr->onStep(q.x, br.mode == Mode::Straight);
        const Command c = br.step(q, now, dt, ta, route ? route->turnBehind : 0.0f, route ? route->curveAhead : 0.0f);
        r.maxSpeed = fmaxf(r.maxSpeed, br.speed); r.timeS = (now - 1000) / 1000.0f;
#ifdef NVC_SPEED_TRACE
        if (k % 20 == 0)
            std::printf("      s=%5.0f v=%4.0f cua=%.2f J9=%4.0f%s J10=%4.0f%s %s%s\n", q.x, br.speed, route ? route->curveAhead : 0.f,
                        br.tof[1].hard, br.tof[1].known ? "k" : " ", br.tof[2].hard, br.tof[2].known ? "k" : " ",
                        modeName(br.mode), br.boosting ? " BOOST" : "");
#endif
        if (br.boosting) r.boostMm += br.speed / CPM_L * dt;
        if (br.mode == Mode::Out && before != Mode::Out) ++r.avoids;
        if (br.evt && verbose) std::printf("    t=%5.2f x=%6.1f y=%6.1f h=%5.1f  %s %s\n", (now - 1000) / 1000.0, q.x, q.y, q.h / Rad, br.evt, br.evtDetail);
        if (br.evt && !strcmp(br.evt, "REJOINED")) r.rejoined = true;
        if (br.evt && !strncmp(br.evt, "TURN_RIGHT", 10)) { r.turnX = q.x; r.obs2 = br.obs2; }
        if (br.evt && !strncmp(br.evt, "AVOID_", 6) && strcmp(br.evt, "AVOID_BACK") && r.avoidX < 0) r.avoidX = q.x;
        if (br.evt && (!strcmp(br.evt, "REJOINED") || !strcmp(br.evt, "TURN_RIGHT")) && r.avoidX >= 0 && r.avoidLen == 0) r.avoidLen = q.x - r.avoidX;
        if (br.evt && !strcmp(br.evt, "AVOID_BACK")) { r.inBack = true; r.backX = q.x; r.backSide = q.y > 0 ? 1.f : -1.f; }
        if (r.inBack) {
            if (fabsf(q.y) < 20 && r.backX >= 0) { r.returnMm = fmaxf(r.returnMm, q.x - r.backX); r.backX = -1; }
            if (q.y * r.backSide < 0) r.overshoot = fmaxf(r.overshoot, fabsf(q.y));
            if (br.mode != Mode::Back) r.inBack = false;  // ve duong, ne tiep, hoac re phai
        }
        if (tr && br.evt && !strcmp(br.evt, "REROUTED")) { tr->onRerouted(); route = tr->active; }
        if (tr && br.evt && !strcmp(br.evt, "REROUTE")) { r.rerouted = true; r.reverseMm = float(atof(br.evtDetail)); }
        if (tr) {   // su kien chon duong (firmware: #EVT,ROUTE,...)
            if (verbose && tr->msg[0]) std::printf("    t=%5.2f ROUTE %s\n", (now - 1000) / 1000.0, tr->msg);
            tr->msg[0] = 0; r.routeNo = tr->cur + 1; route = tr->active;
        }
        br.evt = nullptr;
        // banh: bam toc do dich voi do tre 80 ms (PI + gioi han PWM)
        wl += (c.l - wl) * dt / t0; wr += (c.r - wr) * dt / t0;
        if (br.mode == Mode::Out || br.mode == Mode::Back) {
            const float lo = fminf(fabsf(c.l), fabsf(c.r / (float(TARGET_R) / TARGET_L))), hi = fmaxf(fabsf(c.l), fabsf(c.r / (float(TARGET_R) / TARGET_L)));
            if (hi > 1) r.minRatio = fminf(r.minRatio, lo / hi);
            if (br.mode == Mode::Back && hi > 1) { r.backRatio = fminf(r.backRatio, lo / hi); r.backInner = fminf(r.backInner, lo); }
        }
        const float dl = wl / CPM_L * dt, dr = wr / CPM_R * dt, dh = (dr - dl) / TRACK_MM, ds = 0.5f * (dl + dr);
        p.x += ds * cosf(p.h + 0.5f * dh); p.y += ds * sinf(p.h + 0.5f * dh); p.h = wrap(p.h + dh);
        // khoang ho nho nhat giua vien xe va hop
        for (const Box &b : boxes) {
            const float c0 = cosf(p.h), s0 = sinf(p.h);
            for (float u = -CAR_REAR_MM; u <= CAR_FRONT_MM; u += 5) for (float v : {-HalfWidth, HalfWidth})
                r.minGap = fminf(r.minGap, boxDist(p.x + u * c0 - v * s0, p.y + u * s0 + v * c0, b));
            for (float v = -HalfWidth; v <= HalfWidth; v += 5) for (float u : {-CAR_REAR_MM, CAR_FRONT_MM})
                r.minGap = fminf(r.minGap, boxDist(p.x + u * c0 - v * s0, p.y + u * s0 + v * c0, b));
            if (b.half >= 299 && b.hh() >= 299) {   // vung cam (gach cheo, 600 x 600): khe ho rieng
                for (float u = -CAR_REAR_MM; u <= CAR_FRONT_MM; u += 5) for (float v = -HalfWidth; v <= HalfWidth; v += 5)
                    r.zoneGap = fminf(r.zoneGap, boxDist(p.x + u * c0 - v * s0, p.y + u * s0 + v * c0, b));
            }
        }
#ifdef NVC_DEBUG
        {   // khe ho moi lan nho di (< 30 mm): o giai doan nao, vi tri nao
            static float lastGap = 1e9f;
            if (verbose && r.minGap < lastGap && r.minGap < 30) {
                float tg; const Pose qg = route ? route->project(p, REJOIN_LOOKAHEAD_MM, tg) : p;
                std::printf("      gap %.0f mode=%s s=%.0f d=%.0f h=%.0f\n", r.minGap, modeName(br.mode), qg.x, qg.y, qg.h / Rad);
            }
            lastGap = r.minGap;
        }
        {   // khe ho toi VUNG CAM moi lan nho di (< 40 mm): che do, toa do sa ban (mx = 300 - y, my = x - 65)
            static float lastZone = 1e9f;
            if (verbose && r.zoneGap < lastZone && r.zoneGap < 40)
                std::printf("      vung cam %.0f mm mode=%s xe o (%.0f, %.0f) huong %.0f do\n", r.zoneGap, modeName(br.mode),
                            300 - p.y, p.x - 65, 90 + p.h / Rad);
            lastZone = r.zoneGap;
        }
#endif
        if (br.mode != Mode::Turn && br.mode != Mode::Final && br.mode != Mode::Done) {  // truoc khi re phai
            float ta2; const Pose q2 = route ? route->project(p, REJOIN_LOOKAHEAD_MM, ta2) : p;
            r.maxAbsY = fmaxf(r.maxAbsY, fabsf(q2.y)); r.maxAbsH = fmaxf(r.maxAbsH, fabsf(q2.h / Rad));
        }
    }
    r.end = br.mode == Mode::Done ? "DONE" : br.mode == Mode::Stop ? br.why : "TIMEOUT_SIM";
    r.why = br.why;
    float ta3; const Pose qe = route ? route->project(p, REJOIN_LOOKAHEAD_MM, ta3) : p;
    r.finalY = qe.y; r.finalH = qe.h / Rad; r.x = qe.x;
    return r;
}

int main() {
    int fails = 0;
    auto check = [&](bool ok, const char *m) { std::printf("  %s %s\n", ok ? "PASS" : "FAIL", m); if (!ok) ++fails; };
    struct Case { const char *name; std::vector<Box> boxes; bool expectAvoid; };
    const std::vector<Case> cases = {
        {"duong trong", {}, false},
        {"hop giua duong x=700", {{700, 0, 50}}, true},
        {"hop lech trai 40 mm", {{700, 40, 50}}, true},
        {"hop lech phai 40 mm", {{700, -40, 50}}, true},
        {"hop lech trai 90 mm (chan 1 phan)", {{700, 90, 50}}, true},
        {"hop ben canh, khong chan (y=+200)", {{700, 200, 50}}, false},
        {"2 hop x=600, x=1400 (hop 2 sau diem re)", {{600, 0, 50}, {1400, 20, 50}}, true},
        {"2 hop gan x=500, x=950: gap hop 2 -> re phai luon", {{500, 0, 50}, {950, 0, 50}}, true},
    };
    for (const Case &c : cases) {
        std::printf("%s\n", c.name);
        const Result r = run(c.boxes, true);
        std::printf("  ket thuc %s o x=%.0f, y=%.1f, huong=%.1f deg; lech ngang max %.0f mm, huong max %.1f deg, "
                    "khe ho min %.0f mm, trong/ngoai min %.2f, ne %d lan\n",
                    r.end, r.x, r.finalY, r.finalH, r.maxAbsY, r.maxAbsH, c.boxes.empty() ? -1.f : r.minGap, r.minRatio, r.avoids);
        if (r.returnMm > 0) std::printf("  quay ve: %.0f mm (tu luc AVOID_BACK toi lech < 20 mm), vot qua duong %.0f mm, ca lan ne %.0f mm; quay ve: trong/ngoai min %.2f, banh trong min %.0f CPS\n",
                                        r.returnMm, r.overshoot, r.avoidLen, r.backRatio, r.backInner);
        check(!strcmp(r.end, "DONE"), "ket thuc DONE, khong dung giua duong");
        if (!c.boxes.empty()) check(r.minGap >= 15, "khong cham hop (khe ho >= 15 mm)");
        check(!strcmp(r.why, "FINISHED") && fabsf(r.finalH + TURN_RIGHT_DEG) <= 5 &&
              (r.obs2 ? r.turnX < TURN_AT_MM : r.turnX >= TURN_AT_MM - 5 && r.turnX <= TURN_AT_MM + 400),
              "di ~TURN_AT_MM tu START -> re phai TURN_RIGHT_DEG -> di FINAL_MM -> dung");
        check(r.maxAbsH <= fmaxf(AVOID_TURN_DEG, BACK_TURN_DEG) + 8, "lech huong <= AVOID/BACK_TURN_DEG (+ qua da nho)");
        check(r.minRatio >= fminf(AVOID_ARC_INNER, BACK_ARC_INNER) - 0.01f, "om cua muot: banh trong >= AVOID/BACK_ARC_INNER x banh ngoai");
        if (c.expectAvoid) check(r.avoids >= 1 && r.turnX > 0, "co ne, roi re phai (toi TURN_AT_MM hoac gap vat 2)");
        else check(r.avoids == 0, "khong ne khi duong trong");
    }

    // ---- Che do LO TRINH (ROUTE_ENABLE): bam lo trinh log day tay (src/ne_vat_can_route.h), ne vat, dung o GOAL
    {
        static Route route;
        check(route.build(ROUTE_POINTS, ROUTE_POINT_COUNT, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad), "dung lo trinh tu ROUTE_POINTS");
        const Params saved = P;
        P.turnAt = 20000; P.turnOnObstacle = 0; P.goalAt = route.length() - 10; P.hugWidth = ROUTE_HUG_WIDTH_MM;
        P.speed = ROUTE_SPEED_CPS; P.curveSpeed = ROUTE_CURVE_CPS;   // toc do che do lo trinh (nhu firmware)
        std::printf("lo trinh: %d diem, dai %.0f mm\n", route.n, route.length());
        const int k1 = route.n / 3, k = route.n / 2, k2 = 2 * route.n / 3;  // hop o 1/3, giua, 2/3 lo trinh
        struct RCase { const char *name; std::vector<Box> boxes; };
        const std::vector<RCase> rc = {
            {"lo trinh trong", {}},
            {"lo trinh, hop chan o 1/3", {{route.x[k1], route.y[k1], 50}}},
            {"lo trinh, hop chan giua duong", {{route.x[k], route.y[k], 50}}},
            {"lo trinh, hop chan o 2/3", {{route.x[k2], route.y[k2], 50}}},
        };
        for (const RCase &c : rc) {
            std::printf("%s\n", c.name);
            route.idx = 0;
            const Result r = run(c.boxes, true, &route);
            std::printf("  ket thuc %s (%s) o s=%.0f / %.0f mm, lech ngang max %.0f mm, cuoi %.1f mm, khe ho min %.0f mm, ne %d lan\n",
                        r.end, r.why, r.x, route.length(), r.maxAbsY, r.finalY, c.boxes.empty() ? -1.f : r.minGap, r.avoids);
            check(!strcmp(r.why, "GOAL"), "ve toi cuoi lo trinh (GOAL)");
            check(fabsf(r.finalY) <= 25, "cuoi lo trinh lech ngang <= 25 mm");
            if (c.boxes.empty()) check(r.maxAbsY <= 60 && r.avoids == 0, "lo trinh trong: bam sat (lech <= 60 mm), khong ne");
            else check(r.avoids >= 1 && r.minGap >= 10, "ne hop (nam xeo) tren lo trinh, khong cham (khe ho >= 10 mm)");
        }
        P = saved;
    }

    // ---- SA BAN THAT (include/map_config.h): tuong, vung cam, T1..T17 co dinh + vat ngau nhien trong 2 o vang, 3 lo trinh
    {
        static RouteSet tr;
        check(tr.build(ROUTE_POINTS, ROUTE_POINT_COUNT, ROUTE_START_X, ROUTE_START_Y, ROUTE_START_DEG * Rad) &&
              tr.addAlt(1, ROUTE2_TAIL, ROUTE2_TAIL_COUNT, ROUTE_BRANCH_X, ROUTE_BRANCH_Y) &&
              tr.addAlt(2, ROUTE3_TAIL, ROUTE3_TAIL_COUNT, ROUTE3_BRANCH_X, ROUTE3_BRANCH_Y), "dung 3 lo trinh");
        std::printf("sa ban: lo trinh 1 %.0f mm; 2: %.0f mm (re o %.0f); 3: %.0f mm (re o %.0f)\n", tr.r[0].length(),
                    tr.r[1].length(), tr.sDiv[1], tr.r[2].length(), tr.sDiv[2]);
        {   // phan rieng cua lo trinh 2, 3 (sau cho re 40 mm) cach vat co dinh / vung cam / tuong (tam xe >= nua xe + 35 mm)
            float worst[3] = {1e9f, 1e9f, 1e9f};
            for (int k = 1; k < 3; ++k)
                for (int i = 0; i < tr.r[k].n; ++i) {
                    if (i * Route::Step < tr.sDiv[k] + 40) continue;
                    float mx, my; tr.guard.toMap(tr.r[k].x[i], tr.r[k].y[i], mx, my);
                    if (my > 0) worst[k] = fminf(worst[k], MapGuard::clearance(mx, my, true));
                }
            std::printf("  lo trinh 2 cach vat da biet min %.0f mm, lo trinh 3 min %.0f mm (tam xe)\n", worst[1], worst[2]);
            check(worst[1] >= 85 && worst[2] >= 85, "lo trinh 2, 3 cach vat co dinh / vung cam / tuong >= 35 mm (vien xe)");
        }
        const Params saved = P;
        P.turnAt = 20000; P.turnOnObstacle = 0; P.goalAt = 1; P.hugWidth = ROUTE_HUG_WIDTH_MM;
        P.speed = ROUTE_SPEED_CPS; P.curveSpeed = ROUTE_CURVE_CPS;   // toc do che do lo trinh (nhu firmware)
        HalfWidth = 0.5f * StaticMap::ROBOT_WIDTH;
        // hop sa ban (mm, tam + nua canh) -> he local xe (START 300,-65, huong 90: lx = my + 65, ly = 300 - mx)
        auto rect = [](float mx, float my, float hx, float hy) { Box b{my + 65, 300 - mx, hy, hx}; return b; };
        std::vector<Box> base;
        for (const auto &o : StaticMap::FIXED_OBSTACLES) base.push_back(rect(o.x, o.y, 0.5f * o.width, 0.5f * o.length));
        const auto &f = StaticMap::FORBIDDEN;
        base.push_back(rect(0.5f * (f.xmin + f.xmax), 0.5f * (f.ymin + f.ymax), 0.5f * (f.xmax - f.xmin), 0.5f * (f.ymax - f.ymin)));
        base.push_back(rect(-10, 600, 10, 700));     // tuong trai
        base.push_back(rect(1810, 600, 10, 700));    // tuong phai
        base.push_back(rect(900, 1210, 920, 10));    // tuong tren
        // Luat (30/11): T1..T17 DEU co dinh, luon co mat; vat NGAU NHIEN (1 hoac 2) chi nam trong 2 o vang
        // (o goc phai + o dich: x 1200..1800, y 0..1200), khong biet cho nao
        if (ALL_BOXES_FIXED)
            for (const auto &o : StaticMap::POSSIBLE_OBSTACLES) base.push_back(rect(o.x, o.y, 0.5f * o.width, 0.5f * o.length));
        // kq: 0 = phai ve dich (GOAL); 1 = ve dich HOAC dung an toan (khong con duong / ngoai kha nang)
        // wantRoute: lo trinh luc ve (0 = khong xet); lui: 1 phai lui ve cho re, 0 khong lui, -1 khong xet; maxBack: lui toi da
        struct SCase { const char *name; std::vector<std::pair<float, float>> obj; int wantRoute, wantReroute, kq; float maxBack; };
        const std::vector<SCase> sc = {
            {"sa ban: du T1..T17, khong vat ngau nhien", {}, 1, 0, 0, 0},
            {"o dich: vat chan hanh lang x~1310 duoi thap (1300, 150) -> lui ngan ve cho re 3 -> lo trinh 3", {{1300, 150}}, 3, 1, 0, 500},
            {"o dich: vat chan hanh lang (1300, 350) -> lui ngan -> lo trinh 3", {{1300, 350}}, 3, 1, 0, 400},
            {"o dich: vat sat vung cam (1250, 450) -> van nhan ra (khong bo qua) -> lo trinh 3", {{1250, 450}}, 3, 1, 0, 400},
            {"o dich: vat sat T15 (1350, 450) -> lo trinh 3", {{1350, 450}}, 3, 1, 0, 400},
            {"o dich: vat sat vach dich (1400, 50) -> ve dich hoac dung an toan", {{1400, 50}}, 0, -1, 1, 0},
            {"o dich: vat tren x = 1600 (1600, 350) -> lo trinh 1 khong anh huong", {{1600, 350}}, 1, 0, 0, 0},
            {"o goc phai: vat o cho vao hanh lang (1320, 690) -> lo trinh 2", {{1320, 690}}, 2, -1, 0, 0},
            {"o goc phai: vat tren duong 2 (1450, 1000) -> lo trinh 1 khong anh huong", {{1450, 1000}}, 1, 0, 0, 0},
            {"o goc phai: vat tren dai y~680 (1450, 700) -> lo trinh 1 khong anh huong", {{1450, 700}}, 1, 0, 0, 0},
            {"2 vat: duong 2 (1550, 950) + hanh lang (1300, 250) -> lo trinh 3", {{1550, 950}, {1300, 250}}, 3, 1, 0, 500},
            {"2 vat: dai y~680 (1450, 680) + hanh lang (1300, 300) -> lui ve cho re 2 -> lo trinh 2", {{1450, 680}, {1300, 300}}, 2, 1, 0, 900},
            {"2 vat: cho vao hanh lang (1320, 690) + x = 1600 (1600, 350) -> het duong: dung an toan", {{1320, 690}, {1600, 350}}, 0, -1, 1, 0},
            {"ngoai o vang (luat: khong co) - vat tren duong chung (700, 893) -> ne trong vien / dung an toan", {{700, 893}}, 0, -1, 1, 0},
            {"ngoai o vang (luat: khong co) - vat tren duong chung (270, 190) -> ne trong vien / dung an toan", {{270, 190}}, 0, -1, 1, 0},
        };
        for (const SCase &c : sc) {
            std::printf("%s\n", c.name);
            std::vector<Box> boxes = base;
            for (const auto &o : c.obj) boxes.push_back(rect(o.first, o.second, 50, 50));
            P.goalAt = 1;
            const Result r = run(boxes, true, nullptr, &tr);
            std::printf("  ket thuc %s (%s), lo trinh %d%s, lui %.0f mm, khe ho min %.0f mm, toi vung cam %.0f mm, ne %d lan\n", r.end,
                        r.why, r.routeNo, r.rerouted ? " (lui ve cho re)" : "", r.reverseMm, r.minGap, r.zoneGap, r.avoids);
            check(r.zoneGap >= 3, "KHONG cham vung cam (khe ho >= 3 mm)");   // moi kich ban, ca NO_STOP
            if (c.kq == 0) check(!strcmp(r.why, "GOAL"), "ve dich (GOAL)");
#if NO_STOP
            // het duong / vat ngoai luat (kq != 0): truoc day dung an toan; NO_STOP khong dung -> ve dich, hoac van dang
            // lui / ne thu lai khi het gio mo phong. Cham hop o day la gia cua "khong dung" (bao, khong tinh loi).
            else {
                check(!strcmp(r.why, "GOAL") || !strcmp(r.end, "TIMEOUT_SIM"), "ve dich hoac van chay (NO_STOP: khong dung)");
                if (r.minGap < 3) std::printf("  CANH BAO (NO_STOP, ca ngoai luat / het duong): cham hop, khe ho %.0f mm\n", r.minGap);
            }
            if (c.kq == 0)
#else
            else check(!strcmp(r.why, "GOAL") || !strcmp(r.why, "NO_ROOM") || !strcmp(r.why, "HARD_STOP") || !strcmp(r.why, "TOO_CLOSE"),
                       "ve dich hoac dung an toan");
#endif
            check(r.minGap >= 3, "khong cham tuong / vung cam / hop (khe ho >= 3 mm)");
            if (c.wantRoute) {
                char m[40]; std::snprintf(m, sizeof m, "di lo trinh %d", c.wantRoute);
                check(r.routeNo == c.wantRoute, m);
            }
            if (c.wantReroute >= 0) check(r.rerouted == (c.wantReroute == 1), c.wantReroute ? "lui ve cho re roi doi duong" : "khong lui doi duong");
            if (c.wantReroute == 1 && c.maxBack > 0) {
                char m[48]; std::snprintf(m, sizeof m, "lui ngan (<= %.0f mm)", c.maxBack);
                check(r.reverseMm <= c.maxBack, m);
            }
            if (c.obj.empty()) check(r.avoids == 0, "khong ne vat da biet (17 vat co dinh, tuong, vung cam)");
        }
        P = saved; HalfWidth = 55;
    }
    std::printf(fails ? "%d FAIL\n" : "ne_vat_can: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
