// Mo phong ne_vat_can_core.h tren may tinh: xe 2 banh, 4 VL53 (non 25 do), hop 100 x 100 mm.
// Build: g++ -O2 -std=c++17 -Isrc test/ne_vat_can_host.cpp -o ne_vat_can_host && ./ne_vat_can_host
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include "ne_vat_can_core.h"
#include "ne_vat_can_route.h"

using namespace Ne;
struct Box { float cx, cy, half; };
constexpr float HalfWidth = 55;  // nua be ngang xe (mm)

// tia tu (ox, oy) huong a cat hop: khoang cach, -1 neu khong
static float rayBox(float ox, float oy, float a, const Box &b) {
    const float dx = cosf(a), dy = sinf(a);
    float t0 = 0, t1 = 1e9f;
    const float lo[2] = {b.cx - b.half, b.cy - b.half}, hi[2] = {b.cx + b.half, b.cy + b.half}, o[2] = {ox, oy}, d[2] = {dx, dy};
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
    const float dx = fmaxf(0, fabsf(x - b.cx) - b.half), dy = fmaxf(0, fabsf(y - b.cy) - b.half);
    return hypotf(dx, dy);
}

struct Result { const char *end; float minGap, maxAbsY, maxAbsH, minRatio, finalY, finalH, x; int avoids; bool rejoined;
                float backX = -1, backSide = 0, returnMm = 0, overshoot = 0; bool inBack = false;
                const char *why = ""; float turnX = -1, finalLeg = 0, avoidX = -1, avoidLen = 0; bool obs2 = false;
                float backRatio = 1, backInner = 1e9f; };  // quay ve: quang duong, vot qua

static Result run(const std::vector<Box> &boxes, bool verbose = false, Route *route = nullptr) {
    Brain br;
    Pose p;
    float wl = 0, wr = 0;                       // CPS thuc cua banh
    const float dt = 0.01f;
    uint32_t now = 1000;
    br.start(now);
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
            br.tof[i].sample(i, raw, now);
        }
#ifdef NVC_DEBUG
        if (verbose && br.mode == Mode::Out && k % 3 == 0)
            std::printf("      dbg h=%5.1f y=%5.1f J8=%6.1f J9=%6.1f J10=%6.1f J11=%6.1f\n", p.h / Rad, p.y,
                        br.tof[0].value(now), br.tof[1].value(now), br.tof[2].value(now), br.tof[3].value(now));
#endif
        const Mode before = br.mode;
        float ta = 0;
        const Pose q = route ? route->project(p, REJOIN_LOOKAHEAD_MM, ta) : p;  // tu the so voi duong can di
        const Command c = br.step(q, now, dt, ta);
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
    std::printf(fails ? "%d FAIL\n" : "ne_vat_can: ALL PASS\n", fails);
    return fails ? 1 : 0;
}
