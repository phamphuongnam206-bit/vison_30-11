#pragma once
// Loc + xac nhan vat can cho 4 VL53L0X (dieu_khien_web). Chi la tinh toan, khong dung Arduino: chay duoc tren may tinh
// (test/tof_filter_host.cpp). Thu tu cam bien (nhu range_sensors.h): 0 trai cheo (J8), 1 trai thang (J9),
// 2 phai thang (J10), 3 phai cheo (J11).
//
// Moi cam bien DOC LAP:
//   - mau hop le = co vat (mm != NoTarget) va <= MAX_MM. -1 (khong thay vat / trang thai loi) KHONG phai "duong trong":
//     khong vao bo loc, khong xoa trang thai chan, khong thay doi so do truoc do. Cam bien -2 (khong khoi dong) bi bo qua.
//   - so do duong, ke ca < 30 mm, deu duoc giu (khong bi loai).
//   - hieu chinh: v = (mm - OFFSET) * SCALE (mac dinh 0 / 1: chua hieu chuan).
//   - Median 3 mau gan nhat (FILTERED) dung cho: xoa chan, giam toc, canh bao.
//   - Chan tien: CONFIRM mau MOI lien tiep < BLOCK_x (mac dinh 2), nhung 1 mau < NEAR_MM (qua gan) la chan NGAY.
//   - Het chan khi FILTERED >= BLOCK_x + HYSTERESIS_MM.
//   - Giam toc (chi 2 cam bien thang): FILTERED < TOF_SLOW_MM thi toc do tien giam dan xuong SLOW_PCT %.
//   - Canh bao (chi hien tren web): FILTERED < TOF_WARNING_MM.
//   - Cam bien chéo chi chan khi di thang; luc re (W+A / W+D) bo qua cam bien chéo o phia xe dang re ra xa,
//     de tuong ben canh khong lam xe dung.
#include <stdint.h>
#include <math.h>

namespace Tof {
constexpr unsigned Count = 4, Median = 3;
constexpr uint32_t NeverMs = 9999;

struct Config {
    float blockMm[Count] = {150, 180, 180, 150};  // BLOCK_L_DIAG, BLOCK_L, BLOCK_R, BLOCK_R_DIAG (0 = cam bien nay khong chan)
    float hystMm = 30;                            // HYSTERESIS_MM
    float offsetMm[Count] = {0, 0, 0, 0};         // TOF_OFS_*: so do - khoang that
    float scale[Count] = {1, 1, 1, 1};            // TOF_SCALE_*
    float slowMm = 250, warnMm = 400;             // TOF_SLOW_MM, TOF_WARNING_MM
    float maxMm = 1200, staleMs = 150;            // TOF_MAX_MM, TOF_STALE_MS
    float nearMm = 90;                            // TOF_NEAR_MM: 1 mau gan hon muc nay = chan ngay
    float slowPct = 40;                           // TOF_SLOW_PCT: toc do thap nhat khi giam toc
    float confirm = 2;                            // TOF_CONFIRM: so mau moi lien tiep de xac nhan
    float diagUse = 1;                            // TOF_DIAG_USE: 0 = cam bien cheo khong chan
};

enum class Status : uint8_t { Off, Block, Stale, NoData, Slow, Warn, Ok };
inline const char *statusName(Status s) {
    static const char *const n[] = {"OFF", "BLOCK", "STALE", "NODATA", "SLOW", "WARN", "OK"};
    return n[uint8_t(s)];
}

struct Sensor {
    float win[Median] = {0, 0, 0};
    uint8_t n = 0, next = 0, below = 0;
    bool ready = false, have = false, lastValid = false, blocked = false;
    int raw = -1;          // so do tho moi nhat (mm), -1 khong co mau hop le
    float filt = -1;       // median da hieu chinh, -1 chua co
    uint32_t seenAt = 0;   // thoi diem mau moi nhat cua cam bien (0 = chua co)

    void reset() { n = next = below = 0; filt = -1; blocked = false; }
    uint32_t ageMs(uint32_t now) const {
        if (!have || !seenAt) return NeverMs;
        const uint32_t a = now - seenAt;
        return a > NeverMs ? NeverMs : a;
    }
    bool stale(const Config &c, uint32_t now) const { return float(ageMs(now)) > c.staleMs; }

    static float median(const float *w, unsigned n) {
        if (n == 1) return w[0];
        if (n == 2) return w[0] < w[1] ? w[0] : w[1];  // 2 mau: lay so gan hon (an toan)
        const float a = w[0], b = w[1], c = w[2];
        return a < b ? (b < c ? b : (a < c ? c : a)) : (a < c ? a : (b < c ? c : b));
    }

    // Goi moi vong lap voi mau hien co cua cam bien i. Chi xu ly khi mau la MOI (at doi).
    void update(const Config &c, unsigned i, bool isReady, uint16_t mm, uint32_t at, uint16_t noTarget) {
        ready = isReady;
        if (!ready) { reset(); raw = -1; lastValid = false; return; }
        if (have && at == seenAt) return;
        have = true; seenAt = at;
        const bool valid = mm != noTarget && mm > 0 && float(mm) <= c.maxMm;
        lastValid = valid; raw = valid ? int(mm) : -1;
        if (!valid) return;  // -1: khong phai duong trong, khong vao bo loc, giu nguyen trang thai chan
        float v = (float(mm) - c.offsetMm[i])*c.scale[i];
        if (v < 1) v = 1;
        win[next] = v; next = uint8_t((next + 1) % Median); if (n < Median) ++n;
        filt = median(win, n);
        const float thr = c.blockMm[i];
        if (thr <= 0) { blocked = false; below = 0; return; }
        if (blocked) { if (filt >= thr + c.hystMm) { blocked = false; below = 0; } return; }
        const float near = c.nearMm < thr ? c.nearMm : thr;
        if (v < near) { blocked = true; below = uint8_t(c.confirm); return; }  // qua gan: chan ngay, khong cho xac nhan
        if (v < thr) { if (++below >= c.confirm) blocked = true; }
        else below = 0;
    }

    Status status(const Config &c, uint32_t now) const {
        if (!ready) return Status::Off;
        if (blocked) return Status::Block;
        if (stale(c, now)) return Status::Stale;
        if (!lastValid) return Status::NoData;
        if (filt >= 0 && filt < c.slowMm) return Status::Slow;
        if (filt >= 0 && filt < c.warnMm) return Status::Warn;
        return Status::Ok;
    }
};

// cmdTurn: + re trai, - re phai, 0 di thang. Chi dung khi xe dang di tien.
inline bool blockAhead(const Config &c, const Sensor *s, int cmdTurn) {
    for (unsigned i = 0; i < Count; ++i) {
        const bool diag = i == 0 || i == 3;
        if (diag) {
            if (c.diagUse < 0.5f) continue;
            if ((cmdTurn > 0 && i == 3) || (cmdTurn < 0 && i == 0)) continue;  // phia xe dang re ra xa
        }
        if (s[i].blocked) return true;
    }
    return false;
}

// He so toc do 1 .. slowPct/100: chi 2 cam bien thang, bo qua cam bien chua co so lieu moi (stale).
inline float slowFactor(const Config &c, const Sensor *s, uint32_t now) {
    float f = 1;
    const float lo = c.slowPct*0.01f < 0.05f ? 0.05f : (c.slowPct*0.01f > 1 ? 1 : c.slowPct*0.01f);
    for (unsigned i = 1; i <= 2; ++i) {
        if (!s[i].ready || s[i].filt < 0 || s[i].stale(c, now) || s[i].filt >= c.slowMm) continue;
        const float thr = c.blockMm[i] > 0 ? c.blockMm[i] : 0;
        const float span = c.slowMm - thr > 1 ? c.slowMm - thr : 1;
        float g = (s[i].filt - thr)/span;
        g = g < lo ? lo : (g > 1 ? 1 : g);
        if (g < f) f = g;
    }
    return f;
}
}  // namespace Tof
