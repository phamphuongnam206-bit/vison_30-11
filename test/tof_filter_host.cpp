// Kiem tra bo loc ToF (src/navigation/tof_filter.h) tren may tinh: g++ -std=c++17 -Isrc test/tof_filter_host.cpp
#include <cassert>
#include <cstdio>
#include <iostream>
#include "navigation/tof_filter.h"

using namespace Tof;
constexpr uint16_t NoTarget = 0xFFFF;
static uint32_t t = 1000;
static void feed(Sensor &s, const Config &c, unsigned i, uint16_t mm) { t += 40; s.update(c, i, true, mm, t, NoTarget); }

int main() {
    Config c;  // mac dinh: 150 / 180 / 180 / 150, hysteresis 30, near 90, confirm 2

    // 1) Median 3 mau, cam bien doc lap: mau nhiu 1200 / 100 giua day mau tot khong lam doi ket qua
    { Sensor a, b; feed(a, c, 1, 300); feed(a, c, 1, 900); feed(a, c, 1, 305); assert(a.filt == 305);
      feed(b, c, 2, 500); assert(b.filt == 500 && a.filt == 305); }

    // 2) Chan can 2 mau MOI lien tiep < BLOCK; 1 mau le khong chan
    { Sensor s; feed(s, c, 1, 300); feed(s, c, 1, 170); assert(!s.blocked); feed(s, c, 1, 300); assert(!s.blocked);
      feed(s, c, 1, 170); feed(s, c, 1, 170); assert(s.blocked && s.status(c, t) == Status::Block); }

    // 3) Mau cu (cung thoi diem) khong dem la mau moi
    { Sensor s; feed(s, c, 1, 170); s.update(c, 1, true, 170, t, NoTarget); s.update(c, 1, true, 170, t, NoTarget); assert(!s.blocked && s.below == 1); }

    // 4) Qua gan (< NEAR_MM = 90): chan NGAY bang 1 mau
    { Sensor s; feed(s, c, 1, 300); feed(s, c, 1, 80); assert(s.blocked); }

    // 5) So do duong < 30 mm khong bi loai (tuong cham dau xe: 25 mm): chan va giu lai
    { Sensor s; feed(s, c, 1, 25); assert(s.blocked && s.raw == 25 && s.filt == 25); }
    { Sensor s; feed(s, c, 0, 35); feed(s, c, 0, 57); assert(s.blocked && s.raw == 57); }  // chéo cham tuong: 35, 57 mm

    // 6) Hysteresis: dang chan thi chi het chan khi FILTERED >= BLOCK + 30 (= 210), khong nhay o 181..209
    { Sensor s; feed(s, c, 1, 80); assert(s.blocked);
      feed(s, c, 1, 190); feed(s, c, 1, 190); feed(s, c, 1, 190); assert(s.blocked);   // 190 < 210
      feed(s, c, 1, 200); feed(s, c, 1, 205); assert(s.blocked);                       // median 200
      feed(s, c, 1, 230); feed(s, c, 1, 230); assert(!s.blocked); }                    // median >= 210

    // 7) -1 (NoTarget) KHONG phai duong trong: khong xoa chan, khong vao bo loc, khong doi RAW/FILTERED cu
    { Sensor s; feed(s, c, 1, 80); assert(s.blocked); const float f = s.filt;
      for (int k = 0; k < 10; ++k) feed(s, c, 1, NoTarget);
      assert(s.blocked && s.filt == f && s.raw == -1 && s.status(c, t) == Status::Block);
      feed(s, c, 1, 400); feed(s, c, 1, 400); feed(s, c, 1, 400); assert(!s.blocked); }   // so do hop le moi xoa
    { Sensor s; feed(s, c, 1, 300); feed(s, c, 1, NoTarget); assert(s.status(c, t) == Status::NoData && s.n == 1); }
    // mau vuot TOF_MAX_MM cung la khong hop le
    { Config d = c; d.maxMm = 1000; Sensor s; feed(s, d, 1, 1100); assert(s.n == 0 && s.raw == -1); }

    // 8) -2: cam bien khong khoi dong -> bo qua hoan toan, khong chan
    { Sensor s; s.update(c, 1, false, 20, 5, NoTarget); assert(!s.blocked && s.status(c, t) == Status::Off && s.raw == -1); }

    // 9) Stale: qua TOF_STALE_MS khong co mau moi -> STALE (khong giam toc theo so cu); dang chan thi van chan
    { Sensor s; feed(s, c, 1, 200); assert(s.status(c, t) == Status::Slow); assert(s.status(c, t + 151) == Status::Stale);
      Sensor b; feed(b, c, 1, 80); assert(b.status(c, t + 500) == Status::Block); }

    // 10) Giam toc 250 mm / canh bao 400 mm / OK
    { Sensor s[Count]; for (unsigned i = 0; i < Count; ++i) { feed(s[i], c, i, 900); }
      assert(slowFactor(c, s, t) == 1 && s[1].status(c, t) == Status::Ok);
      feed(s[1], c, 1, 350); feed(s[1], c, 1, 350); feed(s[1], c, 1, 350); assert(s[1].status(c, t) == Status::Warn && slowFactor(c, s, t) == 1);
      feed(s[1], c, 1, 215); feed(s[1], c, 1, 215); feed(s[1], c, 1, 215);                // giua 180 va 250
      const float f = slowFactor(c, s, t); assert(f > 0.4f && f < 0.7f && s[1].status(c, t) == Status::Slow);
      feed(s[2], c, 2, 183); feed(s[2], c, 2, 184); feed(s[2], c, 2, 184);                 // sat nguong chan
      assert(fabsf(slowFactor(c, s, t) - 0.4f) < 1e-5f); }
    // cam bien cheo khong tham gia giam toc (tuong ben canh)
    { Sensor s[Count]; for (unsigned i = 0; i < Count; ++i) feed(s[i], c, i, 900);
      feed(s[0], c, 0, 160); feed(s[0], c, 0, 160); feed(s[0], c, 0, 160); assert(slowFactor(c, s, t) == 1); }

    // 11) Huong di chuyen: cheo bi bo qua khi xe re ra xa phia do, TOF_DIAG_USE=0 tat han cheo
    { Sensor s[Count]; for (unsigned i = 0; i < Count; ++i) feed(s[i], c, i, 900);
      feed(s[3], c, 3, 80);   // phai cheo thay tuong sat (< NEAR 90) -> chan ngay
      assert(blockAhead(c, s, 0) && blockAhead(c, s, -1) && !blockAhead(c, s, +1));  // re trai: ra xa tuong phai
      Config d = c; d.diagUse = 0; assert(!blockAhead(d, s, 0));
      feed(s[1], c, 1, 80); assert(blockAhead(d, s, 0) && blockAhead(d, s, +1)); }  // cam bien thang luon chan

    // 12) Offset / scale tung cam bien: (mm - OFS) * SCALE
    { Config d = c; d.offsetMm[1] = 20; d.scale[1] = 1.1f; Sensor s; feed(s, d, 1, 300); assert(fabsf(s.filt - 308) < 0.01f && s.raw == 300); }
    // OFS lon khong cho so am: toi thieu 1 mm
    { Config d = c; d.offsetMm[1] = 100; Sensor s; feed(s, d, 1, 50); assert(s.filt == 1 && s.blocked); }

    // 13) BLOCK = 0: cam bien do khong chan
    { Config d = c; d.blockMm[0] = 0; Sensor s; feed(s, d, 0, 30); feed(s, d, 0, 30); assert(!s.blocked); }

    // 14) So do thuc nghiem: dau xe cham tuong 35, 25, 57, 59 mm -> ca 4 chan; vat o 23 cm: 487, 300, 298, 445 -> khong chan
    { Sensor s[Count]; const uint16_t wall[] = {35, 25, 57, 59}, far23[] = {487, 300, 298, 445};
      for (unsigned i = 0; i < Count; ++i) { feed(s[i], c, i, wall[i]); assert(s[i].blocked); }
      Sensor f[Count]; for (unsigned i = 0; i < Count; ++i) { feed(f[i], c, i, far23[i]); feed(f[i], c, i, far23[i]); assert(!f[i].blocked); }
      assert(f[1].status(c, f[1].seenAt + 10) == Status::Warn && f[2].status(c, f[2].seenAt + 10) == Status::Warn);   // 300, 298: canh bao (< 400), chua giam toc (>= 250)
      assert(f[0].status(c, f[0].seenAt + 10) == Status::Ok && f[3].status(c, f[3].seenAt + 10) == Status::Ok && slowFactor(c, f, f[3].seenAt) == 1); }

    std::cout << "PASS tof_filter\n";
    return 0;
}
