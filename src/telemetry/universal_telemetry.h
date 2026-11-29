// Universal Telemetry (UT1) - lop telemetry dung chung cho MOI firmware STM32 cua du an.
//
// Header-only, khong cap phat dong, khong String, khong delay. Moi firmware chi #include file nay
// trong DUNG MOT file .cpp (file co setup()/loop()).
//
// Giao thuc: xem docs/UNIVERSAL_TELEMETRY.md. Tom tat (moi dong ASCII, ket thuc "\r\n"):
//   #HELLO,<FW>,<VER>,UT1,<BAUD>,<UPTIME_MS>,<STATE>,<SRC>,<ENV>,<CAPS>*CK   (luc khoi dong)
//   #ID,   <giong HELLO>                                                       (moi UT_ID_PERIOD_MS)
//   #META,<KEY>,<UNIT>,<GROUP>*CK          mo ta 1 truong du lieu (don vi, nhom)
//   #D,<UPTIME_MS>,<SEQ>,K=V,K=V,...*CK    du lieu co cau truc; V = "-" la chua co / khong hop le
//   #STATUS,<UPTIME_MS>,<STATE>,<DETAIL>*CK
//   #EVT,<UPTIME_MS>,<NAME>,<DETAIL>*CK
//   #LOG,<UPTIME_MS>,<E|W|I|D>,<TEXT>*CK
// CK = XOR 8 bit cua moi ky tu giua '#' va '*', 2 chu so HEX. Cac dong cu (#PONG, #STATE, #RC,
// #SENSORS, CSV, Serial.print ...) giu nguyen; Web doc ca hai.
//
// Su dung (firmware moi):
//   #include "telemetry/universal_telemetry.h"
//   void setup() { UT::begin("TEN_FW", "1.0", "ENC|IMU"); UT::meta("ENC_L", "cnt", "encoder"); }
//   void loop()  { ...dieu khien...; UT::Frame d; d.add("ENC_L", n); d.send(); UT::service(); }
//
// Firmware da co hang doi UART rieng (khong duoc ghi Serial song song): dinh nghia
// UT_EXTERNAL_SINK truoc khi #include va tu viet ham  bool utSink(const char *line, bool important);
// Khi do UT::begin(..., false) khong mo Serial, va UT::service() chi phat #ID dinh ky.
#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// ---- Cau hinh trung tam (platformio.ini [uart] dat UT_BAUD cho moi env) ----
#ifndef UT_BAUD
#define UT_BAUD 38400          // baud day STM32 <-> module Bluetooth BLE tren USART1 PA9/PA10
#endif
#ifndef UT_ENV
#define UT_ENV "?"             // ten PlatformIO env (platformio.ini: -DUT_ENV=\"${PIOENV}\")
#endif
#ifndef UT_ID_PERIOD_MS
#define UT_ID_PERIOD_MS 2000   // Web ket noi muon van nhan dien firmware trong <= 2 s
#endif
#ifndef UT_QUEUE_BYTES
#define UT_QUEUE_BYTES 640     // hang doi phat (chi khi khong co UT_EXTERNAL_SINK)
#endif
#ifndef UT_MAX_META
#define UT_MAX_META 20
#endif
#define UT_PROTOCOL "UT1"
#define UT_NOINLINE __attribute__((noinline))

#ifdef UT_EXTERNAL_SINK
bool utSink(const char *line, bool important);  // firmware tu dinh nghia
#endif

namespace UT {
constexpr unsigned MaxLine = 120;   // ca dong, tinh ca "*CK\r\n"

struct Meta { const char *key, *unit, *group; };
struct Info {   // POD, zero-initialised (no static constructor); begin() fills it
    const char *fw, *ver, *caps, *state;   // nullptr prints as an empty field
    uint32_t idAt;
    uint16_t seq;
    uint8_t metaCount, metaNext;
    uint32_t dropped;                      // lines refused because the queue was full
    uint32_t baud;                         // baud thuc te (firmware tu do baud thi cap nhat)
    Meta meta[UT_MAX_META ? UT_MAX_META : 1];
};
static Info g;

// ---- Bo dung dong co gioi han do dai (khong printf so thuc: newlib-nano khong ho tro) ----
struct Line {
    char b[MaxLine + 1];
    uint8_t n = 0;
    UT_NOINLINE Line &c(char ch) { if (n < MaxLine - 6) b[n++] = ch; return *this; }
    // Gia tri / ten tu firmware: ',' '*' xuong dong -> ' ' de khong pha cau truc dong.
    UT_NOINLINE Line &s(const char *t) {
        for (; t && *t && n < MaxLine - 6; ++t) b[n++] = (*t == ',' || *t == '\r' || *t == '\n' || *t == '*') ? ' ' : *t;
        return *this;
    }
    Line &raw(const char *t) { for (; *t && n < MaxLine - 6; ++t) b[n++] = *t; return *this; }   // tien to co dinh
    UT_NOINLINE Line &u(uint32_t v) {
        char t[11]; uint8_t k = 0;
        do { t[k++] = char('0' + v % 10); v /= 10; } while (v);
        while (k) c(t[--k]);
        return *this;
    }
    Line &i(int32_t v) { if (v < 0) { c('-'); return u(0U - uint32_t(v)); } return u(uint32_t(v)); }
    Line &f(float v, uint8_t dec) {
        uint32_t scale = 1;
        for (uint8_t k = 0; k < dec; ++k) scale *= 10;
        const float a = v < 0 ? -v : v;
        if (!(v == v) || a * scale >= 4.0e9f) return c('-');   // NaN / vuot uint32: khong hop le
        const uint32_t m = uint32_t(a * scale + 0.5f);
        if (v < 0 && m) c('-');
        u(m / scale);
        if (dec) {
            c('.');
            uint32_t frac = m % scale;
            for (uint32_t p = scale / 10; p; p /= 10) { c(char('0' + frac / p)); frac %= p; }
        }
        return *this;
    }
    const char *end();   // them "*CK\r\n"
};

// Ket thuc dong b[0..n): them "*CK\r\n" (CK = XOR cac ky tu sau '#'). b can >= n+6 byte.
UT_NOINLINE inline const char *seal(char *b, unsigned n) {
    uint8_t x = 0;
    for (unsigned k = 1; k < n; ++k) x ^= uint8_t(b[k]);
    const uint8_t hi = x >> 4, lo = x & 15;
    b[n++] = '*'; b[n++] = char(hi < 10 ? '0' + hi : 'A' + hi - 10); b[n++] = char(lo < 10 ? '0' + lo : 'A' + lo - 10);
    b[n++] = '\r'; b[n++] = '\n'; b[n] = 0;
    return b;
}
inline const char *Line::end() { return seal(b, n); }

#ifndef UT_EXTERNAL_SINK
// Hang doi vong: chi ghi NGUYEN DONG khi bo dem phat cua Serial con du cho, nen khong bao gio
// chen giua mot dong Serial.print cua firmware va khong bao gio cho UART.
struct Queue {
    char d[UT_QUEUE_BYTES];
    uint16_t head = 0, count = 0;
    bool push(const char *line, bool important) {
        const unsigned n = strlen(line);
        const unsigned reserve = important ? 0 : UT_QUEUE_BYTES / 3;   // du lieu nhuong cho su kien
        if (n + reserve > unsigned(UT_QUEUE_BYTES - count)) return false;
        unsigned tail = (head + count) % UT_QUEUE_BYTES;
        for (unsigned k = 0; k < n; ++k) { d[tail] = line[k]; tail = (tail + 1) % UT_QUEUE_BYTES; }
        count += n;
        return true;
    }
    void drain() {
        for (int lines = 0; lines < 4 && count; ++lines) {
            unsigned len = 0;
            while (len < count && d[(head + len) % UT_QUEUE_BYTES] != '\n') ++len;
            ++len;   // gom '\n'
            if (len > count) len = count;
#ifdef SERIAL_TX_BUFFER_SIZE
            const int need = len < SERIAL_TX_BUFFER_SIZE - 1 ? int(len) : SERIAL_TX_BUFFER_SIZE - 1;
#else
            const int need = int(len) < 63 ? int(len) : 63;
#endif
            if (Serial.availableForWrite() < need) return;
            const unsigned first = len < unsigned(UT_QUEUE_BYTES - head) ? len : unsigned(UT_QUEUE_BYTES - head);
            Serial.write(reinterpret_cast<const uint8_t *>(d + head), first);
            if (len > first) Serial.write(reinterpret_cast<const uint8_t *>(d), len - first);
            head = (head + len) % UT_QUEUE_BYTES; count -= len;
        }
    }
};
static Queue q;
#endif

inline bool emit(const char *line, bool important) {
#ifdef UT_EXTERNAL_SINK
    const bool ok = utSink(line, important);
#else
    const bool ok = q.push(line, important);
#endif
    if (!ok) ++g.dropped;
    return ok;
}

inline const char *sourceName() {   // ten file .cpp dang chay (vd "test_mpu.cpp")
    const char *p = __BASE_FILE__, *base = p;
    for (; *p; ++p) if (*p == '/' || *p == '\\') base = p + 1;
    return base;
}

// #HELLO / #ID,<FW>,<VER>,UT1,<BAUD>,<UPTIME_MS>,<STATE>,<SRC>,<ENV>,<CAPS>*CK
UT_NOINLINE inline void sendId(bool hello = false) {
    char b[MaxLine + 1];
    int n = snprintf(b, MaxLine - 6, "#%s,%s,%s," UT_PROTOCOL ",%lu,%lu,%s,%s," UT_ENV ",%s",
                     hello ? "HELLO" : "ID", g.fw, g.ver, (unsigned long)g.baud, (unsigned long)millis(),
                     g.state, sourceName(), g.caps);
    if (n < 0) return;
    if (n > int(MaxLine) - 7) n = int(MaxLine) - 7;
    emit(seal(b, unsigned(n)), hello);
}

UT_NOINLINE inline void sendMeta(const Meta &m, bool important) {   // khai bao luc boot: khong bi bo
    Line l;
    l.raw("#META,").s(m.key).c(',').s(m.unit).c(',').s(m.group);
    emit(l.end(), important);
}

// Mo USART1 (PA9 TX, PA10 RX) o UT_BAUD va phat #HELLO. openSerial=false khi firmware tu mo Serial.
inline void begin(const char *fw, const char *ver, const char *caps, bool openSerial = true) {
    g.fw = fw; g.ver = ver; g.caps = caps; g.baud = UT_BAUD; if (!g.state) g.state = "BOOT";
    if (openSerial) { Serial.setRx(PA10); Serial.setTx(PA9); Serial.begin(UT_BAUD, SERIAL_8N1); }
    sendId(true);
    g.idAt = millis();
}

// Khai bao don vi / nhom cho 1 truong #D (duoc nhac lai dan dan sau moi #ID).
inline void meta(const char *key, const char *unit, const char *group) {
    if (UT_MAX_META && g.metaCount < UT_MAX_META) g.meta[g.metaCount++] = Meta{key, unit, group};
    sendMeta(Meta{key, unit, group}, true);
}

inline void status(const char *state, const char *detail = "") {
    g.state = state;
    Line l;
    l.raw("#STATUS,").u(millis()).c(',').s(state).c(',').s(detail);
    emit(l.end(), true);
}
inline void event(const char *name, const char *detail = "") {
    Line l;
    l.raw("#EVT,").u(millis()).c(',').s(name).c(',').s(detail);
    emit(l.end(), true);
}
// level: 'E' loi, 'W' canh bao, 'I' thong tin, 'D' debug
inline void log(char level, const char *text) {
    Line l;
    l.raw("#LOG,").u(millis()).c(',').c(level).c(',').s(text);
    emit(l.end(), level == 'E' || level == 'W');
}

// Mot khung du lieu: #D,t,seq,K=V,... Tu tach thanh nhieu dong neu qua dai.
class Frame {
    Line l;
    bool important;
    uint8_t fields = 0;
    void start() { l.n = 0; l.raw("#D,").u(millis()).c(',').u(g.seq++); fields = 0; }
    // Tach sang dong moi neu ",KHOA=gia_tri" (gia tri <= 12 ky tu so) khong con vua.
    void key(const char *k) {
        if (fields && l.n + strlen(k) + 15 > MaxLine - 6) { send(); start(); }
        l.c(',').s(k).c('='); ++fields;
    }
public:
    explicit Frame(bool importantFrame = false) : important(importantFrame) { start(); }
    Frame &add(const char *k, long v) { key(k); l.i(int32_t(v)); return *this; }
    Frame &add(const char *k, unsigned long v) { key(k); l.u(uint32_t(v)); return *this; }
    Frame &add(const char *k, int v) { return add(k, long(v)); }
    Frame &add(const char *k, unsigned v) { return add(k, (unsigned long)v); }
    Frame &add(const char *k, float v, uint8_t dec) { key(k); l.f(v, dec); return *this; }
    Frame &add(const char *k, const char *text) { key(k); l.s(text); return *this; }
    Frame &na(const char *k) { key(k); l.c('-'); return *this; }   // chua doc / khong hop le
    void send() { if (fields) emit(l.end(), important); fields = 0; }
};

// Goi trong loop() SAU phan dieu khien. lineIdle=false khi firmware dang ghi do mot dong.
inline void service(bool lineIdle = true) {
    const uint32_t now = millis();
    if (now - g.idAt >= UT_ID_PERIOD_MS) {
        g.idAt = now;
        sendId();
        for (uint8_t k = 0; UT_MAX_META && k < 3 && g.metaCount; ++k) {   // nhac lai don vi cho Web ket noi muon
            sendMeta(g.meta[g.metaNext], false);   // nhac lai: bo duoc khi day
            g.metaNext = uint8_t((g.metaNext + 1) % g.metaCount);
        }
    }
#ifndef UT_EXTERNAL_SINK
    if (lineIdle) q.drain();
#else
    (void)lineIdle;
#endif
}

// Day het hang doi (chi dung o doan khoi dong / bai test chan, KHONG dung trong vong dieu khien).
inline void flush() {
#ifndef UT_EXTERNAL_SINK
    while (q.count) { q.drain(); }
#endif
}
}  // namespace UT
