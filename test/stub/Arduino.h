// Stub Arduino cho kiem thu Universal Telemetry tren PC (test/ut_host.cpp). Khong dung cho STM32.
#pragma once
#include <stdint.h>
#include <string>
#define PA9 9
#define PA10 10
#define SERIAL_8N1 0
#define SERIAL_TX_BUFFER_SIZE 256
inline uint32_t &stubMillis() { static uint32_t t = 0; return t; }
inline uint32_t millis() { return stubMillis(); }
struct StubSerial {
    std::string out;
    int room = 255;
    void setRx(int) {}
    void setTx(int) {}
    void begin(uint32_t, int = 0) {}
    int availableForWrite() { return room; }
    size_t write(const uint8_t *b, size_t n) { out.append(reinterpret_cast<const char *>(b), n); return n; }
};
inline StubSerial Serial;
