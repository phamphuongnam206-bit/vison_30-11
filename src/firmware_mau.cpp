// firmware_mau.cpp - MAU cho firmware moi dung Universal Telemetry (UT1).
// Sao chep file nay thanh src/<ten_moi>.cpp, mo file do trong VS Code va bam Ctrl+Shift+B
// (env auto, khong can sua platformio.ini). Web Monitor tu nhan dien ten firmware, ten file .cpp,
// ten env va tu tao the so lieu / bieu do tu cac khoa #D - khong phai sua HTML.
//
// Quy tac: khong delay() trong vong dieu khien, goi UT::service() SAU phan dieu khien,
// chi gui gia tri THAT (chua doc duoc thi d.na("KHOA")), khoa ngan IN_HOA khong dau phay.
#include <Arduino.h>
#include "telemetry/universal_telemetry.h"

namespace {
constexpr uint32_t LED_PIN = PC13, SW1_PIN = PB1;
constexpr uint32_t SAMPLE_MS = 200;   // 5 khung #D / giay: vua suc BLE (~1 KB/s)
uint32_t lastSample = 0, presses = 0;
bool lastDown = false;
}

void setup() {
    pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, HIGH);
    pinMode(SW1_PIN, INPUT_PULLUP);
    UT::begin("FIRMWARE_MAU", "1", "SW|LED");   // ten, phien ban, nhom du lieu (cach nhau '|')
    UT::meta("SW1", "bool", "input");           // khoa, don vi, nhom
    UT::meta("PRESSES", "count", "input");
    UT::status("RUN", "READY");
}

void loop() {
    const uint32_t now = millis();
    // ---- phan dieu khien / do dac cua ban o day ----
    const bool down = digitalRead(SW1_PIN) == LOW;
    if (down && !lastDown) { ++presses; UT::event("SW1_PRESS"); }
    lastDown = down;
    digitalWrite(LED_PIN, down ? LOW : HIGH);

    // ---- telemetry: sau phan dieu khien ----
    if (now - lastSample >= SAMPLE_MS) {
        lastSample = now;
        UT::Frame d;
        d.add("SW1", down ? 1 : 0).add("PRESSES", (unsigned long)presses);
        d.send();
    }
    UT::service();
}
