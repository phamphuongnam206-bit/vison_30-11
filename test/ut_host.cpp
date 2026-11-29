// Kiem thu thu vien src/telemetry/universal_telemetry.h tren PC (goi tu tools/run_host_tests.py):
//   g++ -std=c++17 -Itest/stub -Isrc -DUT_ENV="\"host\"" test/ut_host.cpp -o ut_host && ut_host
// In ra cac dong UT1 thuc te -> tools/web/test_ut_protocol.js doc lai bang parser Web (khop checksum).
#include <assert.h>
#include <stdio.h>
#include "telemetry/universal_telemetry.h"

int main() {
    stubMillis() = 1234;
    UT::begin("HOST_TEST", "1", "ENC|IMU");
    UT::meta("ENC_L", "cnt", "encoder");
    UT::status("RUN", "OK");
    UT::Frame d;
    d.add("ENC_L", -1250L).add("AX", -0.0125f, 3).add("GZ", 2.5f, 1).add("T", 31.96f, 1).na("J8").add("MODE", "DRIVE");
    d.send();
    UT::Frame big;   // tu tach dong qua dai
    for (int i = 0; i < 20; ++i) big.add("LONG_KEY_NAME", i);
    big.send();
    UT::event("PASS", "Encoder quay tay");
    UT::log('E', "MPU_INIT");
    // Hang doi: chi ghi nguyen dong khi du cho
    Serial.room = 10; UT::service(); assert(Serial.out.empty());
    Serial.room = 255;
    for (int i = 0; i < 20; ++i) UT::service();
    UT::flush();
    // Day hang doi: du lieu (#D) bi bo truoc, su kien van con cho
    for (int i = 0; i < 100; ++i) UT::Frame().add("X", i).send();
    assert(UT::g.dropped > 0);
    UT::event("AFTER_FULL");
    UT::flush();
    assert(Serial.out.find("#EVT,1234,AFTER_FULL") != std::string::npos);
    fputs(Serial.out.c_str(), stdout);
    return 0;
}
