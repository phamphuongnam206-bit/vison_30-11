
#include <Arduino.h>
#include "../telemetry/universal_telemetry.h"

#define LED_PIN PC13

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);
    UT::begin("TEST_LED", "1", "LED");     // USART1 PA9/PA10 @ UT_BAUD + #HELLO
    UT::meta("LED", "bool", "system");
    UT::status("RUN", "BLINK_500MS");
}

void loop() {
    digitalWrite(LED_PIN, LOW);            // PC13 active LOW: LED on
    UT::Frame().add("LED", 1).send();
    UT::service();
    delay(500);

    digitalWrite(LED_PIN, HIGH);
    UT::Frame().add("LED", 0).send();
    UT::service();
    delay(500);
}
