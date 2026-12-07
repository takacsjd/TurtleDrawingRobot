// blink_test — board sanity check for LoLiN C3 Mini (ESP32-C3 D1 Mini, CH340).
// On-board LED is GPIO7 (active-low: lights when pin is LOW).
#include <Arduino.h>

static const int LED_PIN = 7;
static const int INTERVAL_MS = 250;

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // LED off at start (active-low)
  Serial.begin(115200);
  delay(300);
  Serial.println(F("blink_test ready — blue LED (GPIO7) blinking at 4 Hz"));
}

void loop() {
  static uint32_t t = 0;
  static bool lit = false;
  if (millis() - t >= INTERVAL_MS) {
    t = millis();
    lit = !lit;
    digitalWrite(LED_PIN, lit ? LOW : HIGH);
    Serial.printf("t=%lu ms led=%s\n", (unsigned long)millis(), lit ? "on" : "off");
  }
  delay(10);
}
