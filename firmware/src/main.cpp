// turtle_robot_ESP32.ino — ESP32-C3 device entry point.
// Thin wrapper: wires the real hardware (GPIO, LEDC pen servo) into the
// testable Turtle class, and exposes a serial console for calibration.
//
// Console (115200 baud):
//   f <mm>     forward <mm>
//   b <mm>     backward <mm>
//   l <deg>    turn left <deg>
//   r <deg>    turn right <deg>
//   sq <mm>    draw square <mm>
//   circ <mm>  draw circle radius <mm>
//   poly <n> <mm>  draw regular polygon
//   pen up|down
//   w <mm>     set wheel diameter (calibration)
//   wb <mm>    set wheel base (calibration)
//   invert     swap wheel directions
//   pose       print odometry
//   home       reset odometry
//   help       this list
//
// All motion code is in turtle.cpp / stepper.cpp — this file is hardware glue.

#include <Arduino.h>
#include "config.h"
#include "stepper.h"
#include "turtle.h"

// --- Real PenServo: 50 Hz PWM, 544..2400 µs window (PIN_SERVO, see config.h)
class LedsPenServo : public PenServo {
public:
  void begin() override {
    ledcAttach(PIN_SERVO, 50, 14);  // 50 Hz, 14-bit resolution
  }
  void setPulseUs(uint32_t pulse_us) override {
    last_ = pulse_us;
    uint32_t duty = (pulse_us * (1UL << 14)) / 20000;  // 20 ms period
    ledcWrite(PIN_SERVO, duty);
  }
  uint32_t lastPulseUs() const override {
    return last_;
  }
  // Non-virtual helper for host tests (records the last pulse requested).
  uint32_t last_;
};

// Hardware hook implementation (StepperHooks is an abstract class).
class HwHooks : public StepperHooks {
public:
  void delayUs(uint32_t us) override { delayMicroseconds(us); }
  void yieldLoop() override { yield(); }
};

// GPIO sink: drives real pins via Arduino digitalWrite.
class HwSink : public PinSink {
public:
  void write(uint8_t pin, uint8_t level) override { digitalWrite(pin, level); }
};

static HwSink g_sink;
static HwHooks g_hooks;
static LedsPenServo g_pen;
static Stepper g_left (PIN_L_IN1, PIN_L_IN2, PIN_L_IN3, PIN_L_IN4, &g_sink, &g_hooks);
static Stepper g_right(PIN_R_IN1, PIN_R_IN2, PIN_R_IN3, PIN_R_IN4, &g_sink, &g_hooks);

static Turtle g_turtle(&g_left, &g_right, &g_pen,
                       WHEEL_DIAMETER_MM, WHEEL_BASE_MM,
                       STEPS_PER_REV, INVERT_DIRECTION,
                       PEN_DOWN_PULSE_US, PEN_UP_PULSE_US);

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F("turtle_robot_ESP32 ready. 'help' for commands."));
  g_left.begin();
  g_right.begin();
  g_pen.begin();
  g_turtle.penUp();
}

static int parseFloat(String s, float* out) {
  if (s.length() == 0) return -1;
  *out = s.toFloat();
  return 0;
}

static void printPose() {
  TurtlePose p = g_turtle.pose();
  Serial.printf("pose: x=%.2f y=%.2f heading=%.2f pen=%s\n",
                p.x_mm, p.y_mm, p.heading_deg,
                g_turtle.penIsDown() ? "down" : "up");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String arg = sp < 0 ? String() : line.substring(sp + 1);
  cmd.toLowerCase();

  if (cmd == "help") {
    Serial.println(F(
      "f <mm> | b <mm> | l <deg> | r <deg>\n"
      "sq <mm> | circ <mm> | poly <n> <mm>\n"
      "pen up|down | pose | home\n"
      "w <mm> | wb <mm> | invert"));
  } else if (cmd == "f") { float v; if (parseFloat(arg, &v) == 0) g_turtle.forward(v); }
  else if (cmd == "b") { float v; if (parseFloat(arg, &v) == 0) g_turtle.backward(v); }
  else if (cmd == "l") { float v; if (parseFloat(arg, &v) == 0) g_turtle.turnLeft(v); }
  else if (cmd == "r") { float v; if (parseFloat(arg, &v) == 0) g_turtle.turnRight(v); }
  else if (cmd == "sq") { float v; if (parseFloat(arg, &v) == 0) g_turtle.drawSquare(v); }
  else if (cmd == "circ") { float v; if (parseFloat(arg, &v) == 0) g_turtle.drawCircle(v); }
  else if (cmd == "poly") {
    int sp2 = arg.indexOf(' ');
    if (sp2 > 0) {
      int n = (int)arg.substring(0, sp2).toInt();
      float v; if (parseFloat(arg.substring(sp2 + 1), &v) == 0) g_turtle.drawPolygon(n, v);
    }
  }
  else if (cmd == "pen") {
    String p = arg;
    p.trim();
    p.toLowerCase();
    if (p == "up") g_turtle.penUp();
    else if (p == "down") g_turtle.penDown();
  }
  else if (cmd == "pose") { printPose(); }
  else if (cmd == "home") { g_turtle.home(); Serial.println("home"); }
  else if (cmd == "w") { float v; if (parseFloat(arg, &v) == 0) { g_turtle.setWheelDiameterMm(v); Serial.printf("wheel_diameter=%d mm\n", (int)v); } }
  else if (cmd == "wb") { float v; if (parseFloat(arg, &v) == 0) { g_turtle.setWheelBaseMm(v); Serial.printf("wheel_base=%d mm\n", (int)v); } }
  else if (cmd == "invert") {
    int cur = g_turtle.invert();
    g_turtle.setInvertDirection(cur ? 0 : 1);
    Serial.printf("invert=%d\n", g_turtle.invert());
  }
  else {
    Serial.printf("unknown cmd '%s'. 'help' for list.\n", cmd.c_str());
  }
}
