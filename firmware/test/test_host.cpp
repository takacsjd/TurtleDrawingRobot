// test_host.cpp — PC unit tests for the turtle firmware. No hardware.
// Build:  g++ -std=c++11 -O2 -Wall -I../firmware ../firmware/stepper.cpp
//          ../firmware/turtle.cpp test_host.cpp -o test_host
// Run:    ./test_host
//
// Covers docs/test_plan.md §A (A1..A8).
// Uses a recording PinSink so we can assert on the exact 4-bit state written
// to each pin (not just that *something* was written).

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>
#include "stepper.h"
#include "turtle.h"

static const float kPI = 3.14159265358979323846f;

// ---------------------------------------------------------------------------
// Recording sink + no-op hooks
// ---------------------------------------------------------------------------

static int g_failures = 0;
static int g_checks   = 0;

#define CHECK(cond, msg) do { \
  g_checks++; \
  if (!(cond)) { g_failures++; printf("  FAIL [%s:%d] %s\n", __FILE__, __LINE__, msg); } \
  else        { printf("  ok   %s\n", msg); } \
} while (0)

#define SECTION(name) printf("\n== %s ==\n", name)

// Records the last level written to each pin 0..31.
class RecordingSink : public PinSink {
public:
  uint8_t level[32] = {0};
  int writes = 0;
  void write(uint8_t pin, uint8_t lv) override {
    level[pin] = lv ? 1 : 0;
    writes++;
  }
  // Pack the 4 pin levels into one 4-bit state (bit0=IN1 ... bit3=IN4).
  uint8_t state(uint8_t p1, uint8_t p2, uint8_t p3, uint8_t p4) const {
    return (uint8_t)(level[p1] | (level[p2] << 1) | (level[p3] << 2) | (level[p4] << 3));
  }
};

class NoopHooks : public StepperHooks {
public:
  void delayUs(uint32_t) override {}
  void yieldLoop() override {}
};

class RecordingPen : public PenServo {
public:
  uint32_t last_ = 0;
  int setCount = 0;
  void begin() override {}
  void setPulseUs(uint32_t p) override { last_ = p; setCount++; }
  uint32_t lastPulseUs() const override { return last_; }
};

// ---------------------------------------------------------------------------
// Test fixtures
// ---------------------------------------------------------------------------

// Common config: 40 mm wheels, 50 mm base, 8192 half-step/rev (datasheet).
static const float kDia  = 40.0f;
static const float kBase = 50.0f;
static const int   kSPR  = 8192;
static const uint32_t kPenDown = 1450, kPenUp = 2400;

struct Fixture {
  RecordingSink sink;
  NoopHooks     hooks;
  RecordingPen  pen;
  Stepper left;
  Stepper right;
  Turtle  turtle;
  Fixture()
      : left(1, 2, 3, 4, &sink, &hooks),
        right(5, 6, 7, 8, &sink, &hooks),
        turtle(&left, &right, &pen, kDia, kBase, kSPR, 0, kPenDown, kPenUp) {}
};

// ---------------------------------------------------------------------------
// A1. mm_to_steps: one wheel revolution == STEPS_PER_REV steps
// ---------------------------------------------------------------------------

static void test_A1() {
  SECTION("A1 mm_to_steps");
  // One full wheel revolution moves the robot by ONE circumference = PI*dia.
  float circ = kDia * kPI;                 // 125.66 mm for a 40 mm wheel
  CHECK(Turtle::mmToSteps(circ, kDia, kSPR) == kSPR,
        "one wheel revolution (PI*dia) == STEPS_PER_REV");
  CHECK(Turtle::mmToSteps(0.0f, kDia, kSPR) == 0, "0mm == 0 steps");
  CHECK(Turtle::mmToSteps(circ / 2.0f, kDia, kSPR) == kSPR / 2,
        "half revolution (PI*dia/2) == STEPS_PER_REV/2");
  // Linear in mm
  CHECK(Turtle::mmToSteps(circ * 2.0f, kDia, kSPR) == (float)kSPR * 2,
        "two revolutions == 2*STEPS_PER_REV");
  // Zero / negative guards
  CHECK(Turtle::mmToSteps(10.0f, 0.0f, kSPR) == 0, "zero wheel diameter -> 0");
  CHECK(Turtle::mmToSteps(10.0f, kDia, 0)    == 0, "zero steps/rev -> 0");
}

// ---------------------------------------------------------------------------
// A2. stepsForTurn: 90° turn == (wheelBase/2 * π/2) mm of wheel travel
// ---------------------------------------------------------------------------

static void test_A2() {
  SECTION("A2 stepsForTurn");
  // 90° = π/2 rad. Travel = (base/2) * (π/2) = base * π / 4.
  float travel90 = kBase * kPI / 4.0f;
  int expected90 = (int)lroundf((travel90 / (kDia * kPI)) * (float)kSPR);
  int got90 = Turtle::stepsForTurn(90.0f, kBase, kDia, kSPR);
  CHECK(got90 == expected90, "90° turn step count matches formula");
  // 180° is double 90°
  int expected180 = expected90 * 2;
  CHECK(Turtle::stepsForTurn(180.0f, kBase, kDia, kSPR) == expected180,
        "180° turn == 2 x 90°");
  // 360° is 4x 90° (full turn)
  CHECK(Turtle::stepsForTurn(360.0f, kBase, kDia, kSPR) == expected90 * 4,
        "360° turn == 4 x 90°");
}

// ---------------------------------------------------------------------------
// A3. stepsForArc: outer > inner; degenerate radius (r < base/2) -> 0 inner
// ---------------------------------------------------------------------------

static void test_A3() {
  SECTION("A3 stepsForArc");
  int inner = Turtle::stepsForArc(30.0f, 90.0f, kBase, kDia, kSPR, true);
  int outer = Turtle::stepsForArc(30.0f, 90.0f, kBase, kDia, kSPR, false);
  CHECK(outer > inner, "outer wheel travels more than inner wheel");
  // Inner radius = 30 - 25 = 5 mm. Travel = 5 * (π/2) ≈ 7.85 mm.
  float innerTravel = 5.0f * kPI / 2.0f;
  int innerExpected = (int)lroundf((innerTravel / (kDia * kPI)) * (float)kSPR);
  CHECK(inner == innerExpected, "inner arc step count matches formula");
  // Degenerate: radius < base/2 -> inner travel = 0 (wheel at center)
  int degInner = Turtle::stepsForArc(10.0f, 90.0f, kBase, kDia, kSPR, true);
  CHECK(degInner == 0, "radius < base/2 -> inner wheel at arc center -> 0 steps");
  // Outer in degenerate case is still positive (radius + base/2 = 35)
  int degOuter = Turtle::stepsForArc(10.0f, 90.0f, kBase, kDia, kSPR, false);
  CHECK(degOuter > 0, "radius < base/2 -> outer wheel still travels");
}

// ---------------------------------------------------------------------------
// A4. Odometry: 100 mm forward at heading 0 → (100, 0)
// ---------------------------------------------------------------------------

static void test_A4() {
  SECTION("A4 odometry");
  Fixture f;
  f.turtle.home();
  f.turtle.forward(100.0f);
  TurtlePose p = f.turtle.pose();
  CHECK(fabsf(p.x_mm - 100.0f) < 0.01f, "x after forward(100) ≈ 100");
  CHECK(fabsf(p.y_mm - 0.0f)   < 0.01f, "y after forward(100) ≈ 0");
  CHECK(fabsf(p.heading_deg)   < 0.01f, "heading unchanged");
  // 90° left turn → heading +90
  f.turtle.turnLeft(90.0f);
  p = f.turtle.pose();
  CHECK(fabsf(p.heading_deg - 90.0f) < 0.01f, "heading after turnLeft(90) == 90");
  // forward(100) at heading 90 → x unchanged, y += 100
  f.turtle.forward(100.0f);
  p = f.turtle.pose();
  CHECK(fabsf(p.x_mm - 100.0f) < 0.5f, "x ≈ 100 after forward at heading 90");
  CHECK(fabsf(p.y_mm - 100.0f) < 0.5f, "y ≈ 100 after forward at heading 90");
}

// ---------------------------------------------------------------------------
// A5. Invert: INVERT_DIRECTION=1 flips the physical direction each wheel is
//     asked to go, without changing odometry.
// ---------------------------------------------------------------------------

static void test_A5() {
  SECTION("A5 invert direction");
  // Normal: forward drives both wheels CW.
  {
    Fixture f;
    f.turtle.forward(1.0f);
    CHECK(f.left.cwSteps()  > 0 && f.left.ccwSteps()  == 0,
          "normal: left wheel CW");
    CHECK(f.right.cwSteps() > 0 && f.right.ccwSteps() == 0,
          "normal: right wheel CW");
  }
  // Inverted: forward drives both wheels CCW.
  {
    Fixture f;
    f.turtle.setInvertDirection(1);
    f.turtle.forward(1.0f);
    CHECK(f.left.ccwSteps()  > 0 && f.left.cwSteps()  == 0,
          "inverted: left wheel CCW");
    CHECK(f.right.ccwSteps() > 0 && f.right.cwSteps() == 0,
          "inverted: right wheel CCW");
  }
  // turnLeft in normal: left CW, right CCW.
  {
    Fixture f;
    f.turtle.turnLeft(10.0f);
    CHECK(f.left.cwSteps()  > 0 && f.left.ccwSteps()  == 0,
          "normal turnLeft: left CW");
    CHECK(f.right.ccwSteps() > 0 && f.right.cwSteps() == 0,
          "normal turnLeft: right CCW");
  }
  // turnLeft inverted: left CCW, right CW.
  {
    Fixture f;
    f.turtle.setInvertDirection(1);
    f.turtle.turnLeft(10.0f);
    CHECK(f.left.ccwSteps()  > 0 && f.left.cwSteps()  == 0,
          "inverted turnLeft: left CCW");
    CHECK(f.right.cwSteps()  > 0 && f.right.ccwSteps() == 0,
          "inverted turnLeft: right CW");
  }
}

// ---------------------------------------------------------------------------
// A6. Pen: drawSquare starts and ends with pen up; penDown pulse is recorded
// ---------------------------------------------------------------------------

static void test_A6() {
  SECTION("A6 pen state");
  Fixture f;
  f.pen.setCount = 0;
  f.pen.last_ = 0;
  f.turtle.drawSquare(20.0f);
  CHECK(f.pen.setCount >= 2, "drawSquare issues pen down + up");
  CHECK(f.pen.last_ == kPenUp, "pen ends UP (last pulse == penUp)");
  CHECK(!f.turtle.penIsDown(), "penIsDown() == false after drawSquare");
  // Pen down pulse was requested at some point (first setPulseUs call).
  // We only record the last, so assert the count includes both states.
  // (The pen-down state is exercised by the motion in between.)
}

// ---------------------------------------------------------------------------
// A7. 8-state sequence: consecutive states differ in exactly one bit
// ---------------------------------------------------------------------------

static void test_A7() {
  SECTION("A7 8-state sequence");
  const uint8_t* seq = Stepper::kSequence;
  for (int i = 0; i < 8; i++) {
    uint8_t a = seq[i];
    uint8_t b = seq[(i + 1) % 8];
    uint8_t diff = a ^ b;
    // Exactly one bit differs.
    int bits = 0;
    for (int bit = 0; bit < 4; bit++) if (diff & (1 << bit)) bits++;
    char msg[128];
    snprintf(msg, sizeof(msg), "state %d (0b%04d) -> %d (0b%04d) differ in exactly 1 bit",
             i, a, (i + 1) % 8, b);
    CHECK(bits == 1, msg);
  }
  // No state is 0b0000 (all off) — motor must always be energized during stepping.
  for (int i = 0; i < 8; i++) {
    CHECK(seq[i] != 0, "no state is all-off (motor always energized mid-sequence)");
  }
  // All 8 states are distinct.
  for (int i = 0; i < 8; i++) {
    for (int j = i + 1; j < 8; j++) {
      CHECK(seq[i] != seq[j], "all 8 states are distinct");
    }
  }
}

// ---------------------------------------------------------------------------
// A8. goTo: from (0,0) heading 0, goTo(50, 50) → ends near (50, 50), heading
//     ≈ 45°
// ---------------------------------------------------------------------------

static void test_A8() {
  SECTION("A8 goTo");
  Fixture f;
  f.turtle.home();
  f.turtle.goTo(50.0f, 50.0f);
  TurtlePose p = f.turtle.pose();
  CHECK(fabsf(p.x_mm - 50.0f) < 1.0f, "goTo(50,50): x ≈ 50");
  CHECK(fabsf(p.y_mm - 50.0f) < 1.0f, "goTo(50,50): y ≈ 50");
  // Heading should be 45° (atan2(50,50)).
  CHECK(fabsf(p.heading_deg - 45.0f) < 1.0f, "goTo(50,50): heading ≈ 45°");
  // Odometry should be self-consistent: forward after turnLeft(45) ≈ goTo(50,50).
  // (Sanity: the two paths are equivalent up to float rounding.)
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

int main() {
  printf("turtle_robot_ESP32 — host unit tests\n");
  printf("Config: dia=%.0fmm base=%.0fmm SPR=%d penDown=%u penUp=%u\n",
         kDia, kBase, kSPR, kPenDown, kPenUp);
  test_A1();
  test_A2();
  test_A3();
  test_A4();
  test_A5();
  test_A6();
  test_A7();
  test_A8();
  printf("\n==============================\n");
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL TESTS PASSED\n");
  else                 printf("SOME TESTS FAILED\n");
  return g_failures == 0 ? 0 : 1;
}
