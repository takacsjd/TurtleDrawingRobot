#pragma once
// Turtle — motion math, odometry, drawing primitives.
// Pure logic: talks to the two Steppers (which own the GPIOs) and a PenServo
// interface. No direct hardware access, so this is unit-testable on a PC
// (test/test_host.cpp). All calibration constants are constructor parameters
// so the host build can override them freely in tests.

#include <stdint.h>
#include "stepper.h"

// Pen servo abstraction. Device: LEDC 50 Hz PWM. Host: record calls.
class PenServo {
public:
  virtual ~PenServo() {}
  virtual void begin() = 0;
  virtual void setPulseUs(uint32_t pulse_us) = 0;
  virtual uint32_t lastPulseUs() const = 0;
};

struct TurtlePose {
  float x_mm = 0.0f;
  float y_mm = 0.0f;
  float heading_deg = 0.0f;   // 0 = +X, positive = left (CCW), kept in -180..180
};

class Turtle {
public:
  Turtle(Stepper* left, Stepper* right, PenServo* pen,
         float wheelDiameterMm, float wheelBaseMm,
         int stepsPerRev, int invertDirection,
         uint32_t penDownPulseUs, uint32_t penUpPulseUs);

  // --- Pure math (static; unit-testable without instances) ---
  static float mmToSteps(float mm, float wheelDiameterMm, int stepsPerRev);
  static int stepsForTurn(float deg, float wheelBaseMm, float wheelDiameterMm,
                          int stepsPerRev);
  static int stepsForArc(float radiusMm, float deg, float wheelBaseMm,
                         float wheelDiameterMm, int stepsPerRev, bool inner);

  // --- Motion (drives steppers, updates odometry) ---
  void forward(float mm);
  void backward(float mm);
  void turnLeft(float deg);    // in-place pivot about center
  void turnRight(float deg);
  void arcLeft(float radiusMm, float deg);   // differential
  void arcRight(float radiusMm, float deg);
  void goTo(float xMm, float yMm);

  // --- Pen ---
  void penUp();
  void penDown();
  bool penIsDown() const { return penDown_; }

  // --- Primitives (pen down, then back up) ---
  void drawSquare(float sideMm);
  void drawCircle(float radiusMm);
  void drawPolygon(int n, float sideMm);

  // --- State ---
  void home();                  // odometry reset only, no motion
  TurtlePose pose() const { return pose_; }

  // Runtime calibration knobs (console `w` / `wb` / `invert`).
  void setWheelDiameterMm(float v) { wheelDiameterMm_ = v; }
  void setWheelBaseMm(float v) { wheelBaseMm_ = v; }
  void setInvertDirection(int v) { invert_ = v; }

  // Read-back of live config (for host test assertions).
  int stepsPerRev() const { return stepsPerRev_; }
  float wheelDiameterMm() const { return wheelDiameterMm_; }
  float wheelBaseMm() const { return wheelBaseMm_; }
  int invert() const { return invert_; }
  uint32_t penDownPulse() const { return penDownPulse_; }
  uint32_t penUpPulse() const { return penUpPulse_; }

private:
  void driveStraight(int steps, bool leftCw);
  void driveTurn(int steps, bool turnLeft);
  void driveArc(int innerSteps, int outerSteps, bool leftIsInner);
  void normalizeHeading();

  Stepper* left_;
  Stepper* right_;
  PenServo* pen_;
  float wheelDiameterMm_;
  float wheelBaseMm_;
  int stepsPerRev_;
  int invert_;
  uint32_t penDownPulse_;
  uint32_t penUpPulse_;
  bool penDown_ = false;
  TurtlePose pose_;
};
