#include "turtle.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float rad(float deg) { return deg * (float)M_PI / 180.0f; }

Turtle::Turtle(Stepper* left, Stepper* right, PenServo* pen,
               float wheelDiameterMm, float wheelBaseMm,
               int stepsPerRev, int invertDirection,
               uint32_t penDownPulseUs, uint32_t penUpPulseUs)
    : left_(left), right_(right), pen_(pen),
      wheelDiameterMm_(wheelDiameterMm), wheelBaseMm_(wheelBaseMm),
      stepsPerRev_(stepsPerRev), invert_(invertDirection),
      penDownPulse_(penDownPulseUs), penUpPulse_(penUpPulseUs) {}

// ---------------------------------------------------------------------------
// Pure math
// ---------------------------------------------------------------------------

float Turtle::mmToSteps(float mm, float wheelDiameterMm, int stepsPerRev) {
  if (wheelDiameterMm <= 0.0f || stepsPerRev <= 0) return 0.0f;
  float circumference = wheelDiameterMm * (float)M_PI;
  return roundf((mm / circumference) * (float)stepsPerRev);
}

int Turtle::stepsForTurn(float deg, float wheelBaseMm, float wheelDiameterMm,
                         int stepsPerRev) {
  // In-place pivot: each wheel travels (wheelBase/2) * radians.
  float travelMm = wheelBaseMm * 0.5f * rad(deg);
  return (int)mmToSteps(travelMm, wheelDiameterMm, stepsPerRev);
}

int Turtle::stepsForArc(float radiusMm, float deg, float wheelBaseMm,
                        float wheelDiameterMm, int stepsPerRev, bool inner) {
  // Wheel travel radius = arc radius -/+ wheelBase/2.
  float r = inner ? (radiusMm - wheelBaseMm * 0.5f)
                  : (radiusMm + wheelBaseMm * 0.5f);
  if (r < 0.0f) r = 0.0f;  // degenerate: wheel at arc center -> no travel
  float travelMm = r * rad(deg);
  return (int)mmToSteps(travelMm, wheelDiameterMm, stepsPerRev);
}

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------

void Turtle::driveStraight(int steps, bool leftCw) {
  if (steps < 0) steps = -steps;
  for (int i = 0; i < steps; i++) {
    left_->step(leftCw);
    right_->step(leftCw);
  }
}

void Turtle::driveTurn(int steps, bool turnLeft) {
  if (steps < 0) steps = -steps;
  // turnLeft: left wheel forward (CW), right wheel backward (CCW).
  // INVERT_DIRECTION swaps which physical way each wheel is asked to go.
  bool leftCw = turnLeft;
  if (invert_) leftCw = !leftCw;
  for (int i = 0; i < steps; i++) {
    left_->step(leftCw);
    right_->step(!leftCw);
  }
}

void Turtle::driveArc(int innerSteps, int outerSteps, bool leftIsInner) {
  if (innerSteps < 0) innerSteps = -innerSteps;
  if (outerSteps < 0) outerSteps = -outerSteps;
  // Both wheels same physical direction; the outer wheel travels more.
  bool leftCw = true;  // arcLeft = both wheels turn left physically.
  if (invert_) leftCw = !leftCw;
  int li = 0, ri = 0;
  int leftTarget = leftIsInner ? innerSteps : outerSteps;
  int rightTarget = leftIsInner ? outerSteps : innerSteps;
  while (li < leftTarget || ri < rightTarget) {
    if (li < leftTarget) { left_->step(leftCw); li++; }
    if (ri < rightTarget) { right_->step(leftCw); ri++; }
  }
}

void Turtle::forward(float mm) {
  if (mm == 0.0f) return;
  float h = rad(pose_.heading_deg);
  int steps = (int)mmToSteps(mm, wheelDiameterMm_, stepsPerRev_);
  pose_.x_mm += cosf(h) * mm;
  pose_.y_mm += sinf(h) * mm;
  bool cw = true;
  if (invert_) cw = !cw;
  driveStraight(steps, cw);
}

void Turtle::backward(float mm) {
  if (mm == 0.0f) return;
  float h = rad(pose_.heading_deg);
  int steps = (int)mmToSteps(mm, wheelDiameterMm_, stepsPerRev_);
  pose_.x_mm -= cosf(h) * mm;
  pose_.y_mm -= sinf(h) * mm;
  bool cw = false;
  if (invert_) cw = !cw;
  driveStraight(steps, cw);
}

void Turtle::turnLeft(float deg) {
  if (deg == 0.0f) return;
  int steps = stepsForTurn(deg, wheelBaseMm_, wheelDiameterMm_, stepsPerRev_);
  driveTurn(steps, /*turnLeft=*/true);
  pose_.heading_deg += deg;
  normalizeHeading();
}

void Turtle::turnRight(float deg) {
  if (deg == 0.0f) return;
  int steps = stepsForTurn(deg, wheelBaseMm_, wheelDiameterMm_, stepsPerRev_);
  driveTurn(steps, /*turnLeft=*/false);
  pose_.heading_deg -= deg;
  normalizeHeading();
}

void Turtle::arcLeft(float radiusMm, float deg) {
  if (deg == 0.0f) return;
  int inner = stepsForArc(radiusMm, deg, wheelBaseMm_, wheelDiameterMm_,
                          stepsPerRev_, true);
  int outer = stepsForArc(radiusMm, deg, wheelBaseMm_, wheelDiameterMm_,
                          stepsPerRev_, false);
  driveArc(inner, outer, /*leftIsInner=*/true);
  pose_.heading_deg += deg;
  normalizeHeading();
}

void Turtle::arcRight(float radiusMm, float deg) {
  if (deg == 0.0f) return;
  int inner = stepsForArc(radiusMm, deg, wheelBaseMm_, wheelDiameterMm_,
                          stepsPerRev_, true);
  int outer = stepsForArc(radiusMm, deg, wheelBaseMm_, wheelDiameterMm_,
                          stepsPerRev_, false);
  driveArc(inner, outer, /*leftIsInner=*/false);
  pose_.heading_deg -= deg;
  normalizeHeading();
}

void Turtle::goTo(float xMm, float yMm) {
  float targetHeading =
      atan2f(yMm - pose_.y_mm, xMm - pose_.x_mm) * 180.0f / (float)M_PI;
  float d = targetHeading - pose_.heading_deg;
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  if (d >= 0.0f) turnLeft(d);
  else turnRight(-d);
  float dist = sqrtf((xMm - pose_.x_mm) * (xMm - pose_.x_mm) +
                     (yMm - pose_.y_mm) * (yMm - pose_.y_mm));
  if (dist > 0.01f) forward(dist);
}

// ---------------------------------------------------------------------------
// Pen
// ---------------------------------------------------------------------------

void Turtle::penUp() {
  if (pen_) pen_->setPulseUs(penUpPulse_);
  penDown_ = false;
}

void Turtle::penDown() {
  if (pen_) pen_->setPulseUs(penDownPulse_);
  penDown_ = true;
}

// ---------------------------------------------------------------------------
// Primitives
// ---------------------------------------------------------------------------

void Turtle::drawSquare(float sideMm) {
  penDown();
  for (int i = 0; i < 4; i++) {
    forward(sideMm);
    turnLeft(90.0f);
  }
  penUp();
}

void Turtle::drawCircle(float radiusMm) {
  penDown();
  arcLeft(radiusMm, 360.0f);
  penUp();
}

void Turtle::drawPolygon(int n, float sideMm) {
  if (n < 3) n = 3;
  penDown();
  float exterior = 360.0f / (float)n;
  for (int i = 0; i < n; i++) {
    forward(sideMm);
    turnLeft(exterior);
  }
  penUp();
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

void Turtle::home() { pose_ = TurtlePose(); }

void Turtle::normalizeHeading() {
  while (pose_.heading_deg > 180.0f) pose_.heading_deg -= 360.0f;
  while (pose_.heading_deg < -180.0f) pose_.heading_deg += 360.0f;
}
