#pragma once
// Stepper — 28BYJ-48 half-step driver (4 GPIOs via ULN2003A).
// Direction-agnostic: it only knows CW/CCW per its own winding; the turtle
// layer decides physical direction (and applies INVERT_DIRECTION).
// Hardware is injected (PinSink, delay, yield) so this compiles on a PC for
// unit testing with a recording sink (see test/test_host.cpp).

#include <stdint.h>

// Abstraction over "write a GPIO" so host tests can record instead of driving.
struct PinSink {
  virtual ~PinSink() {}
  virtual void write(uint8_t pin, uint8_t level) = 0;
};

// Abstraction over delay/yield (Arduino on device, no-op on host).
struct StepperHooks {
  virtual ~StepperHooks() {}
  virtual void delayUs(uint32_t us) = 0;
  virtual void yieldLoop() = 0;
};

class Stepper {
public:
  // 8 half-step states. bits: IN1 IN2 IN3 IN4 (bit0=IN1, bit3=IN4).
  // Each consecutive pair (incl. 7->0 wrap) differs by exactly one winding.
  static const uint8_t kSequence[8];

  Stepper(uint8_t pin_in1, uint8_t pin_in2, uint8_t pin_in3, uint8_t pin_in4,
          PinSink* sink, StepperHooks* hooks = nullptr);

  // Configure pins as outputs, de-energized. Safe at power-up.
  void begin();

  // Advance exactly one half-step. cw = true: idx+1, false: idx-1 (mod 8).
  void step(bool cw);

  // De-energize motor (all pins LOW).
  void release();

  // Per-step delay (us). Set at runtime via console `spd`.
  void setDelayUs(uint32_t us) { delayUs_ = us; }
  uint32_t delayUs() const { return delayUs_; }

  uint8_t stepIndex() const { return idx_; }

  // Direction counters (useful for odometry + host tests, e.g. A5 inversion).
  int cwSteps() const { return cw_; }
  int ccwSteps() const { return ccw_; }
  int totalSteps() const { return cw_ + ccw_; }

private:
  void writeState() const;

  uint8_t pin_[4];
  PinSink* sink_;
  StepperHooks* hooks_;
  uint8_t idx_ = 0;
  uint32_t delayUs_ = 2000;
  uint32_t sinceYield_ = 0;
  int cw_ = 0;
  int ccw_ = 0;
};
