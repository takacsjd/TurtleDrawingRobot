#include "stepper.h"

const uint8_t Stepper::kSequence[8] = {
  0b0001,  // 0: IN1
  0b0011,  // 1: IN1 + IN2
  0b0010,  // 2: IN2
  0b0110,  // 3: IN2 + IN3
  0b0100,  // 4: IN3
  0b1100,  // 5: IN3 + IN4
  0b1000,  // 6: IN4
  0b1001,  // 7: IN4 + IN1
};

Stepper::Stepper(uint8_t in1, uint8_t in2, uint8_t in3, uint8_t in4,
                 PinSink* sink, StepperHooks* hooks)
    : pin_{in1, in2, in3, in4}, sink_(sink), hooks_(hooks) {}

void Stepper::begin() {
  if (sink_) {
    for (int i = 0; i < 4; i++) sink_->write(pin_[i], 0);
  }
  idx_ = 0;
}

void Stepper::writeState() const {
  if (!sink_) return;
  uint8_t s = kSequence[idx_];
  for (int i = 0; i < 4; i++) sink_->write(pin_[i], (s >> i) & 1);
}

void Stepper::step(bool cw) {
  idx_ = cw ? (uint8_t)((idx_ + 1) & 7) : (uint8_t)((idx_ + 7) & 7);
  writeState();
  if (cw) cw_++; else ccw_++;
  sinceYield_++;
  if (hooks_) {
    hooks_->delayUs(delayUs_);
    if (sinceYield_ >= 64) {
      sinceYield_ = 0;
      hooks_->yieldLoop();
    }
  }
}

void Stepper::release() {
  idx_ = 0;
  writeState();
}
