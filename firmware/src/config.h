#pragma once
// ============================================================================
// config.h — ALL constants for the Turtle Robot ESP32-C3. Zero logic.
// Spec: docs/firmware_spec.md  |  Hardware: docs/spec_spec.json
// Datasheet (28BYJ-48): docs/stepd-01-data-sheet-1143075.pdf
// ============================================================================

#include <stdint.h>

// ---------------------------------------------------------------------------
// Pin assignments (single source of truth). Do NOT re-map without a note:
//   * PIN_R_IN4 = GPIO18 = USB D-  : driving it disables USB-Serial-JTAG
//     flashing/monitor. Spec accepts this trade-off (flash via UART0 first).
//   * PIN_L_IN3 = GPIO2  = STRAPPING pin (SPI-boot). Requires a 10k pull-up
//     to 3.3V in hardware to guarantee boot; used here as a normal output.
// ---------------------------------------------------------------------------
#define PIN_R_IN1 6
#define PIN_R_IN2 7
#define PIN_R_IN3 10
#define PIN_R_IN4 18   // WARN: USB D-

#define PIN_L_IN1 0
#define PIN_L_IN2 1
#define PIN_L_IN3 2    // WARN: strapping pin — 10k pull-up to 3V3 required
#define PIN_L_IN4 3

#define PIN_SERVO 4    // LEDC PWM, 50 Hz

// ---------------------------------------------------------------------------
// Calibration (tune per test_plan.md section C, then commit back here)
// ---------------------------------------------------------------------------
#define WHEEL_DIAMETER_MM  40.0f   // MUST MEASURE: tape around contact point / PI
#define WHEEL_BASE_MM      80.0f   // MUST MEASURE: center-to-center of drive wheels
#define STEPS_PER_REV      8192    // half-step: 5.625 deg stride = 64/elec-rev x 64:1 x 2
#define STEP_DELAY_US      2000    // us/step; 500 steps/s, conservative (datasheet 1000 Hz no-load max)
#define INVERT_DIRECTION   0      // 0 normal; 1 if robot drives backward / turns wrong way

// Pen servo (SG90), 50 Hz: 544us = 0deg, 2400us = 180deg
#define PEN_DOWN_PULSE_US  1450
#define PEN_UP_PULSE_US    2400
#define SERVO_HZ           50
