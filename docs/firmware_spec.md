# Turtle Robot ESP32-C3 — Firmware Functional Spec (v1)

> For the coding agent. This spec is self-contained: it does not require opening the `.xlsx`.
> Hardware truth source: `docs/spec_spec.json` (BOM / Pin Map / Connections / Calibration / Power).
> Deliverable: an Arduino sketch in `firmware/` that compiles for **ESP32-C3** and drives the
> two-wheeled differential turtle pen-plotter (2x 28BYJ-48 + 1x SG90 pen servo).

## 0. Non-negotiables (from hardware spec)

- **MCU:** ESP32-C3 (RISC-V, 160 MHz). Target board in `platformio`/`arduino-cli`: `esp32c3`.
- **Steppers:** 2x 28BYJ-48 (5 V, 4-phase unipolar, 5.625° stride, 64:1 gearbox, 50 Ω/ph, 100 Hz rated).
  Datasheet: `docs/stepd-01-data-sheet-1143075.pdf`. Driven via ULN2003A darlington boards.
- **Servo:** SG90, 50 Hz PWM, pen up/down.
- **Two pin warnings (must not be "fixed" by re-mapping without a note):**
  - `GPIO18` = RIGHT motor IN4 = **USB D-**. Driving it disables USB-Serial-JTAG flashing.
    Keep it (spec accepts the trade-off). Document in `config.h` comments.
  - `GPIO2` = LEFT motor IN3 = **strapping pin** (SPI-boot). Add a `10kΩ` pull-up to 3.3 V in
    hardware; in firmware just use it as a normal output. Note boot-flakiness mitigation.
- Servo and ULN boards are powered from the **5 V rail**, never the 3 V3 pin.
- Star ground at the 5 V supply (hardware concern, not firmware, but keep it in mind for
  brown-out symptoms during testing).

## 1. Pin assignments (single source of truth — put in `config.h`)

| Signal        | GPIO  | Note                                   |
|---------------|-------|----------------------------------------|
| R_IN1         | 6     | Black wire                             |
| R_IN2         | 7     | Pink wire                              |
| R_IN3         | 10    | Yellow wire                            |
| R_IN4         | 18    | Orange wire, ⚠ USB D-                  |
| L_IN1         | 0     | Black wire                             |
| L_IN2         | 1     | Pink wire                              |
| L_IN3         | 2     | Yellow wire, ⚠ strapping (pull-up HW)  |
| L_IN4         | 3     | Orange wire                            |
| SERVO         | 4     | LEDC PWM, 50 Hz                        |

## 2. Architecture (files to create in `firmware/`)

```
firmware/
  turtle_robot_ESP32.ino   # setup(), loop(), serial console dispatch
  config.h                 # ALL constants: pins, calibration, defaults (no logic)
  stepper.h / stepper.cpp  # 28BYJ-48 half-step driver class (per motor)
  turtle.h  / turtle.cpp   # motion math + turtle state + drawing primitives
```

Design intent:
- **`config.h`** — pure `#define`/`constexpr` values. Zero logic. Every calibration knob lives here.
- **`stepper.cpp`** — stateful hardware driver. Owns the 4 GPIOs + current step index.
  No turtle math in here.
- **`turtle.cpp`** — pure motion math + odometry + primitives. **Must not touch GPIOs directly**;
  it calls `stepper.step(dir)`. This is what makes it unit-testable on a PC.

## 3. Stepper driver (28BYJ-48 half-step)

- **Half-stepping** (8 states) for smoothness + holding torque. `STEPS_PER_REV = 8192` (half-step);
  4096 (full-step). Derived from the datasheet: 5.625° stride → 64 steps/electrical-rev × 64:1
  gearbox = **4096 full-step**, ×2 = **8192 half-step** per output-shaft revolution.
- Standard 8-state sequence (each step changes exactly one winding; index 0..7, wraps):

  | idx | IN1 | IN2 | IN3 | IN4 |
  |-----|-----|-----|-----|-----|
  | 0   |  1  |  0  |  0  |  0  |
  | 1   |  1  |  1  |  0  |  0  |
  | 2   |  0  |  1  |  0  |  0  |
  | 3   |  0  |  1  |  1  |  0  |
  | 4   |  0  |  0  |  1  |  0  |
  | 5   |  0  |  0  |  1  |  1  |
  | 6   |  0  |  0  |  0  |  1  |
  | 7   |  1  |  0  |  0  |  1  |

- **API (per `Stepper` instance):**
  - `Stepper(uint8_t in1, in2, in3, in4)` — pin constructor.
  - `void begin()` — pins `OUTPUT`, all LOW (motor de-energized, safe at power-up).
  - `void step(bool cw)` — advance exactly one half-step in the requested direction.
    `cw=true` → `idx = (idx+1) & 7`; `cw=false` → `idx = (idx-1+8) & 8`. Write the 4 pins from the table.
  - `void release()` — all 4 pins LOW.
  - `uint8_t stepIndex() const` — for tests.
- **Direction:** physical CW vs CCW is winding-dependent. Expose `INVERT_DIRECTION` in `config.h`
  (`0`/`1`) that the *turtle* layer uses to decide which physical `cw` to request, so the driver
  stays direction-agnostic. Do NOT hardcode inversion inside `stepper.cpp`.
- **Timing:** v1 uses blocking `delayMicroseconds(STEP_DELAY_US)` between steps (simple, reliable,
 matches Adafruit stepper approach). `STEP_DELAY_US` default `2000` (500 steps/s ≈ 3.7 RPM at
 8192 half-steps/rev). Datasheet: pull-in >600 Hz, pull-out >1000 Hz **no-load** — 1000 µs
 (1000 steps/s) is the no-load ceiling, so default conservative for two loaded motors.
  Call `yield()` every 64 steps so Wi-Fi/serial stay alive.
  (Non-blocking/timer stepping is a **v2** option — do not implement in v1.)

## 4. Turtle layer (pure math + odometry + primitives)

### 4.1 Calibration constants (in `config.h`, all `float`/`int`)
```
WHEEL_DIAMETER_MM   40.0f    // ⚠ MUST be measured (tape around contact point / PI). Primary knob.
WHEEL_BASE_MM       80.0f    // ⚠ MUST be measured (center-to-center of drive wheels). Corner knob.
STEPS_PER_REV       8192     // half-step (datasheet 64/rev x 64:1 x 2). Use 4096 for full-step.
STEP_DELAY_US       2000     // µs/step. 500 steps/s, conservative for 2 loaded motors (datasheet 1000 Hz no-load max)
INVERT_DIRECTION    0        // 0 normal, 1 if robot drives backward / turns wrong way
PEN_DOWN_PULSE_US   1450
PEN_UP_PULSE_US     2400
SERVO_HZ            50
```

### 4.2 Pure math functions (must be free of hardware — unit-testable)
```
float   mm_to_steps(float mm)
  = roundf(mm / (WHEEL_DIAMETER_MM * PI) * STEPS_PER_REV)

float   steps_for_arc(float radius_mm, float deg)
  // distance one wheel travels on an arc of radius r swept by deg (radians internally)

// In-place turn by `deg` (pivot about center): each wheel travels WHEEL_BASE/2 * rad
int     steps_for_turn(float deg)
  = mm_to_steps(WHEEL_BASE_MM * 0.5f * deg * PI / 180.0f)
```

### 4.3 Odometry state (no encoders — dead reckoning)
```
struct TurtlePose { float x_mm, y_mm; float heading_deg; };
// heading 0 = +X axis, positive = left turn (CCW), range -360..360 normalized.
```
- `forward(mm)`: `x += cos(h)*mm; y += sin(h)*mm;` then step **both** wheels `mm_to_steps(mm)`,
  same physical direction.
- `backward(mm)`: same, opposite physical direction.
- `turnLeft(deg)` / `turnRight(deg)`: in-place pivot. `turnLeft` → left wheel CW, right wheel CCW
  (i.e. opposite physical directions), each `steps_for_turn(deg)`. Update `heading`.
  **Apply `INVERT_DIRECTION`** here: if set, swap which physical direction each wheel gets.
- `arcLeft(radius_mm, deg)` / `arcRight(radius_mm, deg)`: differential. Inner wheel radius
  `r - WHEEL_BASE/2`, outer `r + WHEEL_BASE/2`. Both wheels step their own arc distances, same
  physical direction. Update `heading`.
- `goto(x, y)`: compute target heading, `turnLeft/right` to it, then `forward(dist)`. (v1: no path
  smoothing, acceptable.)
- `home()`: reset pose to `(0,0,0)`. Does **not** physically move the robot (odometry reset only).
- `pose()` accessor for the console.

### 4.4 Drawing primitives
```
penUp()   // servo → PEN_UP_PULSE_US
penDown() // servo → PEN_DOWN_PULSE_US
drawSquare(side_mm)   // 4x forward(side) + turnLeft(90), pen down
drawCircle(radius_mm) // arc: 360 deg, differential, pen down
drawPolygon(n, side_mm) // n x forward(side) + turnLeft(360/n)
```

### 4.5 Pen servo (hardware, in a thin wrapper)
- Use **LEDC** on `SERVO` pin, `SERVO_HZ`, 10-bit or 16-bit resolution.
- Map `PULSE_US` → duty: `duty = pulse_us / (1_000_000 / SERVO_HZ)` normalized to the LEDC max.
  (50 Hz period = 20000 µs; a 1450 µs pulse = 7.25 % duty.)
- On `setup()`: servo at **PEN_UP** (safe).

## 5. Power-up behavior (v1)
1. `Serial.begin(115200)` (UART0, GPIO21/20 — NOT the USB pins).
2. `stepperR.begin(); stepperL.begin();` (all de-energized).
3. `servo.begin(); penUp();`
4. Print banner: model, calibration constants in effect, then `help`.
5. Enter console loop.

## 6. Serial console (115200 baud, line-based, `\n`-terminated)
Commands (case-insensitive, whitespace-split, `help` lists all):
```
help                 list commands
f <mm>               forward
b <mm>               backward
tl <deg>             turn left (pivot)
tr <deg>             turn right (pivot)
al <r> <deg>         arc left   (radius mm, sweep deg)
ar <r> <deg>         arc right
up                   pen up
down                 pen down
sq <mm>              draw square (pen down, 4 sides)
circle <r>           draw circle (pen down)
poly <n> <mm>        draw n-gon (pen down)
goto <x> <y>         move to mm coordinate (pen stays as-is)
home                 reset odometry to (0,0,0)
pos                  print x,y,heading
reset                alias of home
spd <us>             set STEP_DELAY_US at runtime (500..4000)
w <mm>               set WHEEL_DIAMETER_MM at runtime
wb <mm>              set WHEEL_BASE_MM at runtime
invert               toggle INVERT_DIRECTION
```
- After every motion/pen command, echo the new pose: `x=.. y=.. h=.. pen=UP/DOWN`.
- Unknown command / bad number → print `ERR <reason>`, do not move.
- The console must keep responding between commands (blocking stepping only blocks *during* a move).

## 7. Out of scope for v1 (do NOT build)
- Wi-Fi / BLE command server, web UI, streaming.
- Non-blocking / ISR-stepped motion, motion planner, S-curve.
- Encoders / closed-loop position, odometry correction.
- Multiple pens, color switching, pressure.
- Deep-sleep / power management.
- EEPROM persistence of calibration (v1 reads `config.h`; runtime `spd/w/wb` are session-only).

## 8. Definition of done
- Compiles cleanly for `esp32c3` (arduino-cli or PlatformIO), no warnings on the driver/math.
- All **Host Unit Tests** in `test_plan.md §A` pass under `g++` on a PC (math + sequence).
- On-device serial smoke tests in `test_plan.md §B` pass (no paper).
- 20 cm square in `test_plan.md §C` comes out square after calibration tuning.
- `config.h` documents every calibration knob and the two pin warnings.
