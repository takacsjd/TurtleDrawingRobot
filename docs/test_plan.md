# Turtle Robot ESP32-C3 — Test Plan (v1)

Three layers, in order. A layer must be green before the next starts.
The unit tests run on a **PC (g++)** with zero hardware — this is the "tests" half of the
spec+tests handoff. Device tests run on the real robot.

---

## A. Host unit tests (PC, `g++`, no hardware)

Extract the pure math + stepper sequence into headers that compile on a host.
Suggested harness: `firmware/test/` with a plain `main()` asserting on `assert()`/`printf`,
or Catch2/GoogleTest if preferred. Target: **zero hardware symbols** (no `Arduino.h`).

To keep `turtle.cpp`/`stepper.cpp` host-compilable, guard the hardware bits:
- `stepper.cpp` GPIO writes go through a tiny `PinSink` interface; on host it's a
  `FakePinSink` that records writes; on device it's `GpioPinSink` (`digitalWrite`).
- Servo LEDC code stays in the `.ino`/device-only path, never in the math headers.

### A1. Stepper 8-state sequence
- The 8-state table is **exactly** the sequence in the spec (idx 0..7).
- Consecutive states differ by **exactly one** winding bit (no 2-bit jumps → no skipped half-step).
- State 8 wraps to state 0.
- `step(true)` 8 times returns to the start index. `step(false)` 8 times likewise.
- After any `step()`, the recorded pin pattern equals the table row for the new index.
- `release()` → all 4 pins LOW.

### A2. `mm_to_steps`
- With `WHEEL_DIAMETER_MM=40, STEPS_PER_REV=8192` (half-step):
  `mm_to_steps(40) == 8192` (one wheel revolution = STEPS_PER_REV steps).
  `mm_to_steps(0) == 0`.
  `mm_to_steps(20) == 4096` (half a revolution).
- Monotonic: larger mm → equal-or-larger steps.

### A3. Turn / arc geometry
- `steps_for_turn(360)` with `WHEEL_BASE_MM=80, WHEEL_DIAMETER_MM=40`:
  each wheel travels `WHEEL_BASE/2 * 2π = 80/2*2π = 251.33 mm` → `mm_to_steps(251.33)`.
  Assert the computed value equals `mm_to_steps(WHEEL_BASE_MM*0.5f*2*PI)`.
- `steps_for_turn(90) == steps_for_turn(360)/4` (within rounding ±1).
- Arc: inner + outer symmetry — for `arcLeft(r)`, inner wheel (left) steps < outer (right) steps.
  `inner + outer` should equal `2 * mm_to_steps(r * deg_rad)` within rounding.

### A4. Odometry
- Start `(0,0,0)`. `forward(100)` → `x≈100, y≈0, h=0`.
- `turnLeft(90)` → `h≈90`. `forward(100)` → `x≈100, y≈100`.
- `turnRight(90)` → `h≈0`. `forward(50)` → `x≈150, y≈100`.
- `home()` → `(0,0,0)` regardless of prior pose.
- Heading normalizes into `-180..180` (or `0..360`, pick one — assert consistency).

### A5. Direction inversion
- `INVERT_DIRECTION=0`: `turnLeft` requests left wheel CW, right wheel CCW (per spec).
- `INVERT_DIRECTION=1`: those two requests are **swapped**.
  Assert the two physical-direction flags flip, and the *pose math* is unchanged.

### A6. Rounding / edge
- Sub-millimeter inputs don't produce 0-step moves for values that should step (guard against
  `roundf` returning 0 for tiny-but-real moves if that matters; document the behavior).
- No crash / no NaN for `deg=0`, `mm=0`, `radius=0`.

> **Gate:** all A1–A6 green under `g++ -std=c++17 -Wall -Wextra` before touching hardware.

---

## B. On-device serial smoke tests (real robot, **no paper**, pen UP)

Baud 115200. Watch motor direction carefully — this is where `INVERT_DIRECTION` gets set.

| # | Command         | Expected (observable)                                   |
|---|-----------------|----------------------------------------------------------|
| B1| power on        | banner + `help`, **no** motor movement, servo at PEN_UP |
| B2| `f 20`          | both wheels step same count, robot moves **forward** ~20 mm |
| B3| `b 20`          | robot moves backward ~20 mm                              |
| B4| `tl 90`         | robot pivots **left** ~90° (left wheel fwd, right wheel back) |
| B5| `tr 90`         | robot pivots **right** ~90°                              |
| B6| `up` / `down`   | servo audibly moves; pen visibly raises / lowers         |
| B7| `pos`           | echoes cumulative odometry (matches B2–B5 expectations)  |
| B8| `home` / `pos`  | pose back to `(0,0,0)`                                   |
| B9| `spd 1500` then `spd 500`, `f 20` each | slower then faster, **no stall/skip** at 500 |
| B10| `invert`, `f 20` | if B2 was reversed, this now makes it move forward      |

> **Gate:** B1–B10 pass and `INVERT_DIRECTION` is set so forward/turn directions are correct.
> If `f 20` moves backward, set `INVERT_DIRECTION=1` and re-run B2–B5.

---

## C. Physical drawing test (pen on paper)

1. Place a 210×297 mm sheet (A4). `home`, `down`, `sq 200` (20 cm square).
2. **Measure the four sides** (mm) and the **four corner angles** (protractor/app).
3. Calibration loop:
   - Side length off → adjust **`WHEEL_DIAMETER_MM`** (the size knob).
     If sides are short, wheel dia is too large → decrease; long → increase.
   - Corners not 90° (square shears / corners overshoot) → adjust **`WHEEL_BASE_MM`**.
     Corners overshoot (star shape) → wheel base too large → decrease; undershoot → increase.
4. Re-run `sq 200` until sides ≈ 200 mm ±2 mm and corners ≈ 90° ±2°.
5. `circle 50` → visually near-circular, no petals/kinks (kinks = step skipping → raise
   `STEP_DELAY_US`).
6. `poly 6 60` → clean hexagon.
7. Log the **final** `WHEEL_DIAMETER_MM` / `WHEEL_BASE_MM` / `STEP_DELAY_US` back into
   `config.h` and `docs/spec_spec.json` (Calibration sheet) so they're the shipped defaults.

> **Gate:** square and circle acceptable, values committed to config + spec.

---

## D. Robustness / regression
- **D1 Boot reliability:** power-cycle 5×. No boot failures / brown-out resets (strapping pin
  `GPIO2` check). If flaky, confirm the 10 k pull-up is fitted.
- **D2 Power under load:** both motors + servo moving simultaneously (e.g. `sq 200`) on the
  **≥2 A** supply → no brown-out. A 1 A brick is expected to fail (document if observed).
- **D3 Thermal / endurance:** 50 consecutive `sq 100` without stall or reset.
- **D4 Console liveness:** mid-move the serial console is unresponsive (expected, blocking), but
  recovers between moves; no lockup after `spd` changes.
- **D5 Direction sanity after `invert`:** `f`, `tl`, `tr` all physically correct.

---

## Acceptance summary
- [ ] A1–A6 host unit tests pass (`g++`, no hardware).
- [ ] B1–B10 device smoke tests pass; `INVERT_DIRECTION` correct.
- [ ] C: 20 cm square + circle within tolerance; calibration values committed.
- [ ] D1–D5 robustness pass.
- [ ] `config.h` documents every knob + the two pin warnings.
