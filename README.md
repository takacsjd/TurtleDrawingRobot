# Turtle Drawing Robot (ESP32-C3)

Two-wheeled differential turtle pen-plotter: **ESP32-C3** + 2x 28BYJ-48
steppers (ULN2003A boards) + SG90 pen servo. PlatformIO firmware,
host-side test suite, hardware + firmware specs.

## Layout

| Path | What |
|---|---|
| `firmware/` | Main PlatformIO project (`esp32c3` target), Arduino sketch in `src/`, host tests in `test/` |
| `firmware/blink_test/` | Minimal GPIO blink test sketch (pin sanity) |
| `docs/firmware_spec.md` | Firmware functional spec v1 (self-contained) |
| `docs/spec_spec.json` | Hardware truth source: BOM, pin map, connections, calibration, power |
| `docs/test_plan.md` | Test plan |
| `docs/turtle_robot_ESP32_spec.xlsx` | Original hardware spec workbook |
| `docs/stepd-01-data-sheet-1143075.pdf` | 28BYJ-48 datasheet |
| `TurtlebotEsp32-main/` | Vendor reference project (firmware.bin + UploaderTool) |

## Hardware notes

- MCU: ESP32-C3 (RISC-V, 160 MHz).
- 28BYJ-48: 5 V 4-phase unipolar, 5.625° stride, 64:1 gearbox → 8192 half-steps/rev.
- `GPIO18` (right IN4) is USB D- by design (flashing trade-off documented in `config.h`).
- `GPIO2` (left IN3) is an SPI strapping pin — needs a 10 kΩ pull-up in hardware.
- Servo + ULN boards power from the 5 V rail, never 3V3.

## Build / test

```
cd firmware
pio run -e esp32c3            # device build
pio run -e esp32c3 -t upload  # flash (data-capable USB-C cable)
```

Host tests: see `docs/test_plan.md`.
