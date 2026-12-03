# Changelog

All notable changes to this project are in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
The project does not have version numbers yet. Entries use dates.

## [Unreleased]

### Added

- Arm balancer 3D parts (`hardware/arms/`): body, two feet (R 20 and R 80 mm),
  arms, GT2 pulleys, AS5600 magnet cap and bracket, assembly guide. Model
  parameters now come from the printed geometry.
- Arm balancer model (`sim/wobble/arms.py`): body on a rounded foot,
  balanced by arms on a belt-driven shoulder shaft (N20 gear motor, AS5600).
  Lagrange model, LQR design, tests, and `sim/arm_feasibility.py`.
- Wobble man setup: 3D-printable base (608 bearings), body and reaction wheels
  in OpenSCAD (`hardware/`), with STL files, previews and a build guide.
- Wheel-speed observer without an encoder (Python and C, bit-identical
  algorithm), tested with ±30 % model error.
- DRV8833 driver for two motors (slow decay, sleep pin), replaces the
  TB6612FNG and the encoder.
- Gyro bias calibration at startup (repeats while the body moves).
- Kconfig options to invert the IMU tilt and up axes.

- Hardware drivers in `firmware/src/io_hw.c`: MPU-6050 over I2C, motor driver
  with LEDC PWM. Pins in `firmware/boards/esp32s3_devkitc_procpu.overlay`.
- Safety: motor off by default, 30 % output limit, motor stop above 30°,
  re-arm after 1 s within 3°, motor stop on IMU errors.
- Kconfig options for IMU axes, encoder counts per turn, directions, and a
  stub IO build.
- I2C diagnostic at boot: reads WHO_AM_I at 0x68 and 0x69 when the IMU is missing.
- Summary prints raw accelerometer and gyro values (for axis setup).
- MIT license.
- README for the fast repo: results, layout, how it works.
- PC simulation in `sim/`: reaction-wheel pendulum, IMU model, complementary
  filter, PID, NumPy MLP (353 weights), int8 quantization, C export.
- `sim/train.py`: trains the network to copy the PID and writes the C model.
- Control code in `firmware/src/control/`: complementary filter, PID,
  int8 MLP inference (bit-exact with Python).
- Control loop runs the filter and the controller each tick. Kconfig choice
  between PID and the int8 network. Summary prints the control step time.
- Hardware interface `board_io.h` with a stub implementation.
- Tests: ztest in `firmware/tests/control/` and pytest in `sim/tests/`.
- CI jobs `firmware-tests` (twister on `native_sim/native/64`) and `sim-tests`.

- Zephyr RTOS firmware skeleton in C in `firmware/`.
  Board target: `esp32s3_devkitc/esp32s3/procpu`.
- Fixed-rate control loop at 200 Hz with an absolute deadline.
- Loop statistics: period, late time, overrun count, and a summary once each second.
- `Makefile` in `firmware/` with targets `build`, `pristine`, `flash`,
  `monitor`, `run`, `menuconfig`, and `clean`.
- `west.yml` that pins Zephyr v4.5.0 and only `hal_espressif`.
- CI workflow `.github/workflows/build.yml`. It builds `firmware/` on each push
  and pull request, and uploads `zephyr.bin` and `zephyr.elf`.
- `PROGRESS.md` with the plan and the current state.

### Changed

- Quantization: int8 weights with one scale per neuron, int16 activations
  (was int8 activations; the angle resolution was too coarse for the new gains).
- Model and training for the wobble man (2 motors, 71 g, center of mass 3.2 cm),
  with the observer in the loop, a center-of-mass offset and model errors.
- Motor output limit default 100 % (VM = 5 V), fall angle 25°.

- I2C for the MPU-6050 moved from GPIO1/2 to GPIO41/42.
- The summary is printed by a separate low-priority thread. Before, the
  print blocked the control loop (late by up to 2.6 ms).

- Firmware moves from Rust (esp-hal) to Zephyr in C.
  Reason: get experience with Zephyr.

### Removed

- Rust firmware (esp-hal). It is only in the git history.

## 2026-11-25

- Initial commit.
