# Progress

## Plan

- [x] 0. Build and flash the firmware skeleton ("Hello world!" on the serial
      monitor).
- [ ] 1. Read the angle from the IMU (GY-521 / MPU-6050). Use a complementary
      filter.
- [x] 2. Run a fixed-rate control loop, about 200 Hz. (needs language choice)
- [ ] 3. Write and tune a PID controller on the device. (code and simulation
      done; tuning on the device needs hardware)
- [ ] 4. Log angle, angular speed and motor command. (needs hardware)
- [x] 5. Train a small neural network on the PC to copy the PID output.
      (in simulation; retrain with logged data later)
- [x] 6. Convert the weights to int8 and run it on the ESP32-S3.
      35 us per control step on the board.

## Current state

- 2026-11-25: Move the firmware from Rust (esp-hal) to Zephyr in C. Reason:
  get experience with Zephyr. New skeleton in `firmware/` (200 Hz loop
  with absolute deadline, period and late statistics, overrun count, summary
  once each second). The skeleton builds without errors or warnings.
  Tested on the board: ticks=200, period 5000 us, late_max=0 us, overruns=0.
- `firmware/` is outside the Zephyr workspace. `west flash` and
  `west espressif monitor` need `ZEPHYR_BASE=~/zephyrproject/zephyr`
  (fish: `set -Ux ZEPHYR_BASE ~/zephyrproject/zephyr`).
- Zephyr install: workspace `~/zephyrproject` (Zephyr v4.5.0, same as `west.yml`),
  Python 3.12 venv in `~/zephyrproject/.venv` (fish:
  `source ~/zephyrproject/.venv/bin/activate.fish`). SDK with only the
  `xtensa-espressif_esp32s3_zephyr-elf` toolchain. Espressif blobs fetched.
- Build: `make` in `firmware/` (targets: build, pristine, flash,
  monitor, run, menuconfig, clean). The Makefile sets `ZEPHYR_BASE` and the
  venv `PATH` itself, so no venv activation is necessary.
- Flash speed: the Makefile passes the `/dev/cu.usbmodem*` port to west.
  Without a port, the Zephyr runner probes all serial ports (~9 s).
  `--esp-skip-flashed` skips the write if the image did not change.
- CI: `.github/workflows/build.yml` builds `firmware/` on each push and pull
  request and uploads `zephyr.bin` and `zephyr.elf`. `west.yml` pins Zephyr
  v4.5.0 and only `hal_espressif`. CI passes on GitHub (branch
  `zephyr-migration`, about 2.5 min). It fetches only the 9 ESP32-S3 blobs
  with retry (the blob server sometimes returns HTTP 504).
- 2026-11-25: Add `CHANGELOG.md` (Keep a Changelog format, entries by date).
- Note: the board file uses 8 MB flash. The N16R8 board has 16 MB. This is
  sufficient for now.

Rust firmware (old, only in git history, commit 1c72059):

- Toolchain: standard espup install in `~/.rustup` (toolchain "esp"). fish
  sources `~/export-esp.sh`.
- Debug: VS Code with probe-rs over the built-in USB-JTAG. Config in
  `.vscode/launch.json` and `.vscode/tasks.json` (not in git).

## Done on PC (folder `sim/`)

- 2026-11-28 (fast repo): Python package `sim/wobble/`.
  - `plant.py`: reaction-wheel pendulum model, RK4, linearization.
    Parameters are estimates (see open questions).
  - `sensors.py`: IMU noise model and complementary filter (alpha 0.98).
  - `pid.py`: PID on the angle plus wheel-speed feedback, anti-windup.
    Start gains from a discrete LQR: kp=14.87, ki=0, kd=1.62, kw=0.0297.
  - `mlp.py`: MLP 3-16-16-1, ReLU, 353 weights, Adam in NumPy.
  - `quant.py`: int8 weights and activations, int32 accumulator,
    fixed-point requantization (mult, shift). Bit-exact with the C code.
  - `export_c.py`: writes `firmware/src/control/nn_model.c` and
    `firmware/tests/control/src/nn_vectors.h`.
- `sim/train.py`: collect PID data (with action noise and pushes), train,
  quantize, evaluate, export. About 45 s. Result: success from random starts
  up to 17 deg with a push: PID 99 %, NN float 99 %, NN int8 98 %.
- Venv: `python3 -m venv sim/.venv && sim/.venv/bin/pip install -r sim/requirements.txt`.
  Tests: `cd sim && .venv/bin/pytest` (21 tests).

## Done in firmware

- `firmware/src/control/`: `comp_filter.c`, `pid.c`, `mlp_int8.c`,
  `nn_model.c` (generated). Same algorithms as `sim/`.
- `main.c`: each tick reads the IMU, filters, runs the controller, sets the
  motor. Kconfig `WOBBLE_CONTROLLER_PID` or `WOBBLE_CONTROLLER_NN` (default).
  The summary also prints `step_max`, `theta` and `u`.
- `board_io.h` with `io_stub.c`: placeholder for IMU, encoder and motor.
- Tested on the board (stub IO): period 5000 us, late_max=0, overruns=0,
  step_max=35 us for the int8 network.
- `firmware/tests/control/`: ztest on `native_sim/native/64`
  (filter, PID, 69 int8 vectors from Python, weight count).
  Run: `west twister -T firmware/tests -p native_sim/native/64` (Linux only).
- CI: jobs `build`, `firmware-tests` (twister) and `sim-tests` (pytest).

## Open questions

- Mechanics: the model assumes a reaction-wheel pendulum (one DC motor turns
  a wheel on the body). Is this correct, or is it a wheeled robot?
- Pins: I2C SDA/SCL for the MPU-6050, encoder A/B, motor driver PWM and
  direction pins, and the motor driver type.
- Motor data: voltage, stall torque, no-load speed, encoder counts per turn.
- Mass, height of the center of mass, wheel inertia (for `PlantParams`).

## Next step

Step 1 and step 4 need the hardware facts in "Open questions".
Then: replace `io_stub.c` with real drivers (MPU-6050 over I2C, encoder with
PCNT, motor with LEDC PWM), log data, and tune the PID on the device.
