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
- `board_io.h` with `io_hw.c` (real drivers) and `io_stub.c`
  (`CONFIG_WOBBLE_IO_STUB=y`).
- 2026-11-28: drivers written. Pins selected by Claude (the user did not wire
  yet): MPU-6050 SDA 1 / SCL 2, encoder A 4 / B 5, TB6612FNG PWMA 6, AIN1 7,
  AIN2 15, STBY 16. Decision: TB6612FNG as motor driver (3.3 V logic,
  common for small DC motors).
- Safety in `main.c`: motor off by default (`WOBBLE_MOTOR_ENABLE`),
  30 % limit, stop above 30 deg, re-arm after 1 s within 3 deg.
- 2026-11-28: MPU-6050 works ("imu ok", 0 errors). I2C now on GPIO41/42
  (R7 SDA, R6 SCL). Lessons from the setup:
  - The first sensor was destroyed: VCC/GND swapped or shorted. The board did
    not boot while it was connected.
  - A 2-pin connector across a breakout row (`GND | S | VC2`) puts one power
    wire on a GPIO. Use separate wires on black (GND) and red (VC2).
  - Root cause of the long I2C failure (-116, arbitration lost): the sensor
    supply and the ESP32 had no common ground.
  - Without a sensor, the probe gives -5 (NACK). -116 points to a wiring or
    ground problem, not to a missing device.
- First readings at rest: I2C read about 0.5 ms per tick, loop period
  4998-5001 us. Gyro bias about 0.064 rad/s on Y (needs calibration).
  The sensor is not mounted yet, so the axes are not set.
- Printing moved to a low-priority thread (it delayed the loop by 2.6 ms).
- Tested on the board without parts: "imu MISSING", motor stays off, the
  loop runs normally.
- Tested on the board (stub IO): period 5000 us, late_max=0, overruns=0,
  step_max=35 us for the int8 network.
- `firmware/tests/control/`: ztest on `native_sim/native/64`
  (filter, PID, 69 int8 vectors from Python, weight count).
  Run: `west twister -T firmware/tests -p native_sim/native/64` (Linux only).
- CI: jobs `build`, `firmware-tests` (twister) and `sim-tests` (pytest).

## Decision 2026-11-28: wobble man

- No body existed. Parts on hand: RF-300 type DC motors (3–9 V, 0.06 W, no
  encoder), DRV8833, 608 bearings, 12 V supply, 3D printer. SG90 servo and a
  stepper were not usable (no continuous rotation / no driver).
- New setup: body on a hinge (M8 axle, two 608), two motors as reaction
  wheels low in the body, electronics outside. Simulation: recovers from about
  8°, survives a push, works with up to 3° center-of-mass offset.
- No encoder: wheel-speed observer from the motor model and the gyro. Hall
  sensor support exists in the observer but is not needed in simulation.
- DRV8833 VM = 5 V (max 10.8 V). Motors in parallel: AIN/BIN inputs tied.
- Quantization changed to int8 weights + int16 activations (int8 activations:
  84 % success, A16W8: 100 %).
- Pins: DRV8833 IN1 GPIO4 (L4), IN2 GPIO5 (L5), nSLEEP GPIO6 (L6);
  MPU-6050 SDA GPIO41 (R7), SCL GPIO42 (R6).

## Decision 2026-12-03: arm balancer (next body)

- Idea from the user: upright body on rounded feet, motor and battery low,
  a belt drives a shoulder shaft with two arms. The arms balance the body.
- Parts ordered by the user: N20 gear motor, AS5600 (arm angle, I2C 0x36,
  same bus as the MPU-6050). AS5600 preferred over a potentiometer: no
  friction, 360 deg, 12 bit, no ADC noise.
- Model `sim/wobble/arms.py` (energy-conserving, tested). Estimates: body
  90 g at 30 mm, arms 2 x 8 g, shaft at 120 mm, N20 1:50 at 5 V
  (50 mNm, 40 rad/s), belt 1:1.
- Total CoM is about 37 mm high. With free arms, the body is self-righting
  only for a foot radius above about 45 mm.
- Plan: two printed feet. R = 80 mm (stable, controller damps the wobble)
  and R = 20 mm (unstable, real balancing).
- Simulation (LQR, 4 states theta, theta_dot, phi, phi_dot): R = 20 mm
  recovers from about 15 deg. With IMU noise, 12-bit AS5600, 2 deg backlash,
  +-30 % model error, a 4 mNm push and +-2 deg offset: 60/60 trials.
- The arms hold a constant offset by moving the center of mass. The reaction
  wheel cannot do this.

- 2026-12-03: 3D parts in `hardware/arms/` (OpenSCAD, STL in `hardware/stl/arms_*`).
  GT2 200 mm belt, motor at 30 mm, shaft at 110 mm. Masses from the STL
  volumes: body 113 g with 40 g ballast, CoM 41 mm; arms 2 x 8.3 g at 42 mm.
  Total CoM 44.5 mm: R 80 foot stable, R 20 foot unstable. Feasibility
  58-59/60 with the new values.

## Open questions

- Real motor stall torque and no-load speed at 5 V (estimate: 2 mNm, 575 rad/s).
- Real mass and center of mass of the printed body (estimate: 71 g, 3.2 cm).
- Stiffness of the wires to the body.

## Next step

Arm balancer (while the parts ship): AS5600 driver, 4-input
controller and network. Then the wobble-man steps below apply the same way.


1. Print the parts (`hardware/`), check the fits, assemble.
2. Wire as in `hardware/README.md` (common ground!). Flash, check the gyro
   calibration and the IMU axes with the motor off.
3. Enable the motor, check the direction, first balance test.
4. Measure mass, center of mass and motor torque; update `wobble_man_params`,
   retrain, compare with the logs.
