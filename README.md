# mr-wobble-on-steroids

[![CI](https://github.com/DseaKu/mr-wobble-on-steroids/actions/workflows/build.yml/badge.svg)](https://github.com/DseaKu/mr-wobble-on-steroids/actions/workflows/build.yml)

Mr. Wobble refuses to fall over. 353 int8 weights make sure of it.

A one-axis balancing device (reaction-wheel inverted pendulum) on an ESP32-S3.
A PID controller balances it in simulation. A small neural network learns to
copy the PID on the PC, is quantized to int8, and runs on the device.

This is the "fast" copy of [mr-wobble](https://github.com/DseaKu/mr-wobble):
here Claude writes the code, in `mr-wobble` a human learns to write it.

## Results so far

| | Value |
|---|---|
| Network | 3 → 16 → 16 → 1, ReLU, 353 weights, int8 |
| C vs. Python inference | bit-exact (69 of 69 test vectors) |
| Control step on ESP32-S3 (int8 network) | 35 µs of a 5 ms budget |
| Control loop | 200 Hz, 0 overruns |
| Simulation, random start up to 17° plus a push | PID 99 %, NN float 99 %, NN int8 98 % |

The hardware drivers are written. The next step is the test on the real mechanics.
See [PROGRESS.md](PROGRESS.md).

## Layout

```
sim/                    Python + NumPy: model, filter, PID, training, int8 export
  wobble/               plant, sensors, pid, mlp, quant, export_c
  train.py              train the network and write the C model
  tests/                pytest
firmware/               Zephyr RTOS v4.5.0, C
  src/main.c            200 Hz control loop
  src/control/          complementary filter, PID, int8 MLP, generated model
  src/board_io.h        IMU, encoder and motor interface
  tests/control/        ztest on native_sim
```

## How it works

1. **Model.** `sim/wobble/plant.py` models the body and the reaction wheel,
   with a DC motor that has back-EMF.
2. **Teacher.** A PID on the angle plus wheel-speed feedback. The start gains
   come from a discrete LQR on the linear model.
3. **Student.** The network sees the filtered angle, the gyro rate and the
   wheel speed, and learns the PID output from simulated runs with noise
   and pushes.
4. **int8.** Weights and activations are int8, the accumulator is int32,
   requantization uses a fixed-point multiplier and shift. The C code
   (`mlp_int8.c`) gives the same bits as Python (`quant.py`).
5. **Device.** Each 5 ms tick: read the IMU, run the complementary filter,
   run the network (or the PID, via Kconfig), set the motor.

## Simulation

```sh
cd sim
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/pytest
.venv/bin/python train.py      # about 45 s, writes firmware/src/control/nn_model.c
```

## Wiring (ESP32-S3-DevKitC)

| Part | Signal | GPIO |
|---|---|---|
| MPU-6050 (I2C0, 400 kHz, 0x68) | SDA / SCL | 41 / 42 |
| Wheel encoder (PCNT, x4) | A / B | 4 / 5 |
| TB6612FNG motor driver | PWMA (20 kHz) / AIN1 / AIN2 / STBY | 6 / 7 / 15 / 16 |

MPU-6050, encoder and TB6612FNG logic run on 3V3. VM of the TB6612FNG goes to
the motor supply. **Connect all grounds** (the I2C bus does not work without a
common ground between the sensor and the ESP32).

On the Freenove breakout board each row is `GND | S | VC2`. Power must go to
the black (GND) and red (VC2) pins. A 2-pin connector across one row always
puts one wire on the GPIO pin in the middle. Rows: R6 = GPIO42 (SCL),
R7 = GPIO41 (SDA). The pins are set in
`firmware/boards/esp32s3_devkitc_procpu.overlay`.

### Safety

- The motor is **off by default**. Enable it with `CONFIG_WOBBLE_MOTOR_ENABLE=y`.
- The output is limited to 30 % (`CONFIG_WOBBLE_MOTOR_MAX_PERMILLE`).
- Above 30° the motor stops. It starts again only after the body is held
  within 3° for 1 s.
- If the IMU fails, the motor stops.

## Firmware

Requirements: a Zephyr workspace in `~/zephyrproject` (v4.5.0) with a Python
venv in `.venv`, the Zephyr SDK with `xtensa-espressif_esp32s3_zephyr-elf`,
and the Espressif blobs (`west blobs fetch hal_espressif`).

```sh
cd firmware
make          # build
make flash    # build and flash
make monitor  # serial monitor (exit with Ctrl+])
make run      # build, flash and open the monitor
```

Select the controller with Kconfig (`make menuconfig`):
`WOBBLE_CONTROLLER_NN` (default) or `WOBBLE_CONTROLLER_PID`.
IMU axes, encoder counts per turn and directions are Kconfig options too
(`WOBBLE_IMU_*`, `WOBBLE_ENCODER_*`, `WOBBLE_MOTOR_INVERT`).
`WOBBLE_IO_STUB=y` builds without hardware drivers.

Unit tests for the control code (Linux):

```sh
west twister -T firmware/tests -p native_sim/native/64
```

## CI

GitHub Actions runs three jobs on each push and pull request: the ESP32-S3
build, the ztest suite on `native_sim`, and pytest.

## License

MIT, see [LICENSE](LICENSE).
