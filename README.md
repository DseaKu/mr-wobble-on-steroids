# mr-wobble-on-steroids

[![CI](https://github.com/DseaKu/mr-wobble-on-steroids/actions/workflows/build.yml/badge.svg)](https://github.com/DseaKu/mr-wobble-on-steroids/actions/workflows/build.yml)

Mr. Wobble refuses to fall over. 353 int8 weights make sure of it.

A small 3D-printed body on a hinge, two tiny DC motors with reaction wheels,
and all electronics outside the body.

A one-axis balancing device (reaction-wheel inverted pendulum) on an ESP32-S3.
A PID controller balances it in simulation. A small neural network learns to
copy the PID on the PC, is quantized to int8, and runs on the device.

This is the "fast" copy of [mr-wobble](https://github.com/DseaKu/mr-wobble):
here Claude writes the code, in `mr-wobble` a human learns to write it.

## Results so far

| | Value |
|---|---|
| Setup | wobble man on a 608 hinge, 2 small DC motors as reaction wheels |
| Network | 3 → 16 → 16 → 1, ReLU, 353 weights, int8 weights, int16 activations |
| C vs. Python inference | bit-exact (69 of 69 test vectors) |
| Wheel speed | observer from the motor model, no encoder (±30 % model error tested) |
| Control loop on ESP32-S3 | 200 Hz, 0 overruns, MPU-6050 read about 0.5 ms |
| Simulation (random start up to 7°, push, 2° offset, model error) | PID 100 %, NN float 100 %, NN quantized 100 % |

The body is not built yet. See [hardware/](hardware/README.md) and [PROGRESS.md](PROGRESS.md).

## Layout

```
sim/                    Python + NumPy: model, filter, PID, training, int8 export
  wobble/               plant, sensors, pid, mlp, quant, export_c
  train.py              train the network and write the C model
  tests/                pytest
firmware/               Zephyr RTOS v4.5.0, C
  src/main.c            200 Hz control loop
  src/control/          filter, PID, MLP, wheel observer, generated model
  src/board_io.h        IMU and motor interface (DRV8833)
  tests/control/        ztest on native_sim
hardware/               OpenSCAD parts, STL files, build guide
```

## How it works

1. **Model.** `sim/wobble/plant.py` models the body and the reaction wheels,
   with DC motors that have back-EMF.
2. **Teacher.** A PID on the angle plus wheel-speed feedback. The start gains
   come from a discrete LQR on the linear model.
3. **Student.** The network sees the filtered angle, the gyro rate and the
   wheel speed, and learns the PID output from simulated runs with noise
   and pushes.
4. **Quantization.** Weights are int8 (one scale per neuron), activations
   int16, the accumulator int32, requantization with a fixed-point
   multiplier and shift. int8 activations were too coarse: one angle step
   changed the motor command by 0.04. The C code (`mlp_int8.c`) gives the
   same bits as Python (`quant.py`).
5. **Wheel speed without an encoder.** An observer integrates the motor
   torque from the model to get the absolute wheel speed and subtracts the
   gyro rate (`wheel_observer.c`).
6. **Device.** At startup: gyro bias calibration. Each 5 ms tick: read the
   IMU, filter, estimate the wheel speed, run the network (or the PID, via
   Kconfig), set the motor.

## Simulation

```sh
cd sim
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/pytest
.venv/bin/python train.py      # about 45 s, writes firmware/src/control/nn_model.c
```

## Hardware and wiring

3D-printable parts (OpenSCAD), parts list, assembly and wiring:
[hardware/README.md](hardware/README.md).

### Safety

- The motor is **off by default**. Enable it with `CONFIG_WOBBLE_MOTOR_ENABLE=y`.
- Above 25° the motor stops. It starts again only after the body is held
  within 3° for 1 s. The base has end stops at about 30°.
- If the IMU fails, the motor stops.
- DRV8833 VM is 5 V. Never connect 12 V (maximum 10.8 V).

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
IMU axes and directions are Kconfig options too (`WOBBLE_IMU_*`,
`WOBBLE_MOTOR_INVERT`).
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
