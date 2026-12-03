# Hardware: the wobble man

The arm balancer (next body) is in [`arms/`](arms/README.md).

A small reaction-wheel pendulum on a hinge. Only the motors, the wheels and
the MPU-6050 ride on the body. The ESP32 and the DRV8833 stay outside.

![assembly](assembly.png)
![tilted 28°](assembly_tilt.png)

## Parts

| Qty | Part | Note |
|---|---|---|
| 1 | `stl/base.stl` | base with two bearing towers and end stops (~30°) |
| 1 | `stl/body.stl` | axle block, side plates, motor rings, IMU plate |
| 2 | `stl/wheel.stl` | Ø50 mm reaction wheels |
| 2 | 608 bearing | press into the towers from the inner side |
| 1 | M8 × 100 screw + 3 M8 nuts + 4 M8 washers | the axle |
| 16 | M4 nut | wheel mass, 8 per wheel |
| 2 | RF-300 type DC motor | 3–9 V |
| 1 | MPU-6050 (HW-123 / GY-521) | on the IMU plate, 2 × M3 or double-sided tape |
| 1 | DRV8833 module | stays outside the body |
| – | thin, flexible wires (silicone, 0.05–0.15 mm²) | 6 wires to the body |

## Print settings

PLA, 0.2 mm layers, 3 walls, 20 % infill.

- `base.stl`: plate down, no supports.
- `body.stl`: as exported (z up), supports "on build plate only" for the motor rings.
- `wheel.stl`: flat, no supports.

Check the fits first and change `params.scad` if needed: bearing seat
(`bearing_fit`), motor ring (`motor_d`), wheel on the shaft (`shaft_fit`).
Then export again:

```sh
cd hardware
for p in body wheel base; do openscad -o stl/$p.stl $p.scad; done
```

## Assembly

1. Press the 608 bearings into the towers.
2. Put the M8 nut into the hex pocket of the body block.
3. Push the M8 screw through the first bearing, a washer, the body block
   (screw it through the captive nut), a washer, and the second bearing.
   Lock the body with the second nut against the captive nut.
   Use washers so the body sits in the middle and the bearings turn freely.
4. Press the motors into the rings: shafts outward, terminals inward.
   Both motors must turn the wheels **in the same direction** when they get
   the same voltage. Test this before you close the wiring.
5. Push 8 M4 nuts into each wheel. Press the wheels onto the shafts.
6. Mount the MPU-6050 on the top plate: chip up, the **X arrow along the
   axle**. Then the firmware defaults fit: tilt on Y, up on Z, gyro X.
7. Route the wires through the center gap and the hole in the top plate.
   Keep them loose near the axle: stiff wires push the body like a spring.

## Wiring

| From | To | Freenove row |
|---|---|---|
| MPU-6050 VCC | 3V3 (red pin, VC2 jumper on 3V3) | any R row, red |
| MPU-6050 GND | GND | any row, black |
| MPU-6050 SDA | GPIO41 | R7 yellow |
| MPU-6050 SCL | GPIO42 | R6 yellow |
| DRV8833 AIN1 + BIN1 | GPIO4 | L4 yellow |
| DRV8833 AIN2 + BIN2 | GPIO5 | L5 yellow |
| DRV8833 SLP / nSLEEP | GPIO6 | L6 yellow |
| DRV8833 VM | **5 V** supply (never 12 V, max 10.8 V) | – |
| DRV8833 GND | GND of the 5 V supply **and** of the board | black |
| Motor 1 | AOUT1 / AOUT2 | – |
| Motor 2 | BOUT1 / BOUT2 | – |

**All grounds must be connected.** Without a common ground the I2C bus fails
(error -116) and the motor driver inputs float.

## First power-up

The motor is off by default (`CONFIG_WOBBLE_MOTOR_ENABLE=n`).

1. Hold the body still at startup (gyro calibration, 1 s).
2. Check the summary: `theta` about 0 when upright, positive when the body
   leans to one side, and `gyro` with the same sign while it moves there.
   If not, set the `WOBBLE_IMU_*` options.
3. Enable the motor. Hold the body at 0° for 1 s (it arms), tilt it a little
   by hand: the wheels must push it back up. If they push it down, set
   `CONFIG_WOBBLE_MOTOR_INVERT=y`.

## Model numbers to measure

The simulation (`sim/wobble/plant.py`, `wobble_man_params`) uses estimates.
Measure and replace them: total mass, height of the center of mass above the
axle, motor stall torque and no-load speed at 5 V.
