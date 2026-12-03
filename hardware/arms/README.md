# Arm balancer: hardware

An upright body on a rounded foot. A belt drives a shoulder shaft with two
arms. The arms balance the body. The model is `sim/wobble/arms.py`.

![assembly](assembly.png)
![tilted 20°, arms at -60°](assembly_tilt.png)

## Printed parts (`../stl/`)

| File | Count | Note |
|---|---|---|
| `arms_body.stl` | 1 | stand on the base plate; supports only for the motor tunnel roof if your printer cannot bridge 13 mm |
| `arms_foot_r80.stl` | 1 | easy foot: self-righting, the arms only damp the wobble |
| `arms_foot_r20.stl` | 1 | hard foot: falls without control |
| `arms_arm.stl` | 2 | print flat |
| `arms_pulley_motor.stl` | 1 | D-bore for the N20 shaft, 0.12 mm layers |
| `arms_pulley_shaft.stl` | 1 | M4 bore + nut trap, 0.12 mm layers |
| `arms_magnet_cap.stl` | 1 | |
| `arms_sensor_bracket.stl` | 1 | print with the sensor plate on the bed |

PLA, 3 walls, 40 % infill. Feet print upside down (flat top on the bed).

## Other parts

- N20 gear motor, 1:50, 6 V (runs at 5 V)
- AS5600 module with a diametric magnet (6 × 2.5 mm)
- MPU-6050 (GY-521)
- GT2 closed belt, **200 mm**, 6 mm wide
- M4 threaded rod, 78 mm (shoulder shaft)
- 6 × M4 nut, 4 × M4 washer
- 2 × M4 × 16 screw (foot), 2 × M4 × 10 screw + 2 nuts (sensor bracket)
- 2 × M8 nut (arm tips)
- about 40 g steel ballast (M8 nuts, steel balls, coins)

## Assembly

1. **Foot:** fill the pocket with the ballast. Push one M4 nut into each side
   slot. Put the body on the foot and screw it down with 2 × M4 × 16.
2. **Motor:** push the N20 into the tunnel from the left side, gearbox first.
   The output boss goes through the right plate. Press the motor pulley on
   the shaft, flange toward the plate. Glue the motor if it is loose.
3. **Shoulder shaft:** push the rod through the body. Order on the right side
   (from the plate outward): shaft pulley (nut trap outward, nut in the trap),
   jam nut, washer, right arm (nut trap outward, nut in the trap), jam nut,
   magnet cap (nut inside, a drop of glue). Left side: washer, left arm (nut
   trap outward), jam nut.
   The arms point the **same** direction. The rod, the pulley and both arms
   turn together. Tighten each jam nut against its trapped nut.
4. **Belt:** put the 200 mm belt on both pulleys. It must be tight without
   bending the shaft. If it is loose, add 0.5 mm to `motor_z` in
   `params.scad` and print the body again.
5. **Magnet:** glue the magnet into the cap. It must be centered on the axis.
6. **AS5600:** tape the board on the bracket, chip center on the cross. Screw
   the bracket on the top bridge. Slide it until the chip is 1–2 mm from the
   magnet.
7. **IMU:** put the GY-521 on the two pegs on top of the motor tunnel.
   X arrow along the shoulder shaft, Z up (same as the wobble man).
8. **M8 nuts:** push one into each arm tip.

The arms turn about ±160°. The sensor bracket stops them near the top.

## Wiring

| From | To |
|---|---|
| MPU-6050 and AS5600 SDA | GPIO41 (R7) |
| MPU-6050 and AS5600 SCL | GPIO42 (R6) |
| MPU-6050 and AS5600 VCC | 3.3 V |
| AS5600 DIR | GND |
| DRV8833 AIN1 | GPIO4 (L4) |
| DRV8833 AIN2 | GPIO5 (L5) |
| DRV8833 nSLEEP | GPIO6 (L6) |
| DRV8833 VM | **5 V** (never 12 V) |
| DRV8833 AOUT1/AOUT2 | N20 |
| all GND | common ground |

The AS5600 (0x36) and the MPU-6050 (0x68) share the I2C bus. Use thin,
flexible wires from the body to the electronics. Stiff wires push the body.

## Values to measure

- mass and center-of-mass height of the complete body (balance it on a knife
  edge, arms down)
- N20 no-load speed and stall torque at 5 V
- belt backlash (move the arm by hand with the motor off)
