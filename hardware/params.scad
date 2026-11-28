// Shared dimensions for the mr-wobble wobble man [mm].
// Measure your parts and change the values here. All parts use this file.

$fn = 64;

// 608 bearing
bearing_od = 22.0;
bearing_w  = 7.0;
bearing_fit = 0.15;        // extra diameter for a press fit

// Axle: M8 screw, at least 100 mm long
axle_d = 8.0;
axle_clear = 0.4;          // extra diameter for the hole in the body
m8_nut_af = 13.0;          // M8 nut, across flats
m8_nut_h = 6.5;

// Motor: RF-300 type (measure!)
motor_d = 24.4;            // can diameter + small fit
motor_len = 12.5;          // can length without shaft
motor_shaft_d = 2.0;
shaft_fit = -0.1;          // press fit of the wheel on the shaft

// Layout
motor_z = 25;              // motor axis above the hinge axis
motor_x0 = 4;              // rear face of each motor from the center plane
wheel_d = 50;
wheel_t = 3;
wheel_gap = 3;             // gap between motor front and wheel

// Body
plate_t = 4;               // side plate thickness
plate_y = 17;              // outer face of the side plates from the center
body_top = 44;             // top of the body above the hinge axis
block_x = 16;              // half width of the axle block (x)
block_z = 6;               // half height of the axle block (z)

// Base
axle_h = 32;               // hinge axis above the base plate
tower_x = 30;              // inner face of the bearing towers from the center
tower_t = 10;              // tower thickness (x)

// MPU-6050 module HW-123 / GY-521
imu_w = 21.0;
imu_l = 16.0;
imu_hole_d = 3.2;
imu_hole_spacing = 15.24;  // measure on your module

// Wheel mass: M4 nuts on the rim
nut_af = 7.0;
nut_h = 3.2;
nut_count = 8;
nut_r = 19;
