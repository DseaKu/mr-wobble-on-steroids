// Shared dimensions for the arm balancer [mm].
// Coordinates: x = rolling direction (front/back), y = shoulder shaft
// direction (left/right), z = up. z = 0 is the floor, body upright.
// Measure your parts and change the values here.

$fn = 64;

// Foot: replaceable. Override with: openscad -D foot_r=80 ...
foot_r = 20;               // 20 = unstable (balancing), 80 = self-righting
foot_h = 14;               // foot top above the floor
foot_w = 60;               // width along y (side stability)
foot_l_max = 70;           // max length along x

// GT2 belt, closed loop, 6 mm wide, two 20-tooth pulleys (1:1)
belt_len = 200;
gt2_teeth = 20;
center_dist = (belt_len - 2 * gt2_teeth) / 2;   // 80

// Heights
base_t = 4;                // body base plate on top of the foot
motor_z = 30;              // N20 shaft axis
shaft_z = motor_z + center_dist;                 // shoulder shaft, 110
top_z = shaft_z + 12;      // top of the body

// Body
plate_t = 3;               // side plates
inner_w = 34;              // between the side plates (y)
plate_in = inner_w / 2;    // 17
plate_out = plate_in + plate_t;                  // 20
body_x = 24;               // side plate depth (x)
base_x = 30;               // base plate depth (x)
cbore_d = 18;              // counterbore for the pulley flanges
cbore_h = 1.5;

// N20 gear motor (measure!)
n20_w = 12.0;              // gearbox width (x)
n20_h = 10.0;              // gearbox height (z)
n20_fit = 0.3;
n20_boss_d = 4.6;          // hole for the output boss
n20_shaft_d = 3.0;
n20_flat = 2.5;            // D-shaft: distance from the flat to the far side

// Shoulder shaft: M4 threaded rod, about 78 mm
rod_d = 4.0;
rod_clear = 0.4;
m4_af = 7.0;               // M4 nut across flats
m4_h = 3.2;
m4_screw_d = 4.4;

// Foot screws: 2 x M4 x 16 at (0, +-foot_screw_y)
foot_screw_y = 26;

// Arms: tip mass = one M8 nut
arm_len = 55;              // shaft to tip nut center
arm_w = 8;
arm_t = 5;
hub_d = 14;
hub_t = 7;
m8_af = 13.0;
m8_h = 6.5;

// AS5600 + diametric magnet (measure!)
magnet_d = 6.0;
magnet_h = 2.5;
cap_d = 12;
cap_h = 8;
as5600_y = 52.6;           // inner face of the sensor plate (y)
as5600_plate = 26;         // sensor plate size (x and z)

// MPU-6050 module HW-123 / GY-521, flat on the motor tunnel
imu_hole_d = 2.7;          // peg diameter for the 3 mm holes
imu_hole_spacing = 15.24;
