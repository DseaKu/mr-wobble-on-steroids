// Preview of the full assembly (not for printing). tilt = body angle [deg].
include <params.scad>
tilt = 0;

color("gray") import("stl/base.stl");
translate([0, 0, axle_h]) rotate([tilt, 0, 0]) {
    color("orange") import("stl/body.stl");
    for (s = [-1, 1]) {
        // motor cans
        color("silver") translate([s * motor_x0, 0, motor_z]) rotate([0, s * 90, 0])
            cylinder(d = motor_d - 0.4, h = motor_len);
        // wheels (hub faces the motor)
        color("dodgerblue")
            translate([s * (motor_x0 + motor_len + wheel_gap), 0, motor_z])
                rotate([0, s * 90, 0]) import("stl/wheel.stl");
    }
    // axle
    color("black") rotate([0, 90, 0]) cylinder(d = axle_d, h = 100, center = true);
}
