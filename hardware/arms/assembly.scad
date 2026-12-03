// Arm balancer assembly (preview only). Tilt: openscad -D tilt=10 ...
include <params.scad>
use <foot.scad>
use <body.scad>
use <arm.scad>
use <pulley.scad>
use <sensor.scad>

tilt = 0;      // body tilt [deg], rolls on the foot
arm_a = 30;    // arm angle relative to the body [deg]

module arm_at(y) translate([0, y, shaft_z]) rotate([0, arm_a, 0]) rotate([-90, 0, 0]) children();

// Rolling: the foot center moves by R * tilt.
translate([foot_r * tilt * PI / 180, 0, foot_r]) rotate([0, tilt, 0]) translate([0, 0, -foot_r]) {
    color("dimgray") foot();
    color("lightsteelblue") body();
    color("orange") {
        translate([0, plate_out - cbore_h + 0.2, motor_z]) rotate([-90, 0, 0]) pulley("motor");
        translate([0, plate_out - cbore_h + 0.2, shaft_z]) rotate([-90, 0, 0]) pulley("shaft");
    }
    // belt
    color("black") translate([0, plate_out - cbore_h + 1.2, 0]) rotate([-90, 0, 0])
        linear_extrude(6) difference() {
            hull() for (z = [motor_z, shaft_z]) translate([0, -z]) circle(d = 13.9);
            hull() for (z = [motor_z, shaft_z]) translate([0, -z]) circle(d = 12.2);
        }
    color("gold") {
        arm_at(31.5) arm();
        mirror([0, 1, 0]) arm_at(plate_out + 0.5) arm();
    }
    color("silver") translate([0, 0, shaft_z]) rotate([-90, 0, 0]) translate([0, 0, -31]) cylinder(d = 4, h = 78);
    color("tomato") translate([0, 42, shaft_z]) rotate([-90, 0, 0]) cap();
    color("mediumpurple") bracket();
    color("darkgreen") translate([-8, -10.5, motor_z + 5.15 + 2.5]) cube([16, 21, 1.6]);
    color("gray") translate([-6, plate_in - 27, motor_z - 5]) cube([12, 27, 10]);
}
