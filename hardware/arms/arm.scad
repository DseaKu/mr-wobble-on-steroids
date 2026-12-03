// Arm: hub with an M4 nut trap, bar, tip pocket for one M8 nut.
// Print flat, 2 pieces. Mass about 10 g each with the M8 nut.
include <params.scad>

module arm() {
    difference() {
        union() {
            cylinder(d = hub_d, h = hub_t);
            translate([-arm_w / 2, 0, 0]) cube([arm_w, arm_len, arm_t]);
            translate([0, arm_len, 0]) cylinder(d = m8_af / cos(30) + 4, h = m8_h + 1.5);
        }
        translate([0, 0, -1]) cylinder(d = rod_d + rod_clear, h = hub_t + 2);
        // M4 nut trap on the outer face (top)
        translate([0, 0, hub_t - m4_h - 0.2]) rotate([0, 0, 30])
            cylinder(d = m4_af / cos(30) + 0.3, h = m4_h + 1, $fn = 6);
        // M8 nut pocket
        translate([0, arm_len, 1.5]) rotate([0, 0, 30])
            cylinder(d = m8_af / cos(30) + 0.3, h = m8_h + 1, $fn = 6);
    }
}

arm();
