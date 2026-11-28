// Reaction wheel: PLA disc with M4 nuts in the rim for inertia.
// Print flat. Push the nuts in (glue if loose). Press the hub on the shaft.
include <params.scad>

hub_d = 8;
hub_h = 7;

difference() {
    union() {
        cylinder(d = wheel_d, h = wheel_t);
        cylinder(d = hub_d, h = hub_h);
        // rim ring that holds the nuts
        difference() {
            cylinder(r = nut_r + nut_af / 2 + 1.5, h = nut_h + 1);
            translate([0, 0, -1]) cylinder(r = nut_r - nut_af / 2 - 1.5, h = nut_h + 3);
        }
    }
    translate([0, 0, -1]) cylinder(d = motor_shaft_d + shaft_fit, h = hub_h + 2, $fn = 24);
    for (i = [0 : nut_count - 1])
        rotate([0, 0, i * 360 / nut_count])
            translate([nut_r, 0, 1]) rotate([0, 0, 30])
                cylinder(d = nut_af / cos(30) + 0.2, h = nut_h + 1, $fn = 6);
}
