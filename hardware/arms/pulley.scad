// GT2 20-tooth pulley, for a 6 mm belt.
//   openscad -D bore=\"motor\" -o ../stl/arms_pulley_motor.stl pulley.scad
//   openscad -D bore=\"shaft\" -o ../stl/arms_pulley_shaft.stl pulley.scad
// motor: D-bore press fit on the N20 shaft.
// shaft: M4 bore with a nut trap on the outer face (clamp with a jam nut).
// Print flat, 0.12 mm layers for clean teeth.
include <params.scad>

bore = "motor";

pd = gt2_teeth * 2 / PI;     // pitch diameter
od = pd - 0.508;             // outer diameter
flange_d = 16;
flange_t = 1;
belt_t = 7;

module teeth() {
    difference() {
        cylinder(d = od, h = belt_t, $fn = 120);
        for (i = [0 : gt2_teeth - 1]) rotate([0, 0, i * 360 / gt2_teeth])
            translate([od / 2 - 0.15, 0, -1]) cylinder(r = 0.6, h = belt_t + 2, $fn = 24);
    }
}

module pulley(b = bore) {
    difference() {
        union() {
            cylinder(d = flange_d, h = flange_t);
            translate([0, 0, flange_t]) teeth();
            translate([0, 0, flange_t + belt_t]) cylinder(d = flange_d, h = flange_t);
        }
        if (b == "motor") {
            translate([0, 0, -1]) intersection() {
                cylinder(d = n20_shaft_d - 0.05, h = 20, $fn = 32);
                translate([-n20_shaft_d / 2 + (n20_shaft_d - n20_flat), -5, 0]) cube([10, 10, 20]);
            }
        } else {
            translate([0, 0, -1]) cylinder(d = rod_d + rod_clear, h = 20);
            translate([0, 0, 2 * flange_t + belt_t - m4_h - 0.2]) rotate([0, 0, 30])
                cylinder(d = m4_af / cos(30) + 0.3, h = m4_h + 1, $fn = 6);
        }
    }
}

pulley(bore);
