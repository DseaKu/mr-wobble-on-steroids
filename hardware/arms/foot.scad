// Rounded foot with a ballast pocket. Print upside down (flat top on the bed).
//   openscad -D foot_r=20 -o ../stl/arms_foot_r20.stl foot.scad
//   openscad -D foot_r=80 -o ../stl/arms_foot_r80.stl foot.scad
// Fill the pocket with about 40 g of steel (nuts, steel balls, coins).
// Push two M4 nuts into the side slots. The body base plate closes the pocket.
include <params.scad>

module foot() {
    // Length: where the arc reaches the foot top, limited to foot_l_max.
    half = min(foot_r > foot_h ? sqrt(foot_r * foot_r - (foot_r - foot_h) * (foot_r - foot_h))
                               : foot_l_max / 2, foot_l_max / 2);
    pb = 6;                                   // pocket bottom
    // Pocket half length: keep 2 mm wall above the arc.
    ph = min(sqrt(foot_r * foot_r - (foot_r - pb + 2) * (foot_r - pb + 2)), half - 3);
    difference() {
        intersection() {
            translate([-half, -foot_w / 2, 0]) cube([2 * half, foot_w, foot_h]);
            translate([0, 0, foot_r]) rotate([90, 0, 0])
                cylinder(r = foot_r, h = foot_w + 2, center = true, $fn = 360);
        }
        // ballast pocket
        translate([-ph, -(foot_screw_y - 4), pb]) cube([2 * ph, 2 * (foot_screw_y - 4), foot_h]);
        for (s = [-1, 1]) translate([0, s * foot_screw_y, 0]) {
            // screw hole
            translate([0, 0, 2]) cylinder(d = m4_screw_d, h = foot_h);
            // nut slot from the +x side
            translate([0, 0, 6]) hull() {
                rotate([0, 0, 30]) cylinder(d = m4_af / cos(30) + 0.3, h = m4_h + 0.3, $fn = 6);
                translate([half + 1, 0, 0]) rotate([0, 0, 30])
                    cylinder(d = m4_af / cos(30) + 0.3, h = m4_h + 0.3, $fn = 6);
            }
        }
    }
}

foot();
