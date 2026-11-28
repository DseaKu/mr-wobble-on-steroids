// Base with two bearing towers (608) and end stops.
// Print flat (plate down). Press the bearings in from the inner side.
include <params.scad>

plate = [2 * (tower_x + tower_t) + 20, 90, 4];
tower_y = bearing_od + 10;
tower_h = axle_h + bearing_od / 2 + 5;

module tower(s) {
    x0 = s > 0 ? tower_x : -tower_x - tower_t;
    difference() {
        translate([x0, -tower_y / 2, 0]) cube([tower_t, tower_y, tower_h]);
        // bearing seat from the inner side, lip on the outer side
        translate([s * tower_x, 0, axle_h]) rotate([0, s * 90, 0])
            translate([0, 0, -0.01]) cylinder(d = bearing_od + bearing_fit, h = bearing_w);
        // screw / nut clearance through the lip
        translate([s * tower_x, 0, axle_h]) rotate([0, s * 90, 0])
            cylinder(d = 14, h = tower_t + 1);
    }
}

module stops() {
    // posts that catch the body at about 40 degrees
    for (sy = [-1, 1])
        translate([-6, sy * 38 - 3, 0]) cube([12, 6, axle_h + 30]);
}

difference() {
    union() {
        translate([-plate[0] / 2, -plate[1] / 2, 0]) cube(plate);
        tower(1);
        tower(-1);
        stops();
    }
    // mounting holes
    for (sx = [-1, 1], sy = [-1, 1])
        translate([sx * (plate[0] / 2 - 6), sy * (plate[1] / 2 - 6), -1]) cylinder(d = 4, h = 10);
    // wire slot
    translate([-15, plate[1] / 2 - 20, -1]) cube([30, 8, 10]);
}
