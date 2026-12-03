// AS5600 parts.
//   openscad -D part=\"cap\" -o ../stl/arms_magnet_cap.stl sensor.scad
//   openscad -D part=\"bracket\" -o ../stl/arms_sensor_bracket.stl sensor.scad
// cap: threads onto the right end of the shoulder rod (M4 nut inside, glue),
//      holds the diametric magnet centered on the axis.
// bracket: screws on the top bridge (2 x M4 x 10), holds the AS5600 board
//      facing the magnet. The slots set the gap (1-2 mm chip to magnet).
//      Fix the board with double-sided tape, chip center on the cross.
include <params.scad>

part = "cap";

module cap() {
    difference() {
        cylinder(d = cap_d, h = cap_h);
        translate([0, 0, -1]) rotate([0, 0, 30])
            cylinder(d = m4_af / cos(30) + 0.3, h = m4_h + 1.2, $fn = 6);
        translate([0, 0, -1]) cylinder(d = rod_d + rod_clear, h = cap_h - magnet_h - 0.5);
        translate([0, 0, cap_h - magnet_h]) cylinder(d = magnet_d + 0.2, h = magnet_h + 1);
    }
}

// Modelled in body coordinates. Print with the sensor plate flat on the bed.
module bracket() {
    bar_w = 10;
    plate_t = 3;
    difference() {
        union() {
            translate([-bar_w / 2 + 4, 0, top_z]) cube([bar_w, as5600_y + plate_t, 4]);
            translate([-as5600_plate / 2, as5600_y, shaft_z - as5600_plate / 2])
                cube([as5600_plate, plate_t, top_z + 4 - (shaft_z - as5600_plate / 2)]);
        }
        // adjustment slots over the nut traps at y = 6 and 14
        for (y = [6, 14]) translate([4, y, top_z - 1]) hull() {
            translate([0, -3, 0]) cylinder(d = m4_screw_d, h = 6);
            translate([0, 3, 0]) cylinder(d = m4_screw_d, h = 6);
        }
        // alignment cross on the board side
        translate([0, as5600_y - 0.1, shaft_z]) {
            cube([as5600_plate - 6, 1.2, 0.8], center = true);
            cube([0.8, 1.2, as5600_plate - 6], center = true);
        }
    }
}

if (part == "cap") cap(); else bracket();
