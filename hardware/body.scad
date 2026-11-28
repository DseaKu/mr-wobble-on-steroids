// Body of the wobble man: axle block, two side plates, two motor rings,
// IMU plate on top. Print upright (z up), no supports needed except the
// motor rings (use "support on build plate only").
include <params.scad>

ring_wall = 2.0;
ring_r = motor_d / 2 + ring_wall;
ring_len = motor_len - 2;          // ring holds most of the can

module axle_block() {
    difference() {
        translate([-block_x, -plate_y, -block_z])
            cube([2 * block_x, 2 * plate_y, 2 * block_z]);
        // axle hole
        rotate([0, 90, 0]) cylinder(d = axle_d + axle_clear, h = 4 * block_x, center = true);
        // captive M8 nut on one side (locks the body to the axle)
        translate([block_x - m8_nut_h, 0, 0]) rotate([0, 90, 0])
            cylinder(d = m8_nut_af / cos(30) + 0.3, h = m8_nut_h + 1, $fn = 6);
        // wire channel through the block
        translate([0, 0, 0]) cube([4, 2 * plate_y + 2, 4], center = true);
    }
}

module side_plates() {
    for (s = [-1, 1])
        translate([-block_x, s > 0 ? plate_y - plate_t : -plate_y, -block_z])
            cube([2 * block_x, plate_t, body_top + block_z]);
}

module motor_rings() {
    for (s = [-1, 1])
        translate([s * motor_x0, 0, motor_z])
            rotate([0, s * 90, 0])
                difference() {
                    cylinder(r = ring_r, h = ring_len);
                    translate([0, 0, -1]) cylinder(d = motor_d, h = ring_len + 2);
                }
}

module ring_bridges() {
    // connect each ring to both side plates
    for (s = [-1, 1])
        translate([s > 0 ? motor_x0 : -motor_x0 - ring_len, -plate_y, motor_z - 3])
            cube([ring_len, 2 * plate_y, 6]);
}

module imu_plate() {
    t = 3;
    difference() {
        translate([-block_x, -plate_y, body_top - t]) cube([2 * block_x, 2 * plate_y, t]);
        for (dy = [-1, 1])
            translate([imu_w / 2 - 2.5, dy * imu_hole_spacing / 2, body_top - t - 1])
                cylinder(d = imu_hole_d, h = t + 2);
        // wire hole
        translate([-6, 0, body_top - t - 1]) cylinder(d = 6, h = t + 2);
    }
}

difference() {
    union() {
        axle_block();
        side_plates();
        ring_bridges();
        motor_rings();
        imu_plate();
    }
    // keep the motor bores free where the bridges cross them
    for (s = [-1, 1])
        translate([s * motor_x0, 0, motor_z]) rotate([0, s * 90, 0])
            translate([0, 0, -1]) cylinder(d = motor_d, h = ring_len + 2);
}
