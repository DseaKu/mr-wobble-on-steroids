// Body: base plate, two side plates, motor tunnel, IMU seat, top bridge.
// Print standing on the base plate (z up as modelled). No supports needed
// except the motor tunnel roof (bridge, 12 mm) and the side windows.
include <params.scad>

tunnel_x = n20_w + n20_fit + 5;
tunnel_top = motor_z + (n20_h + n20_fit) / 2 + 2.5;

module body() {
    difference() {
        union() {
            // base plate
            translate([-base_x / 2, -foot_w / 2, foot_h]) cube([base_x, foot_w, base_t]);
            // side plates
            for (y0 = [-plate_out, plate_in])
                translate([-body_x / 2, y0, foot_h]) cube([body_x, plate_t, top_z - foot_h]);
            // shaft bosses inside the plates
            for (s = [-1, 1]) translate([0, s * (plate_in - 2), shaft_z])
                rotate([90, 0, 0]) cylinder(d = 12, h = 4, center = true);
            // top bridge (with nut traps for the sensor bracket)
            translate([-body_x / 2, -plate_out, top_z - 6]) cube([body_x, 2 * plate_out, 6]);
            // motor tunnel, its top is the IMU seat
            translate([-tunnel_x / 2, -plate_in, foot_h]) cube([tunnel_x, inner_w, tunnel_top - foot_h]);
            // IMU pegs
            for (s = [-1, 1]) translate([0, s * imu_hole_spacing / 2, tunnel_top])
                cylinder(d = imu_hole_d, h = 3, $fn = 24);
        }
        // motor tunnel: open on the left, closed by the right plate
        translate([-(n20_w + n20_fit) / 2, -plate_out - 1, motor_z - (n20_h + n20_fit) / 2])
            cube([n20_w + n20_fit, plate_out + plate_in + 1, n20_h + n20_fit]);
        // motor output boss through the right plate
        translate([0, 0, motor_z]) rotate([-90, 0, 0]) cylinder(d = n20_boss_d, h = plate_out + 1);
        // shoulder rod bore
        translate([0, 0, shaft_z]) rotate([-90, 0, 0])
            cylinder(d = rod_d + rod_clear, h = 2 * plate_out + 2, center = true);
        // counterbores on the outside of the right plate for the pulley flanges
        for (z = [motor_z, shaft_z]) translate([0, plate_out - cbore_h, z]) rotate([-90, 0, 0])
            cylinder(d = cbore_d, h = cbore_h + 1);
        // foot screws
        for (s = [-1, 1]) translate([0, s * foot_screw_y, foot_h - 1]) cylinder(d = m4_screw_d, h = base_t + 2);
        // side windows (weight)
        for (y0 = [-plate_out - 1, plate_in - 1])
            translate([-body_x / 2 + 4, y0, tunnel_top + 8])
                cube([body_x - 8, plate_t + 2, shaft_z - 10 - tunnel_top - 8]);
        // wire hole in the top bridge
        translate([-6, 0, top_z - 7]) cylinder(d = 7, h = 9);
        // nut traps for the sensor bracket screws (from below)
        for (y = [6, 14]) translate([4, y, top_z - 7]) {
            cylinder(d = m4_screw_d, h = 9);
            rotate([0, 0, 30]) cylinder(d = m4_af / cos(30) + 0.3, h = m4_h + 1, $fn = 6);
        }
    }
}

body();
