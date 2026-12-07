// Dimensions in millimeters. The cover bottom sits on the base's z=4.9 rim.
$fn = 16;

length = 73.9;
width = 49.7;
corner_radius = 2.6;
wall = 1.2;
height = 18;
roof = 1.6;

mount_x = 33.02;
mount_y = 20.955;
boss_radius = 3;
screw_clearance = 2.2;
head_diameter = 4;
pin_clearance = 3.2;
pin_recess_depth = 1.25;

end_slot_width = 20;
end_slot_height = 5;

vent_count = 12;
vent_width = 1;
vent_height = 8;
vent_spacing = 5;
vent_center_height = 9;

usb_width = 10;
usb_height = 4;
usb_corner_radius = 1;
usb_center_height = 12; // Above the assumed PCB top, flush with the cover bottom.

module rounded_footprint(l, w, r) {
    hull()
        for (x = [-1, 1], y = [-1, 1])
            translate([x * (l / 2 - r), y * (w / 2 - r)])
                circle(r = r);
}

difference() {
    union() {
        difference() {
            linear_extrude(height)
                rounded_footprint(length, width, corner_radius);
            translate([0, 0, -0.01])
                linear_extrude(height - roof + 0.01)
                    rounded_footprint(length - 2 * wall, width - 2 * wall,
                                      corner_radius - wall);
        }
        intersection() {
            linear_extrude(height - roof)
                rounded_footprint(length, width, corner_radius);
            for (x = [-mount_x, mount_x], y = [-mount_y, mount_y])
                translate([x, y, 0])
                    cylinder(h = height - roof, r = boss_radius);
        }
    }

    for (x = [-mount_x, mount_x], y = [-mount_y, mount_y]) {
        translate([x, y, -0.01])
            cylinder(h = height + 0.02, d = screw_clearance);
        translate([x, y, height - (head_diameter - screw_clearance) / 2])
            cylinder(h = (head_diameter - screw_clearance) / 2 + 0.01,
                     d1 = screw_clearance, d2 = head_diameter + 0.02);
        translate([x, y, -0.01])
            cylinder(h = pin_recess_depth + 0.01, d = pin_clearance);
    }

    for (x = [-length / 2, length / 2])
        translate([x, 0, (end_slot_height - 0.01) / 2])
            cube([2 * wall + 2, end_slot_width, end_slot_height + 0.01], center = true);

    for (y = [-width / 2, width / 2], i = [0 : vent_count - 1])
        translate([(i - (vent_count - 1) / 2) * vent_spacing, y, vent_center_height])
            rotate([90, 0, 0])
                linear_extrude(2 * wall + 2, center = true)
                    hull()
                        for (z = [-(vent_height - vent_width) / 2, (vent_height - vent_width) / 2])
                            translate([0, z])
                                circle(d = vent_width);

    translate([length / 2, 0, usb_center_height])
        rotate([0, 90, 0])
            linear_extrude(2 * wall + 2, center = true)
                rounded_footprint(usb_height, usb_width, usb_corner_radius);
}
