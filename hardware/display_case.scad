// 0.96-inch display case, dimensions in mm. Both parts print with their
// outside faces on the bed. Screws pass through the front bezel and PCB
// into the rear posts; the four PCB holes must clear an M2 screw.
//
// The PCB hole spacing is approximate. Measure the glass, hole spacing,
// hole diameter and header before printing the final case.
// The open wire slot is for wires; check connector dimensions before assembly.
// Suggested starting hardware: four M2 x 8 mm flat-head wood screws.
// Check the screw head diameter, angle, and actual length before assembly.
// The rear center mounting screw enters from inside before installing the PCB.

part = "both"; // ["both", "front", "back", "assembly"]

pcb_width = 30;
pcb_height = 24;
pcb_thickness = 1;
pcb_clearance = 0.4; // Per side.
mount_spacing_x = 25;
mount_spacing_y = 18.5;

// Viewed from the display front, with the original header at the top.
view_width = 23;
view_height = 14;
view_right_margin = 1;
view_center_y = 0;
view_bevel = 0.5;

// Outside dimensions of the glass, not just its visible area.
glass_width = 28;
glass_height = 14;
glass_center_x = 0;
glass_center_y = 0;
glass_clearance = 0.2; // Per side.
glass_projection = 1.8;
glass_depth_clearance = 0.2;

// Solder joints on the header edge project from the PCB towards the bezel.
// The recess is centered 1.5 mm below the PCB's top edge; verify this position.
header_solder_projection = 1.5;
header_solder_clearance = 0.2;
header_recess_length = 20;
header_recess_width = 2;
header_recess_depth = 1.5;
header_recess_center_x = 0;
header_recess_center_y = pcb_height / 2 - 1.5;

// The ribbon-side strip starts at the left edge of the viewing opening.
// Inset both relief levels further into the bezel by display_inset.
ribbon_mask_width = 5;
ribbon_recess_depth = 0.5;
screen_recess_depth = 1;
display_inset = 1.5;

wall = 1.6;
front_thickness = 1.6;
back_thickness = 2;
rear_clearance = 6.8; // From PCB back to the inside of the rear cover.
boss_diameter = 4;
screw_clearance = 2.3;
head_diameter = 4;
head_angle = 90; // Flat-head countersink angle.
pilot_diameter = 1.6;
pilot_depth = 4.5;
wire_hole_diameter = 6.4;

$fn = 48;
epsilon = 0.01;
inner_width = pcb_width + 2 * pcb_clearance;
inner_height = pcb_height + 2 * pcb_clearance;
outer_width = inner_width + 2 * wall;
outer_height = inner_height + 2 * wall;
front_standoff = glass_projection + glass_depth_clearance - display_inset;
plate_thickness = front_thickness + screen_recess_depth;
front_height = plate_thickness + front_standoff;
back_height = back_thickness + rear_clearance + pcb_thickness + front_standoff;
glass_relief_floor = plate_thickness - display_inset;
ribbon_relief_floor = front_thickness + ribbon_recess_depth - display_inset;
countersink_depth = (head_diameter - screw_clearance) / (2 * tan(head_angle / 2));

// The front is printed face down, so front-view X coordinates are mirrored.
view_center_x = -(pcb_width / 2 - view_right_margin - view_width / 2);
ribbon_mask_x = view_center_x + view_width / 2;
glass_min_x = -glass_center_x - glass_width / 2 - glass_clearance;
glass_max_x = -glass_center_x + glass_width / 2 + glass_clearance;

assert(part == "both" || part == "front" || part == "back" || part == "assembly",
       "part must be both, front, back, or assembly");
assert(pilot_depth > 0 && pilot_depth <= rear_clearance,
       "Pilot holes must remain within the rear posts");
assert(pilot_diameter < screw_clearance && screw_clearance < boss_diameter,
       "Check screw and boss diameters");
assert(head_diameter > screw_clearance && head_angle > 0 && head_angle < 180 &&
       countersink_depth <= front_thickness && countersink_depth <= back_thickness,
       "Check countersink dimensions");
assert(wire_hole_diameter >= 6 && rear_clearance >= wire_hole_diameter + 0.2,
       "Wire slot must fit below the PCB with clearance");
assert(view_bevel >= 0 && view_bevel <= front_thickness,
       "Screen opening bevel must fit within the front face");
assert(display_inset >= 0 && front_standoff >= 0 &&
       glass_relief_floor > 0 && ribbon_relief_floor > view_bevel,
       "Display inset must leave a solid bezel and ribbon mask");
assert(header_recess_depth > 0 && header_recess_depth < plate_thickness &&
       header_recess_length > 0 && header_recess_width > 0,
       "Header recess dimensions must leave a solid bezel face");
assert(abs(header_recess_center_x) + header_recess_length / 2 <=
           mount_spacing_x / 2 - head_diameter / 2 &&
       abs(header_recess_center_y) + header_recess_width / 2 <= outer_height / 2,
       "Header recess must fit between screw heads and within the bezel");
assert(front_standoff + header_recess_depth >=
           header_solder_projection + header_solder_clearance,
       "Insufficient clearance between the PCB and bezel for header solder joints");
assert(ribbon_recess_depth >= 0 && ribbon_recess_depth <= screen_recess_depth,
       "Ribbon recess must be between zero and the screen recess depth");
assert(ribbon_mask_width > 0 && ribbon_mask_x >= glass_min_x &&
       ribbon_mask_x + ribbon_mask_width <= glass_max_x,
       "Ribbon mask must fit inside the glass outline");
assert(view_center_x - view_width / 2 >= -glass_center_x - glass_width / 2 &&
       view_center_x + view_width / 2 <= -glass_center_x + glass_width / 2 &&
       abs(view_center_y - glass_center_y) + view_height / 2 <= glass_height / 2,
       "Viewing opening must fit within the LCD outline");

module mounts() {
    for (x = [-mount_spacing_x / 2, mount_spacing_x / 2],
         y = [-mount_spacing_y / 2, mount_spacing_y / 2])
        translate([x, y, 0])
            children();
}

module front() {
    difference() {
        union() {
            translate([-outer_width / 2, -outer_height / 2, 0])
                cube([outer_width, outer_height, plate_thickness]);
            mounts()
                translate([0, 0, plate_thickness - epsilon])
                    cylinder(h = front_standoff + epsilon, d = boss_diameter);
        }

        translate([view_center_x - view_width / 2,
                   view_center_y - view_height / 2, -epsilon])
            cube([view_width, view_height, front_height + 2 * epsilon]);

        if (view_bevel > 0)
            union() {
                translate([view_center_x, view_center_y, 0])
                    linear_extrude(height = view_bevel,
                                   scale = [(view_width + 2 * view_bevel) / view_width,
                                            (view_height + 2 * view_bevel) / view_height])
                        square([view_width, view_height], center = true);
                translate([view_center_x - view_width / 2 - view_bevel,
                           view_center_y - view_height / 2 - view_bevel, view_bevel])
                    cube([view_width + 2 * view_bevel, view_height + 2 * view_bevel,
                          front_height - view_bevel + epsilon]);
            }

        // Clear the entire glass outline, including any overlap with a boss.
        translate([glass_min_x,
                   glass_center_y - glass_height / 2 - glass_clearance,
                   glass_relief_floor])
            cube([glass_width + 2 * glass_clearance,
                  glass_height + 2 * glass_clearance,
                  front_height - glass_relief_floor + epsilon]);

        translate([ribbon_mask_x,
                   glass_center_y - glass_height / 2 - glass_clearance,
                   ribbon_relief_floor])
            cube([ribbon_mask_width,
                  glass_height + 2 * glass_clearance,
                  front_height - ribbon_relief_floor + epsilon]);

        translate([-header_recess_center_x - header_recess_length / 2,
                   header_recess_center_y - header_recess_width / 2,
                   plate_thickness - header_recess_depth])
            cube([header_recess_length, header_recess_width,
                  header_recess_depth + epsilon]);

        mounts()
            union() {
                translate([0, 0, -epsilon])
                    cylinder(h = front_height + 2 * epsilon, d = screw_clearance);
                translate([0, 0, -epsilon])
                    cylinder(h = countersink_depth + epsilon,
                             d1 = head_diameter + 2 * epsilon, d2 = screw_clearance);
            }
    }
}

module back() {
    difference() {
        union() {
            difference() {
                translate([-outer_width / 2, -outer_height / 2, 0])
                    cube([outer_width, outer_height, back_height]);
                translate([-inner_width / 2, -inner_height / 2, back_thickness])
                    cube([inner_width, inner_height, back_height]);
            }
            mounts()
                translate([0, 0, back_thickness - epsilon])
                    cylinder(h = rear_clearance + epsilon, d = boss_diameter);
        }

        mounts()
            translate([0, 0, back_thickness + rear_clearance - pilot_depth])
                cylinder(h = pilot_depth + epsilon, d = pilot_diameter);

        // Flat-head mounting screw passes from the inside into the rear arm.
        translate([0, 0, -epsilon])
            cylinder(h = back_thickness + 2 * epsilon, d = screw_clearance);
        translate([0, 0, back_thickness - countersink_depth])
            cylinder(h = countersink_depth + epsilon,
                     d1 = screw_clearance, d2 = head_diameter + 2 * epsilon);

        // Rounded wire slot opens through the back's mating edge.
        translate([0, -outer_height / 2 - epsilon,
                   back_thickness + wire_hole_diameter / 2])
            rotate([-90, 0, 0])
                cylinder(h = wall + 2 * epsilon, d = wire_hole_diameter);
        translate([-wire_hole_diameter / 2, -outer_height / 2 - epsilon,
                   back_thickness + wire_hole_diameter / 2])
            cube([wire_hole_diameter, wall + 2 * epsilon, back_height]);
    }
}

if (part == "front")
    front();
else if (part == "back")
    back();
else if (part == "assembly") {
    color("dimgray") front();
    color("silver", 0.7)
        translate([0, 0, plate_thickness + back_height])
            rotate([0, 180, 0])
                back();
    // PCB preview only; not included in STL exports.
    %translate([-pcb_width / 2, -pcb_height / 2, front_height])
        cube([pcb_width, pcb_height, pcb_thickness]);
}
else {
    translate([-outer_width / 2 - 2, 0, 0]) front();
    translate([outer_width / 2 + 2, 0, 0]) back();
}
