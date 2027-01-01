// Three-EDF levitation base for the fan-robot MVP.
//
// Units: millimetres.  Geometry is defined in the original 70 mm EDF frame,
// then uniformly scaled to fan_diameter_mm at the export entry point.
// Servo envelopes and hardware mating features are compensated before scaling
// to retain their physical size.
// World frame: X/Y horizontal, Z up.  Fan station 0 is
// on +X; the other stations are 120 degrees counter-clockwise from it.
// Each station is a serial 2-DOF mechanism: the servo nearest the base turns
// the link around Y, then a second servo on that link turns the EDF around X.
// The EDF outlet is local +Z.

export_fn = is_undef(export_fn) ? 72 : export_fn;
$fn = export_fn;

// ---- Export selector ------------------------------------------------------
// "assembly" shows the complete concept; "base" is the printable base;
// "base_quadrant" exports one identical 120-degree base sector with one motor
// mount; "cradle" exports the three movable fan cradles; "connectors" isolates
// one assembled station;
// "connector" exports the selected printable connector; "fan_guard" exports
// one guarded placeholder.
part = is_undef(part) ? "assembly" : part;
connector_part = is_undef(connector_part) ? "yoke" : connector_part;
// The three sectors are identical.  This index only rotates the previewed
// export by 0, 120, or 240 degrees so the same file can be duplicated in a
// slicer and rotated into the complete base.
quadrant = is_undef(quadrant) ? 0 : quadrant;
// Export two lower_clamp and two upper_clamp pieces per station; export one
// lower_yoke, yoke, fan_clamp_left/right and fan_axis_drive hub per station.

/* [Assembly part visibility] */
// These switches affect assembly, cradle, and connectors views.  Dedicated
// printable-part exports selected with part/connector_part remain unchanged.
show_base = true;
show_lower_clamps = true;
show_lower_yokes = true;
show_yokes = true;
show_upper_clamps = true;
show_fan_clamp_left = true;
show_fan_clamp_right = true;
show_fan_drive_hubs = true;
show_fan_guards = true;

/* [Preview helper visibility] */
show_ball = true;
show_workspace = true;
show_axes = true;
show_servo_placeholders = true;
show_fasteners = true;
show_clamp_liners = true;

/* [Geometry] */

// Reference fastener schedule per station for the default 40 mm layout
// (length is measured below the screw head).  Thread diameters, head
// recesses, and nut traps stay at physical hardware size when the model is
// scaled; select the screw lengths again for the printed scale.
//   4 x M3x45 + M3 nuts in the lower servo deck: lower-servo body straps
//   4 x M3 screws + 2 mm spacers: lower_yoke to threaded lower-servo flange
//   1 x M5x30 + metal sleeve + thrust washers + locknut: lower passive pivot
//   4 x M3x25 + M3 nuts: lower_yoke to yoke
//   4 x M3x70 + M3 nuts captured in the yoke: upper-servo cage
//   4 x M3x10: upper metal turntable to keyed drive hub
//   1 x M3x30 + locknut: keyed drive hub axial retention
//   1 x M5x20 + thrust washers + locknut: upper passive axle retention
//   2 x M3x12 + M3 nuts: split EDF clamp ring
// Add threadlocker to metal-to-metal horn screws.  Do not thread a rotating
// shoulder screw tightly against printed plastic; retain it with the locknut.

// ---- MVP geometry ---------------------------------------------------------
reference_fan_diameter_mm = 70.0;
fan_diameter_mm = 40.0; // Nominal fan body, excluding the clamp liner allowance.
model_scale = fan_diameter_mm / reference_fan_diameter_mm;

// Metric fastener dimensions.  Nut traps include printing clearance.  Preserve
// this wall where the surrounding structural dimension is configurable.
m3_clearance_radius_mm = 1.7;
m3_head_radius_mm = 3.0;
m3_head_height_mm = 3.0;
m3_nut_flat_mm = 5.5;
m3_nut_height_mm = 2.4;
m3_nut_clearance_mm = 0.25;
m5_clearance_radius_mm = 2.7;
m5_head_radius_mm = 4.5;
m5_head_height_mm = 5.0;
m5_nut_flat_mm = 8.0;
m5_nut_height_mm = 5.0; // M5 nylon-insert locknut used at both pivots.
m5_nut_clearance_mm = 0.35;
nut_trap_wall_mm = 2.0;
pivot_sleeve_outer_radius_mm = 4.0;
pivot_running_clearance_mm = 0.2;
pivot_axial_clearance_mm = 0.25;
pivot_washer_thickness_mm = 1.0;
nut_corner_radius_factor = 1 / (2 * cos(30));
// M5 pivot locknuts remain on the accessible, non-rotating side.  Recessing
// them would remove too much material from the scaled pivot walls.

// The export scale applies after the model is built.  Divide hardware feature
// dimensions here so their physical size is unchanged in every export.
function fastener_feature_size(size_mm) = size_mm / model_scale;
function nut_trap_corner_radius_mm(flat_width_mm) =
    flat_width_mm * nut_corner_radius_factor;
function nut_trap_span_mm(flat_width_mm) =
    2 * (nut_trap_corner_radius_mm(flat_width_mm) + nut_trap_wall_mm);

m3_nut_trap_flat_mm = m3_nut_flat_mm + 2 * m3_nut_clearance_mm;
m3_nut_trap_height_mm = m3_nut_height_mm + 2 * m3_nut_clearance_mm;

fan_count = 3;
fan_azimuth_deg = [0, 120, 240];
fan_triangle_inradius_mm = 84.0;
fan_mount_radius_mm = 2 * fan_triangle_inradius_mm; // 168 mm circumradius

ball_diameter_mm = 40.0;
ball_center_z_mm = 180.0;

// Reference dimensions below use the original 70 mm EDF.  The default 40 mm
// target scales the fan and layout by 4/7.  Both servo bodies and their
// mounting clearances remain at physical hardware size.
fan_length_mm = 80.0;
fan_shell_wall_mm = 3.0;
fan_radius_mm = reference_fan_diameter_mm / 2;

// The simulated baseline is 0.82 rad (about 47 degrees) above horizontal.
// With the outlet on +Z, this is a -43 degree rotation around Y toward the
// centre of the arena.  The two servo angles are offsets from that pose.
fan_outlet_elevation_deg = 47.0;
fan_base_tilt_deg = -(90.0 - fan_outlet_elevation_deg);
// The serial-link length below places the EDF far enough from the lower servo
// to preserve the full two-axis motion envelope.
fan_y_deg = [0, 0, 0];  // lower servo, rotation around station Y
fan_x_deg = [0, 0, 0];  // upper/link servo, rotation around link X
gimbal_angle_limit_deg = 35.0;

// ---- Printed base ---------------------------------------------------------
base_inner_radius_mm = 120.0;
base_thickness_mm = 8.0;
base_quadrant_sector_angle_deg = 120.0;
perimeter_hole_radius_mm = 3.2;

// ---- STS3215 servo provisions --------------------------------------------
// The dimensions are a conservative envelope for the STS3215 case.  The body
// straps avoid assuming a particular mounting-ear shape.  The horn bolt circle
// remains parameterized because supplied horns differ between vendors.
sts3215_body_length_mm = 40.5;
sts3215_body_width_mm = 20.0;
sts3215_body_height_mm = 40.5;
lower_servo_body_length_mm = fastener_feature_size(sts3215_body_length_mm);
lower_servo_body_width_mm = fastener_feature_size(sts3215_body_width_mm);
lower_servo_body_height_mm = fastener_feature_size(sts3215_body_height_mm);
servo_mount_plate_thickness_mm = max(
    8.0,
    fastener_feature_size(m3_nut_trap_height_mm + 2 * nut_trap_wall_mm));
servo_mount_clearance_mm = 2.0;
servo_mount_overlap_mm = 1.0;

// The selected servo's mounting ears are deliberately not assumed here.  Two
// removable body straps hold the lower servo against locating rails, and an
// external cage holds the upper servo against its plate.  Measure the actual
// case and adjust these clearances before printing.
servo_case_clearance_mm = 0.8;
servo_clamp_liner_mm = 0.8;
lower_servo_deck_length_mm = lower_servo_body_length_mm +
    fastener_feature_size(2 * servo_mount_clearance_mm + 4.0);
base_servo_clamp_bar_width_mm = fastener_feature_size(10.0);
base_servo_clamp_bar_thickness_mm = fastener_feature_size(5.0);
// Keep the strap screws outside the rotating lower horn's swept circle.
base_servo_clamp_x_mm = fastener_feature_size(16.0);
// Leave 2 mm between the screw shanks and the full-size servo case.
base_servo_clamp_y_mm = lower_servo_body_height_mm / 2 +
    fastener_feature_size(m3_clearance_radius_mm + servo_mount_clearance_mm);
base_servo_deck_width_mm = max(
    90.0,
    2 * (base_servo_clamp_y_mm + fastener_feature_size(
        nut_trap_corner_radius_mm(m3_nut_trap_flat_mm) + nut_trap_wall_mm)));
base_servo_locator_height_mm = fastener_feature_size(5.0);
base_servo_locator_wall_mm = fastener_feature_size(3.0);
// Keep the lower horn above the deck and the upper rear yoke above the base
// inner rim at the -35 degree Y limit with the full-size lower servo mount.
lower_servo_riser_height_mm = fastener_feature_size(11.0);
base_y_servo_center_z_mm = base_thickness_mm + servo_mount_plate_thickness_mm +
                           lower_servo_body_width_mm / 2 -
                           servo_mount_overlap_mm +
                           lower_servo_riser_height_mm;
base_y_servo_axis_z_mm = base_y_servo_center_z_mm;
lower_yoke_side_x_mm = max(40.0, fastener_feature_size(40.0));
lower_yoke_cross_thickness_mm = max(
    8.0,
    fastener_feature_size(m3_nut_trap_height_mm + nut_trap_wall_mm));
lower_yoke_height_mm = 24.0;
// Put the threaded lower-servo flange on +Y and the passive pivot on -Y.
// Keep the rectangular rear yoke connection fixed while these ends swap sides.
lower_drive_side = 1;
lower_passive_side = -lower_drive_side;
lower_passive_flange_y_mm = lower_passive_side * fastener_feature_size(34.0);
lower_passive_support_width_mm = 56.0;
lower_passive_support_thickness_mm = 18.0;
lower_passive_pivot_gap_mm = fastener_feature_size(2.0);
lower_passive_support_inner_y_mm = lower_passive_flange_y_mm +
    lower_passive_side * (lower_yoke_cross_thickness_mm / 2 +
                          lower_passive_pivot_gap_mm);
lower_passive_support_y_mm = lower_passive_support_inner_y_mm +
    lower_passive_side * lower_passive_support_thickness_mm / 2;
lower_passive_support_outer_y_mm = lower_passive_support_y_mm +
    lower_passive_side * lower_passive_support_thickness_mm / 2;
lower_passive_support_bottom_z_mm = base_thickness_mm -
                                   servo_mount_overlap_mm;
lower_passive_support_height_mm = max(
    34.0,
    base_y_servo_axis_z_mm - lower_passive_support_bottom_z_mm +
        fastener_feature_size(m5_head_radius_mm + nut_trap_wall_mm));
lower_passive_support_center_z_mm = lower_passive_support_bottom_z_mm +
                                   lower_passive_support_height_mm / 2;
lower_passive_gusset_width_mm = 20.0;
// Start the gussets at the support's inner face so they do not enter the
// rotating lower-yoke flange envelope.
lower_passive_gusset_depth_mm = lower_passive_support_thickness_mm;
lower_passive_gusset_thickness_mm = 6.0;
lower_passive_bore_radius_mm = fastener_feature_size(
    pivot_sleeve_outer_radius_mm + pivot_running_clearance_mm);
lower_passive_sleeve_length_mm =
    (lower_yoke_cross_thickness_mm + lower_passive_pivot_gap_mm) * model_scale +
    pivot_washer_thickness_mm + pivot_axial_clearance_mm;
// Choose a standard 5 mm length increment, with 2 mm past the M5 locknut.
lower_passive_bolt_length_mm = 5 * ceil(
    (lower_passive_support_thickness_mm * model_scale +
     lower_passive_sleeve_length_mm + m5_nut_height_mm + 2.0) / 5);

// Keep the full-size lower servo decks and passive supports on the base even
// when the fan layout is scaled down.  The original outer radius is a minimum.
base_outer_radius_mm = max(
    208.0,
    sqrt(pow(fan_mount_radius_mm + lower_servo_deck_length_mm / 2, 2) +
         pow(base_servo_deck_width_mm / 2, 2)) + fastener_feature_size(2.0),
    sqrt(pow(fan_mount_radius_mm + lower_passive_support_width_mm / 2, 2) +
         pow(lower_passive_support_outer_y_mm, 2)) + fastener_feature_size(2.0));

// ---- Serial Y-then-X gimbal ----------------------------------------------
link_width_mm = 24.0;
link_thickness_mm = 12.0;
link_back_thickness_mm = 28.0;
motion_clearance_mm = 3.0;
// Offset the narrow foot toward +X: its old -X corner swept into the base.
link_foot_center_x_mm = 9.0;
link_foot_width_mm = 32.0;
link_foot_thickness_mm = 10.0;
link_foot_bolt_x_mm = 8.0;
link_foot_bolt_y_mm = 6.0;
gimbal_link_length_mm = 100.0;
fan_center_z_mm = base_y_servo_axis_z_mm +
                  gimbal_link_length_mm * cos(fan_base_tilt_deg);

// The moving Y-stage is a U-shaped yoke.  It runs behind the EDF and supports
// the driven X servo on one side and an M5 shoulder-bolt pivot on the other.
fan_ring_outer_radius_mm = fan_radius_mm + 6.0;
fan_clamp_liner_mm = 0.8;
fan_ring_inner_radius_mm = fan_radius_mm + fan_clamp_liner_mm;
fan_ring_width_mm = 24.0;
fan_ring_split_gap_mm = 2.0;
fan_ring_lug_y_mm = fan_ring_outer_radius_mm + 4.0;
fan_ring_lug_x_mm = fan_ring_split_gap_mm / 2 + 6.0;
fan_ring_lug_length_mm = 12.0;
fan_ring_lug_width_mm = max(
    12.0,
    fastener_feature_size(nut_trap_span_mm(m3_nut_trap_flat_mm)));
fan_ring_nut_entry_clearance_mm = 0.45;
fan_axis_mount_face_x_mm = fan_ring_outer_radius_mm;
fan_axis_clamp_boss_radius_mm = fastener_feature_size(12.0);
fan_axis_clamp_boss_depth_mm = fastener_feature_size(6.0);
fan_axis_shaft_overlap_mm = fastener_feature_size(2.0);
fan_axis_journal_radius_mm = fastener_feature_size(7.5);
fan_axis_shoulder_length_mm = fastener_feature_size(3.0);
fan_axis_journal_clearance_mm = fastener_feature_size(0.25);
fan_axis_yoke_bore_radius_mm = fan_axis_journal_radius_mm +
                               fan_axis_journal_clearance_mm;
upper_servo_plate_thickness_mm = fastener_feature_size(8.0);
fan_axis_ring_to_yoke_gap_mm = fastener_feature_size(4.0);
yoke_side_x_mm = fan_axis_mount_face_x_mm + fan_axis_ring_to_yoke_gap_mm +
                 upper_servo_plate_thickness_mm / 2;
fan_axis_yoke_outer_x_mm = yoke_side_x_mm + upper_servo_plate_thickness_mm / 2;
fan_axis_axial_clearance_mm = fastener_feature_size(0.5);
fan_drive_key_size_mm = fastener_feature_size(7.0);
fan_drive_key_clearance_mm = fastener_feature_size(0.25);
fan_drive_key_length_mm = fastener_feature_size(6.0);
fan_drive_hub_thickness_mm = fastener_feature_size(7.0);
fan_drive_hub_inner_x_mm = fan_axis_yoke_outer_x_mm +
                           fan_axis_axial_clearance_mm;
fan_drive_hub_outer_x_mm = fan_drive_hub_inner_x_mm +
                           fan_drive_hub_thickness_mm;
fan_drive_key_end_x_mm = fan_drive_hub_inner_x_mm + fan_drive_key_length_mm;
fan_drive_cross_bolt_x_mm = fan_drive_hub_inner_x_mm +
                            fan_drive_key_length_mm / 2;
fan_passive_axle_outer_x_mm = fan_axis_yoke_outer_x_mm +
                              fan_axis_axial_clearance_mm;
// The rear beam must clear the whole X-axis sweep, including the split lugs.
fan_clamp_sweep_radius_mm = sqrt(
    pow(fan_ring_lug_y_mm + fan_ring_lug_width_mm / 2, 2) +
    pow(fan_ring_width_mm / 2, 2));
fan_guard_sweep_radius_mm = sqrt(pow(fan_radius_mm + 3, 2) +
                                      pow(fan_length_mm / 2 + 4, 2));
yoke_back_y_mm = -max(
    max(fan_clamp_sweep_radius_mm,
        (fan_radius_mm + 3) * cos(gimbal_angle_limit_deg) +
            (fan_length_mm / 2 + 4) * sin(gimbal_angle_limit_deg)) +
        link_back_thickness_mm / 2 + motion_clearance_mm,
    abs(lower_passive_support_outer_y_mm) +
        link_back_thickness_mm / 2 + motion_clearance_mm);
lower_horn_center_y_mm = lower_drive_side *
    (lower_servo_body_height_mm / 2 + fastener_feature_size(5.25));
lower_horn_spacer_mm = fastener_feature_size(2.0);
lower_drive_flange_y_mm = lower_horn_center_y_mm + lower_drive_side *
    (fastener_feature_size(1.5) + lower_horn_spacer_mm +
     lower_yoke_cross_thickness_mm / 2);
// The rear four-hole yoke connection stays on -Y even when the drive and
// passive round flanges exchange sides.
lower_yoke_rear_flange_y_mm = min(lower_drive_flange_y_mm,
                                  lower_passive_flange_y_mm);
lower_yoke_rear_arm_x_mm = lower_passive_support_width_mm / 2 +
                           link_thickness_mm / 2 + motion_clearance_mm;
lower_yoke_rear_elbow_y_mm = lower_passive_support_outer_y_mm +
    lower_passive_side * (lower_yoke_cross_thickness_mm / 2 +
                          motion_clearance_mm);
drive_center_access_radius_mm = fastener_feature_size(3.5);
// ST3215 metal turntable interface.  These are physical dimensions; the
// reference-model values are compensated so the exported STL remains aligned
// after the global fan-diameter scale is applied.
servo_turntable_diameter_mm = 19.9;
servo_turntable_hole_circle_radius_mm = 6.0;
servo_turntable_hole_diameter_mm = 2 * m3_clearance_radius_mm;
servo_turntable_hole_angles_deg = [45 : 90 : 315];
servo_turntable_flange_radius_mm =
    fastener_feature_size(servo_turntable_diameter_mm / 2);
drive_bolt_circle_radius_mm =
    fastener_feature_size(servo_turntable_hole_circle_radius_mm);
// Move each fan-axis drive hole 2 mm outward from its original bolt circle.
fan_drive_hub_hole_outward_offset_mm = fastener_feature_size(2.0);
fan_drive_hub_bolt_circle_radius_mm =
    drive_bolt_circle_radius_mm + fan_drive_hub_hole_outward_offset_mm;
drive_bolt_hole_radius_mm =
    fastener_feature_size(servo_turntable_hole_diameter_mm / 2);
// The lower turntable holes are M3 threaded.  Its mating yoke therefore needs
// four clearance holes and enough printed wall around them, but no nut traps.
lower_yoke_flange_hole_radius_mm = screw_hole_radius(m3_clearance_radius_mm);
lower_yoke_drive_flange_radius_mm = drive_bolt_circle_radius_mm +
                                    lower_yoke_flange_hole_radius_mm +
                                    fastener_feature_size(2.0);
fan_drive_hub_radius_mm = fastener_feature_size(12.5);
// Keep the 2 mm outer wall, while the 6 mm hole circle leaves a 0.55 mm
// gap between the M3 clearance holes and the 7 mm keyed socket.
fan_drive_hub_wall_mm = fastener_feature_size(2.0);
fan_drive_hub_key_wall_mm = fastener_feature_size(0.4);
// The passive lower-yoke pivot is independent of the servo turntable.
lower_passive_flange_radius_mm = 12.0;

// The X-axis servo remains outside the fan clamp.  Its metal turntable bolts
// to a removable keyed hub after the clamp's long axle passes through the yoke.
upper_servo_body_length_mm = fastener_feature_size(sts3215_body_length_mm);
upper_servo_body_width_mm = fastener_feature_size(sts3215_body_width_mm);
upper_servo_body_height_mm = fastener_feature_size(sts3215_body_height_mm);
upper_servo_clamp_liner_mm = fastener_feature_size(servo_clamp_liner_mm);
servo_turntable_to_case_mm = fastener_feature_size(2.0);
x_servo_body_offset_x_mm = fan_drive_hub_outer_x_mm +
                           servo_turntable_to_case_mm +
                           upper_servo_clamp_liner_mm +
                           upper_servo_body_height_mm / 2;
x_servo_plate_x_mm = yoke_side_x_mm;
upper_servo_clamp_y_mm = fastener_feature_size(16.0);
upper_servo_clamp_z_mm = fastener_feature_size(18.0);
upper_servo_plate_wall_mm = fastener_feature_size(4.0);
upper_servo_plate_width_mm = max(
    fastener_feature_size(44.0),
    2 * (upper_servo_clamp_y_mm +
         screw_hole_radius(m3_clearance_radius_mm) +
         upper_servo_plate_wall_mm));
upper_servo_plate_height_mm = max(
    fastener_feature_size(sts3215_body_length_mm + 10.0),
    2 * (upper_servo_clamp_z_mm +
         screw_hole_radius(m3_clearance_radius_mm) +
         upper_servo_plate_wall_mm));
// Recess the driven-side yoke plate instead of adding an external frame.  The
// remaining floor keeps the plate stiff while the original plate perimeter
// locates the STS3215 body in Y/Z before the clamp bars are tightened.
upper_servo_recess_clearance_mm =
    fastener_feature_size(servo_case_clearance_mm);
upper_servo_recess_depth_mm = fastener_feature_size(3.0);
upper_servo_recess_corner_radius_mm = fastener_feature_size(3.0);
upper_servo_recess_width_mm = upper_servo_body_width_mm +
                              2 * upper_servo_recess_clearance_mm;
upper_servo_recess_height_mm = upper_servo_body_length_mm +
                               2 * upper_servo_recess_clearance_mm;
upper_passive_plate_wall_mm = fastener_feature_size(4.0);
upper_passive_plate_height_mm = max(
    34.0,
    2 * (fan_axis_yoke_bore_radius_mm + upper_passive_plate_wall_mm));
upper_servo_clamp_bar_thickness_mm = max(
    fastener_feature_size(5.0),
    fastener_feature_size(m3_nut_height_mm + m3_nut_clearance_mm +
                          nut_trap_wall_mm));
upper_servo_clamp_bar_width_mm = max(
    fastener_feature_size(10.0),
    fastener_feature_size(nut_trap_span_mm(m3_nut_trap_flat_mm)));
upper_servo_clamp_x_mm = x_servo_body_offset_x_mm +
                         upper_servo_body_height_mm / 2 +
                         upper_servo_clamp_liner_mm +
                         upper_servo_clamp_bar_thickness_mm / 2;

// ---- Preview colours ------------------------------------------------------
base_colour = [0.28, 0.31, 0.35];
fan_colour = [0.12, 0.38, 0.72];
gimbal_colour = [0.95, 0.55, 0.10];
axis_colour = [0.95, 0.20, 0.12];
ball_colour = [0.96, 0.96, 0.96];
hardware_colour = [0.72, 0.74, 0.77];
nut_colour = [0.33, 0.35, 0.38];
liner_colour = [0.08, 0.08, 0.08];

assert(model_scale > 0, "Fan diameter must be positive");
assert(servo_turntable_diameter_mm / 2 >
           servo_turntable_hole_circle_radius_mm +
               servo_turntable_hole_diameter_mm / 2,
       "ST3215 turntable holes extend beyond the flange");
assert(fan_count == 3, "The MVP layout requires exactly three EDF stations");
assert(fan_mount_radius_mm > fan_radius_mm + 20,
       "Fan stations must leave clearance around the centre opening");
assert(base_outer_radius_mm >= fan_mount_radius_mm +
                                    lower_passive_support_width_mm / 2 + 2);
assert(sqrt(pow(fan_mount_radius_mm +
                    lower_passive_support_width_mm / 2, 2) +
            pow(lower_passive_support_y_mm +
                    lower_passive_support_thickness_mm / 2, 2)) <=
           base_outer_radius_mm,
       "Lower passive support extends beyond the base annulus");
assert(base_inner_radius_mm > ball_diameter_mm / 2);
assert(fan_ring_inner_radius_mm > fan_radius_mm);
assert(gimbal_link_length_mm > 0);
assert(sqrt(pow(fan_mount_radius_mm +
                    lower_servo_deck_length_mm / 2, 2) +
            pow(base_servo_deck_width_mm / 2, 2)) <= base_outer_radius_mm,
       "Lower-servo deck extends beyond the base annulus");
assert(yoke_side_x_mm > fan_ring_outer_radius_mm);
assert(fan_axis_shoulder_length_mm < fan_axis_ring_to_yoke_gap_mm,
       "Fan axle shoulder collides with the yoke");
assert(fan_axis_journal_radius_mm >
           fastener_feature_size(nut_trap_corner_radius_mm(
               m5_nut_flat_mm + 2 * m5_nut_clearance_mm) + 2.0),
       "Passive axle has too little wall around the M5 locknut");
assert(fan_drive_key_size_mm / 2 >
           screw_hole_radius(m3_clearance_radius_mm) +
           fastener_feature_size(1.5),
       "Drive key has too little wall around the retention bolt");
assert(fan_drive_hub_radius_mm >=
           fan_drive_hub_bolt_circle_radius_mm + drive_bolt_hole_radius_mm +
           fan_drive_hub_wall_mm,
       "Drive hub has too little wall around the turntable bolts");
assert(fan_drive_hub_bolt_circle_radius_mm - fan_drive_key_size_mm / 2 -
           fan_drive_key_clearance_mm - drive_bolt_hole_radius_mm >=
           fan_drive_hub_key_wall_mm,
       "Drive hub has too little wall between the key and turntable bolts");
assert(upper_passive_plate_height_mm / 2 - fan_axis_yoke_bore_radius_mm >=
           upper_passive_plate_wall_mm,
       "Passive yoke plate has too little wall around the axle bore");
assert(upper_servo_plate_width_mm / 2 - fan_axis_yoke_bore_radius_mm >=
           upper_servo_plate_wall_mm,
       "Servo yoke plate has too little side wall around the axle bore");
assert(upper_servo_plate_height_mm / 2 - fan_axis_yoke_bore_radius_mm >=
           upper_servo_plate_wall_mm,
       "Servo yoke plate has too little top/bottom wall around the axle bore");
assert(upper_servo_recess_depth_mm < upper_servo_plate_thickness_mm,
       "Upper-servo recess must leave a floor in the yoke plate");
assert(upper_servo_recess_width_mm <= upper_servo_plate_width_mm,
       "Upper-servo recess is wider than the yoke plate");
assert(upper_servo_recess_height_mm <= upper_servo_plate_height_mm,
       "Upper-servo recess is taller than the yoke plate");
assert(upper_servo_recess_corner_radius_mm <
           min(upper_servo_recess_width_mm,
               upper_servo_recess_height_mm) / 2,
       "Upper-servo recess corner radius is too large");
assert(upper_servo_clamp_x_mm + upper_servo_clamp_bar_thickness_mm / 2 -
           (x_servo_plate_x_mm - upper_servo_plate_thickness_mm / 2) <=
           fastener_feature_size(70.0),
       "Upper servo cage requires bolts longer than M3x70");
assert(abs(lower_passive_support_inner_y_mm - lower_passive_flange_y_mm) >=
       lower_yoke_cross_thickness_mm / 2 +
           fastener_feature_size(pivot_washer_thickness_mm +
                                 pivot_axial_clearance_mm),
       "Lower passive support collides with the rotating yoke");
assert(lower_passive_flange_radius_mm - lower_passive_bore_radius_mm >=
           fastener_feature_size(nut_trap_wall_mm),
       "Lower passive flange has too little wall around the sleeve");
assert(base_servo_clamp_y_mm - screw_hole_radius(m3_clearance_radius_mm) >=
           lower_servo_body_height_mm / 2 +
               fastener_feature_size(servo_mount_clearance_mm) - 0.001,
       "Lower clamp screws collide with the servo case");
assert(base_y_servo_axis_z_mm - lower_yoke_drive_flange_radius_mm >
           base_thickness_mm + servo_mount_plate_thickness_mm -
               servo_mount_overlap_mm,
       "Lower drive flange collides with the servo deck");
assert(abs(lower_drive_side) == 1,
       "lower_drive_side must be -1 or 1");
assert(lower_yoke_side_x_mm - link_thickness_mm / 2 >
       sqrt(pow(lower_servo_body_length_mm / 2, 2) +
            pow(lower_servo_body_width_mm / 2, 2)) +
           fastener_feature_size(servo_case_clearance_mm),
       "Lower yoke cannot rotate around the full-size servo");
assert(len(fan_y_deg) == fan_count);
assert(len(fan_x_deg) == fan_count);
for (angle = fan_y_deg)
  assert(abs(angle) <= gimbal_angle_limit_deg,
         "fan_y_deg exceeds the nominal gimbal range");
for (angle = fan_x_deg)
  assert(abs(angle) <= gimbal_angle_limit_deg,
         "fan_x_deg exceeds the nominal gimbal range");

function xy_at(radius, angle_deg) =
    [radius * cos(angle_deg), radius * sin(angle_deg)];

// Compensate only the transverse size of a screw through-hole; its position
// and cutting depth still follow the uniformly scaled supporting structure.
function screw_hole_radius(radius) = radius / model_scale;

module x_cylinder(radius, height, centered = true) {
  rotate([0, 90, 0])
    cylinder(r = radius, h = height, center = centered);
}

module y_cylinder(radius, height, centered = true) {
  rotate([90, 0, 0])
    cylinder(r = radius, h = height, center = centered);
}

module z_annulus(outer_radius, inner_radius, height, centered = false) {
  difference() {
    cylinder(r = outer_radius, h = height, center = centered);
    cylinder(r = inner_radius, h = height + 2, center = centered);
  }
}

// A sector is bounded by two radial seams and the circular base perimeter.
// The sampled arc supplies the true circular outer edge; the annulus supplies
// the inner opening.
module radial_sector_wedge(radius, angle_deg, height) {
  linear_extrude(height = height)
    polygon(points = concat(
      [[0, 0]],
      [for (angle = [-angle_deg / 2 : 1 : angle_deg / 2])
        [radius * cos(angle), radius * sin(angle)]]
    ));
}

module annular_sector(outer_radius, inner_radius, angle_deg, height) {
  intersection() {
    z_annulus(outer_radius, inner_radius, height);
    translate([0, 0, -1])
      radial_sector_wedge(outer_radius, angle_deg, height + 2);
  }
}

module x_hex_prism(flat_width, height, centered = true) {
  rotate([0, 90, 0])
    cylinder(r = fastener_feature_size(flat_width) * nut_corner_radius_factor,
             h = fastener_feature_size(height), center = centered, $fn = 6);
}

module y_hex_prism(flat_width, height, centered = true) {
  rotate([90, 0, 0])
    cylinder(r = fastener_feature_size(flat_width) * nut_corner_radius_factor,
             h = fastener_feature_size(height), center = centered, $fn = 6);
}

module z_hex_prism(flat_width, height, centered = true) {
  cylinder(r = fastener_feature_size(flat_width) * nut_corner_radius_factor,
           h = fastener_feature_size(height), center = centered, $fn = 6);
}

// Fasteners are preview-only.  Origins are at the underside of each head and
// the shafts extend in the named direction.
module m3_bolt_z_down_preview(length) {
  if (show_fasteners)
    %color(hardware_colour) {
      translate([0, 0, -length / 2])
        cylinder(r = fastener_feature_size(1.5), h = length, center = true);
      translate([0, 0, fastener_feature_size(m3_head_height_mm) / 2])
        cylinder(r = fastener_feature_size(m3_head_radius_mm),
                 h = fastener_feature_size(m3_head_height_mm), center = true);
    }
}

module m3_bolt_x_positive_preview(length) {
  if (show_fasteners)
    %color(hardware_colour) {
      translate([length / 2, 0, 0])
        x_cylinder(fastener_feature_size(1.5), length, true);
      translate([-fastener_feature_size(m3_head_height_mm) / 2, 0, 0])
        x_cylinder(fastener_feature_size(m3_head_radius_mm),
                   fastener_feature_size(m3_head_height_mm), true);
    }
}

module m3_bolt_x_negative_preview(length) {
  rotate([0, 0, 180])
    m3_bolt_x_positive_preview(length);
}

module m3_bolt_y_negative_preview(length) {
  if (show_fasteners)
    %color(hardware_colour) {
      translate([0, -length / 2, 0])
        y_cylinder(fastener_feature_size(1.5), length, true);
      translate([0, fastener_feature_size(m3_head_height_mm) / 2, 0])
        y_cylinder(fastener_feature_size(m3_head_radius_mm),
                   fastener_feature_size(m3_head_height_mm), true);
    }
}

module m3_bolt_y_positive_preview(length) {
  rotate([0, 0, 180])
    m3_bolt_y_negative_preview(length);
}

module m5_bolt_x_positive_preview(length) {
  if (show_fasteners)
    %color(hardware_colour) {
      translate([length / 2, 0, 0])
        x_cylinder(fastener_feature_size(2.5), length, true);
      translate([-fastener_feature_size(m5_head_height_mm) / 2, 0, 0])
        x_cylinder(fastener_feature_size(m5_head_radius_mm),
                   fastener_feature_size(m5_head_height_mm), true);
    }
}

module m5_bolt_y_negative_preview(length) {
  if (show_fasteners)
    %color(hardware_colour) {
      translate([0, -length / 2, 0])
        y_cylinder(fastener_feature_size(2.5), length, true);
      translate([0, fastener_feature_size(m5_head_height_mm) / 2, 0])
        y_cylinder(fastener_feature_size(m5_head_radius_mm),
                   fastener_feature_size(m5_head_height_mm), true);
    }
}

module m5_bolt_y_positive_preview(length) {
  rotate([0, 0, 180])
    m5_bolt_y_negative_preview(length);
}

module m3_nut_z_preview() {
  if (show_fasteners)
    %color(nut_colour)
      z_hex_prism(m3_nut_flat_mm, m3_nut_height_mm, true);
}

module m3_nut_x_preview() {
  if (show_fasteners)
    %color(nut_colour)
      x_hex_prism(m3_nut_flat_mm, m3_nut_height_mm, true);
}

module m3_nut_y_preview() {
  if (show_fasteners)
    %color(nut_colour)
      y_hex_prism(m3_nut_flat_mm, m3_nut_height_mm, true);
}

module m5_nut_x_preview() {
  if (show_fasteners)
    %color(nut_colour)
      x_hex_prism(m5_nut_flat_mm, m5_nut_height_mm, true);
}

module m5_nut_y_preview() {
  if (show_fasteners)
    %color(nut_colour)
      y_hex_prism(m5_nut_flat_mm, m5_nut_height_mm, true);
}

module servo_envelope(center, shaft_axis = "z", shaft_direction = -1) {
  // Preview-only body; the percent modifier keeps it out of STL exports.
  if (show_servo_placeholders)
    %color([0.72, 0.72, 0.76], 0.45)
      translate(center) {
        if (shaft_axis == "x") {
          rotate([0, 90, 0])
            cube([upper_servo_body_length_mm,
                  upper_servo_body_width_mm,
                  upper_servo_body_height_mm], center = true);
          translate([-upper_servo_body_height_mm / 2 -
                         fastener_feature_size(2.0), 0, 0])
            x_cylinder(fastener_feature_size(3.0),
                       fastener_feature_size(4.0), true);
        } else if (shaft_axis == "y") {
          rotate([90, 0, 0])
            cube([lower_servo_body_length_mm,
                  lower_servo_body_width_mm,
                  lower_servo_body_height_mm], center = true);
          translate([0, shaft_direction *
                         (lower_servo_body_height_mm / 2 +
                          fastener_feature_size(2.0)), 0])
            y_cylinder(fastener_feature_size(3.0),
                       fastener_feature_size(4.0), true);
        } else {
          cube([lower_servo_body_length_mm,
                lower_servo_body_width_mm,
                lower_servo_body_height_mm], center = true);
          translate([0, 0, lower_servo_body_height_mm / 2 +
                          fastener_feature_size(2.0)])
            cylinder(r = fastener_feature_size(3.0),
                     h = fastener_feature_size(4.0), center = true);
        }
      }
}

module base_y_servo_mount(clearance_holes = true) {
  deck_length = lower_servo_deck_length_mm;
  deck_bottom_z = base_thickness_mm - servo_mount_overlap_mm;
  deck_top_z = deck_bottom_z + servo_mount_plate_thickness_mm;
  nut_center_z = deck_top_z - fastener_feature_size(
      nut_trap_wall_mm + m3_nut_trap_height_mm / 2);
  support_outer_y = lower_passive_support_y_mm +
                    lower_passive_side *
                        lower_passive_support_thickness_mm / 2;
  support_bridge_start_y = lower_passive_side * 24;
  difference() {
    union() {
      translate([-deck_length / 2, -base_servo_deck_width_mm / 2, deck_bottom_z])
        cube([deck_length, base_servo_deck_width_mm,
              servo_mount_plate_thickness_mm]);
      translate([0, 0, deck_top_z +
                         (lower_servo_riser_height_mm - servo_mount_overlap_mm) / 2])
        cube([lower_servo_body_length_mm +
                  fastener_feature_size(2 * servo_mount_clearance_mm),
              lower_servo_body_height_mm - 2 * motion_clearance_mm,
              lower_servo_riser_height_mm + servo_mount_overlap_mm], center = true);
      translate([-lower_passive_support_width_mm / 2,
                 min(support_bridge_start_y, support_outer_y), 0])
        cube([lower_passive_support_width_mm,
              abs(support_outer_y - support_bridge_start_y),
              base_thickness_mm]);
      for (x_sign = [-1, 1])
        translate([x_sign * (lower_servo_body_length_mm / 2 +
                             fastener_feature_size(servo_case_clearance_mm) +
                             base_servo_locator_wall_mm / 2),
                   0, deck_top_z - servo_mount_overlap_mm +
                          lower_servo_riser_height_mm +
                          base_servo_locator_height_mm / 2 - 0.6])
          cube([base_servo_locator_wall_mm,
                lower_servo_body_height_mm +
                    fastener_feature_size(2 * servo_case_clearance_mm),
                base_servo_locator_height_mm], center = true);
      translate([0, lower_passive_support_y_mm,
                 lower_passive_support_center_z_mm])
        cube([lower_passive_support_width_mm,
              lower_passive_support_thickness_mm,
              lower_passive_support_height_mm], center = true);
      for (x_sign = [-1, 1])
        hull() {
          // A full-height triangular web keeps the pivot upright during
          // loading and gives the part a printable 45-50 degree transition.
          translate([x_sign * (lower_passive_support_width_mm / 2 -
                               lower_passive_gusset_width_mm / 2),
                     support_outer_y - lower_passive_side *
                         lower_passive_gusset_depth_mm / 2,
                     lower_passive_support_bottom_z_mm +
                         lower_passive_gusset_thickness_mm / 2])
            cube([lower_passive_gusset_width_mm,
                  lower_passive_gusset_depth_mm,
                  lower_passive_gusset_thickness_mm], center = true);
          translate([x_sign * (lower_passive_support_width_mm / 2 -
                               lower_passive_gusset_width_mm / 2),
                     support_outer_y - lower_passive_side *
                         lower_passive_gusset_thickness_mm / 2,
                     lower_passive_support_center_z_mm])
            cube([lower_passive_gusset_width_mm,
                  lower_passive_gusset_thickness_mm,
                  lower_passive_support_height_mm], center = true);
        }
    }
    for (x_sign = [-1, 1])
      for (y_offset = [-base_servo_clamp_y_mm, base_servo_clamp_y_mm]) {
        if (clearance_holes)
          translate([x_sign * base_servo_clamp_x_mm, y_offset, -1])
            cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
                     h = deck_top_z + lower_servo_riser_height_mm + 2);
        // The lower clamp bar is a plain through-hole part.  Capture its M3
        // nut in the fixed base deck so the bar can be fitted first.
        translate([x_sign * base_servo_clamp_x_mm, y_offset, nut_center_z])
          z_hex_prism(m3_nut_trap_flat_mm, m3_nut_trap_height_mm, true);
        slot_length = deck_length / 2 - base_servo_clamp_x_mm + 1;
        translate([x_sign * (base_servo_clamp_x_mm + slot_length / 2),
                   y_offset, nut_center_z])
          cube([slot_length,
                fastener_feature_size(m3_nut_trap_flat_mm),
                fastener_feature_size(m3_nut_trap_height_mm)], center = true);
      }
    translate([0, lower_passive_support_y_mm, base_y_servo_axis_z_mm])
      y_cylinder(screw_hole_radius(m5_clearance_radius_mm),
                 lower_passive_support_thickness_mm + 2, true);
  }
}

module base_servo_clamp_bar() {
  difference() {
    cube([base_servo_clamp_bar_width_mm,
          2 * base_servo_clamp_y_mm + fastener_feature_size(8.0),
          base_servo_clamp_bar_thickness_mm], center = true);
    for (y_offset = [-base_servo_clamp_y_mm, base_servo_clamp_y_mm])
      translate([0, y_offset, 0])
        cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
                 h = base_servo_clamp_bar_thickness_mm + 2, center = true);
  }
}

module base_y_servo_clamp_assembly() {
  servo_top_z = base_y_servo_center_z_mm + lower_servo_body_width_mm / 2;
  clamp_center_z = servo_top_z + fastener_feature_size(servo_clamp_liner_mm) +
                   base_servo_clamp_bar_thickness_mm / 2;
  deck_center_z = base_thickness_mm + servo_mount_plate_thickness_mm / 2 -
                  servo_mount_overlap_mm;
  deck_top_z = deck_center_z + servo_mount_plate_thickness_mm / 2;
  nut_center_z = deck_top_z - fastener_feature_size(
      nut_trap_wall_mm + m3_nut_trap_height_mm / 2);

  if (show_lower_clamps) {
    color(gimbal_colour)
      for (x_offset = [-base_servo_clamp_x_mm, base_servo_clamp_x_mm])
        translate([x_offset, 0, clamp_center_z])
          base_servo_clamp_bar();

    if (show_clamp_liners)
      %color(liner_colour)
        for (x_offset = [-base_servo_clamp_x_mm, base_servo_clamp_x_mm])
          translate([x_offset, 0, servo_top_z +
                                fastener_feature_size(servo_clamp_liner_mm / 2)])
            cube([base_servo_clamp_bar_width_mm - 1,
                  lower_servo_body_height_mm,
                  fastener_feature_size(servo_clamp_liner_mm)], center = true);

    for (x_offset = [-base_servo_clamp_x_mm, base_servo_clamp_x_mm])
      for (y_offset = [-base_servo_clamp_y_mm, base_servo_clamp_y_mm]) {
        translate([x_offset, y_offset,
                   clamp_center_z + base_servo_clamp_bar_thickness_mm / 2])
          m3_bolt_z_down_preview(fastener_feature_size(45.0));
        translate([x_offset, y_offset, nut_center_z])
          m3_nut_z_preview();
      }
  }

  servo_envelope([0, 0, base_y_servo_center_z_mm], "y",
                 lower_drive_side);
}

module lower_yoke() {
  difference() {
    union() {
      for (flange_y = [lower_drive_flange_y_mm, lower_passive_flange_y_mm]) {
        translate([0, flange_y, 0])
          y_cylinder(flange_y == lower_drive_flange_y_mm ?
                         lower_yoke_drive_flange_radius_mm :
                         lower_passive_flange_radius_mm,
                     lower_yoke_cross_thickness_mm);
        translate([lower_yoke_side_x_mm / 2, flange_y, 0])
          cube([lower_yoke_side_x_mm, lower_yoke_cross_thickness_mm,
                lower_yoke_height_mm], center = true);
      }
      translate([lower_yoke_side_x_mm,
                 (lower_drive_flange_y_mm + lower_passive_flange_y_mm) / 2, 0])
        cube([link_thickness_mm,
              abs(lower_passive_flange_y_mm - lower_drive_flange_y_mm) +
                  lower_yoke_cross_thickness_mm,
              lower_yoke_height_mm], center = true);
      // Keep the rear four-hole connection fixed, then route its supporting
      // arm around the outside corner of the passive base support.
      hull() {
        translate([lower_yoke_rear_arm_x_mm,
                   lower_yoke_rear_elbow_y_mm, 0])
          cube([link_thickness_mm, lower_yoke_cross_thickness_mm,
                lower_yoke_height_mm], center = true);
        // Land inside the rear seat even when the servo-side arm is widened.
        translate([link_foot_center_x_mm, yoke_back_y_mm, 0])
          cube([link_thickness_mm, lower_yoke_cross_thickness_mm,
                lower_yoke_height_mm], center = true);
      }
      hull() {
        translate([lower_yoke_rear_arm_x_mm,
                   lower_yoke_rear_elbow_y_mm, 0])
          cube([link_thickness_mm, lower_yoke_cross_thickness_mm,
                lower_yoke_height_mm], center = true);
        translate([lower_yoke_rear_arm_x_mm,
                   lower_yoke_rear_flange_y_mm, 0])
          cube([link_thickness_mm, lower_yoke_cross_thickness_mm,
                lower_yoke_height_mm], center = true);
      }
      translate([link_foot_center_x_mm, yoke_back_y_mm, 0])
        cube([link_foot_width_mm, link_back_thickness_mm,
              lower_yoke_height_mm], center = true);
    }
    translate([0, lower_drive_flange_y_mm, 0])
      y_cylinder(drive_center_access_radius_mm,
                 lower_yoke_cross_thickness_mm + 2);
    for (angle = servo_turntable_hole_angles_deg)
      translate([drive_bolt_circle_radius_mm * cos(angle),
                 lower_drive_flange_y_mm,
                 drive_bolt_circle_radius_mm * sin(angle)])
        y_cylinder(lower_yoke_flange_hole_radius_mm,
                   lower_yoke_cross_thickness_mm + 2);
    translate([0, lower_passive_flange_y_mm, 0])
      y_cylinder(lower_passive_bore_radius_mm,
                 lower_yoke_cross_thickness_mm + 2);
    // Keep the rectangular four-hole seat as plain through-holes.  The nuts
    // remain external instead of being captured in recesses in the lower yoke.
    for (x_offset = [-link_foot_bolt_x_mm, link_foot_bolt_x_mm])
      for (y_offset = [-link_foot_bolt_y_mm, link_foot_bolt_y_mm])
        translate([link_foot_center_x_mm + x_offset, yoke_back_y_mm + y_offset, 0])
          cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
                   h = lower_yoke_height_mm + 2, center = true);
  }
}

module gimbal_link() {
  foot_bottom_z = lower_yoke_height_mm / 2;
  difference() {
    union() {
      translate([link_foot_center_x_mm, yoke_back_y_mm, foot_bottom_z + link_foot_thickness_mm / 2])
        cube([link_foot_width_mm, link_back_thickness_mm,
              link_foot_thickness_mm], center = true);
      translate([0, yoke_back_y_mm, (foot_bottom_z + gimbal_link_length_mm) / 2])
        cube([link_width_mm, link_back_thickness_mm,
              gimbal_link_length_mm - foot_bottom_z], center = true);
      translate([0, yoke_back_y_mm, gimbal_link_length_mm])
        cube([2 * yoke_side_x_mm + upper_servo_plate_thickness_mm,
              link_back_thickness_mm, link_thickness_mm], center = true);
      for (x_sign = [-1, 1])
        hull() {
          translate([0, yoke_back_y_mm, gimbal_link_length_mm - 15])
            cube([link_width_mm, link_back_thickness_mm, 10], center = true);
          translate([x_sign * yoke_side_x_mm, yoke_back_y_mm,
                     gimbal_link_length_mm])
            cube([upper_servo_plate_thickness_mm, link_back_thickness_mm,
                  link_thickness_mm], center = true);
        }
    }
    for (x_offset = [-link_foot_bolt_x_mm, link_foot_bolt_x_mm])
      for (y_offset = [-link_foot_bolt_y_mm, link_foot_bolt_y_mm])
        translate([link_foot_center_x_mm + x_offset, yoke_back_y_mm + y_offset, foot_bottom_z - 1])
          cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
                   h = link_foot_thickness_mm + 2);
  }
}

module yoke_connection_preview() {
  for (x_offset = [-link_foot_bolt_x_mm, link_foot_bolt_x_mm])
    for (y_offset = [-link_foot_bolt_y_mm, link_foot_bolt_y_mm]) {
      translate([link_foot_center_x_mm + x_offset, yoke_back_y_mm + y_offset,
                 lower_yoke_height_mm / 2 + link_foot_thickness_mm])
        m3_bolt_z_down_preview(35);
      translate([link_foot_center_x_mm + x_offset, yoke_back_y_mm + y_offset,
                 -lower_yoke_height_mm / 2 -
                     fastener_feature_size(m3_nut_height_mm) / 2])
        m3_nut_z_preview();
    }
}

module lower_passive_y_pivot_hardware_preview() {
  support_inner_y = lower_passive_support_inner_y_mm;
  support_outer_y = support_inner_y + lower_passive_side *
                                      lower_passive_support_thickness_mm;
  sleeve_inner_y = lower_passive_flange_y_mm -
      lower_passive_side * (lower_yoke_cross_thickness_mm / 2 +
                            fastener_feature_size(pivot_washer_thickness_mm +
                                                  pivot_axial_clearance_mm));
  translate([0, support_outer_y, 0])
    if (lower_passive_side > 0)
      m5_bolt_y_negative_preview(fastener_feature_size(lower_passive_bolt_length_mm));
    else
      m5_bolt_y_positive_preview(fastener_feature_size(lower_passive_bolt_length_mm));
  translate([0, sleeve_inner_y -
                 lower_passive_side * fastener_feature_size(m5_nut_height_mm / 2), 0])
    m5_nut_y_preview();
  if (show_fasteners)
    %color(hardware_colour) {
      translate([0, (sleeve_inner_y + support_inner_y) / 2, 0])
        rotate([90, 0, 0])
          z_annulus(fastener_feature_size(pivot_sleeve_outer_radius_mm),
                    screw_hole_radius(m5_clearance_radius_mm),
                    fastener_feature_size(lower_passive_sleeve_length_mm), true);
      for (side = [-1, 1])
        translate([0, lower_passive_flange_y_mm + side *
                       (lower_yoke_cross_thickness_mm / 2 +
                        fastener_feature_size(pivot_washer_thickness_mm / 2)), 0])
          rotate([90, 0, 0])
            z_annulus(fastener_feature_size(6.0),
                      fastener_feature_size(pivot_sleeve_outer_radius_mm + 0.1),
                      fastener_feature_size(pivot_washer_thickness_mm), true);
    }
}

module lower_horn_connection_preview() {
  flange_outer_y = lower_drive_flange_y_mm +
                   lower_drive_side * lower_yoke_cross_thickness_mm / 2;
  if (show_servo_placeholders)
    %color(liner_colour)
      translate([0, lower_horn_center_y_mm, 0])
        y_cylinder(servo_turntable_flange_radius_mm - 1,
                   fastener_feature_size(3.0));
  for (angle = servo_turntable_hole_angles_deg) {
    x_offset = drive_bolt_circle_radius_mm * cos(angle);
    z_offset = drive_bolt_circle_radius_mm * sin(angle);
    translate([x_offset, flange_outer_y, z_offset])
      if (lower_drive_side > 0)
        m3_bolt_y_negative_preview(fastener_feature_size(10.0));
      else
        m3_bolt_y_positive_preview(fastener_feature_size(10.0));
    if (show_fasteners)
      %color(hardware_colour)
        translate([x_offset, lower_horn_center_y_mm + lower_drive_side *
                              (fastener_feature_size(1.5) +
                               lower_horn_spacer_mm / 2), z_offset])
          rotate([90, 0, 0])
            z_annulus(fastener_feature_size(3.0),
                      lower_yoke_flange_hole_radius_mm,
                      lower_horn_spacer_mm, true);
  }
}

module upper_servo_recess_cut() {
  recess_outer_x = x_servo_plate_x_mm + upper_servo_plate_thickness_mm / 2;
  recess_inner_x = recess_outer_x - upper_servo_recess_depth_mm;
  recess_center_x = (recess_outer_x + recess_inner_x) / 2;
  corner_y = upper_servo_recess_width_mm / 2 -
             upper_servo_recess_corner_radius_mm;
  corner_z = upper_servo_recess_height_mm / 2 -
             upper_servo_recess_corner_radius_mm;
  translate([0, 0, gimbal_link_length_mm])
    hull()
      for (y_sign = [-1, 1])
        for (z_sign = [-1, 1])
          translate([recess_center_x, y_sign * corner_y,
                     z_sign * corner_z])
            x_cylinder(upper_servo_recess_corner_radius_mm,
                       upper_servo_recess_depth_mm, true);
}

module link_x_servo_mount() {
  difference() {
    union() {
      for (side = [-1, 1]) {
        plate_height = side > 0 ? upper_servo_plate_height_mm :
                                  upper_passive_plate_height_mm;
        translate([side * yoke_side_x_mm, 0, gimbal_link_length_mm])
          cube([upper_servo_plate_thickness_mm,
                upper_servo_plate_width_mm, plate_height], center = true);
        hull() {
          translate([side * yoke_side_x_mm, yoke_back_y_mm,
                     gimbal_link_length_mm])
            cube([upper_servo_plate_thickness_mm, link_back_thickness_mm,
                  link_thickness_mm], center = true);
          translate([side * yoke_side_x_mm, -upper_servo_plate_width_mm / 2 + 1,
                     gimbal_link_length_mm])
            cube([upper_servo_plate_thickness_mm, 2, plate_height], center = true);
        }
      }
    }
    translate([x_servo_plate_x_mm, 0, gimbal_link_length_mm])
      x_cylinder(fan_axis_yoke_bore_radius_mm,
                 upper_servo_plate_thickness_mm + 2);
    translate([-yoke_side_x_mm, 0, gimbal_link_length_mm])
      x_cylinder(fan_axis_yoke_bore_radius_mm,
                 upper_servo_plate_thickness_mm + 2);
    for (y_offset = [-upper_servo_clamp_y_mm, upper_servo_clamp_y_mm])
      for (z_offset = [-upper_servo_clamp_z_mm, upper_servo_clamp_z_mm]) {
        translate([x_servo_plate_x_mm, y_offset,
                   gimbal_link_length_mm + z_offset])
          x_cylinder(screw_hole_radius(m3_clearance_radius_mm),
                     upper_servo_plate_thickness_mm + 2);
        // Capture the M3 nut on the inner face of the yoke.  The clamp remains
        // a plain through-hole bar, so it can be installed before tightening.
        translate([x_servo_plate_x_mm - upper_servo_plate_thickness_mm / 2 +
                   fastener_feature_size((m3_nut_height_mm +
                                          m3_nut_clearance_mm + 0.2) / 2) - 0.1,
                   y_offset, gimbal_link_length_mm + z_offset])
          x_hex_prism(m3_nut_trap_flat_mm,
                      m3_nut_height_mm + m3_nut_clearance_mm + 0.2);
      }
    translate([-yoke_side_x_mm - upper_servo_plate_thickness_mm / 2 + 1,
               0, gimbal_link_length_mm])
      x_cylinder(fastener_feature_size(m5_head_radius_mm + 0.35),
                 fastener_feature_size(2.2));
    upper_servo_recess_cut();
  }
}

module upper_servo_clamp_bar() {
  difference() {
    cube([upper_servo_clamp_bar_thickness_mm,
          2 * upper_servo_clamp_y_mm + fastener_feature_size(10.0),
          upper_servo_clamp_bar_width_mm], center = true);
    for (y_offset = [-upper_servo_clamp_y_mm,
                      upper_servo_clamp_y_mm]) {
      translate([0, y_offset, 0])
        x_cylinder(screw_hole_radius(m3_clearance_radius_mm),
                   upper_servo_clamp_bar_thickness_mm + 2, true);
    }
  }
}

module upper_servo_clamp_assembly() {
  if (show_upper_clamps) {
    color(gimbal_colour)
      for (z_offset = [-upper_servo_clamp_z_mm,
                        upper_servo_clamp_z_mm])
        translate([upper_servo_clamp_x_mm, 0,
                   gimbal_link_length_mm + z_offset])
          upper_servo_clamp_bar();

    if (show_clamp_liners)
      %color(liner_colour)
        for (z_offset = [-upper_servo_clamp_z_mm,
                          upper_servo_clamp_z_mm])
          translate([x_servo_body_offset_x_mm +
                         upper_servo_body_height_mm / 2 +
                         upper_servo_clamp_liner_mm / 2,
                     0, gimbal_link_length_mm + z_offset])
            cube([upper_servo_clamp_liner_mm,
                  upper_servo_body_width_mm,
                  upper_servo_clamp_bar_width_mm - 1], center = true);

    for (y_offset = [-upper_servo_clamp_y_mm, upper_servo_clamp_y_mm])
      for (z_offset = [-upper_servo_clamp_z_mm,
                        upper_servo_clamp_z_mm]) {
        translate([upper_servo_clamp_x_mm + upper_servo_clamp_bar_thickness_mm / 2,
                   y_offset, gimbal_link_length_mm + z_offset])
          m3_bolt_x_negative_preview(fastener_feature_size(70.0));
      }
  }

  servo_envelope([x_servo_body_offset_x_mm, 0, gimbal_link_length_mm], "x");
}

// ---- Base plate and fixed supports ---------------------------------------
module base_plate() {
  difference() {
    // The wide annulus supports all three servo decks while leaving the full
    // low-angle yoke sweep open around the centre.
    cylinder(r = base_outer_radius_mm, h = base_thickness_mm);

    // Keep a clear central view of the 40 mm ball and its working volume.
    translate([0, 0, -1])
      cylinder(r = base_inner_radius_mm, h = base_thickness_mm + 2);

    // Three perimeter mounting holes at the sector seams.  The station
    // centrelines carry servo decks and only need the four M3 clamp holes.
    for (az = [60 : 120 : 300])
      translate([xy_at(base_outer_radius_mm - 14, az)[0],
                 xy_at(base_outer_radius_mm - 14, az)[1], -1])
        cylinder(r = screw_hole_radius(perimeter_hole_radius_mm),
                 h = base_thickness_mm + 2);

  }
}

module station_base(azimuth_deg) {
  rotate([0, 0, azimuth_deg])
    translate([fan_mount_radius_mm, 0, 0]) {
      base_y_servo_mount(false);
    }
}

module base_frame() {
  difference() {
    union() {
      base_plate();
      for (az = fan_azimuth_deg)
        station_base(az);
    }

    // Drill each clamp bolt once through the already-unified base and deck.
    for (az = fan_azimuth_deg)
      rotate([0, 0, az])
        for (x_offset = [-base_servo_clamp_x_mm,
                          base_servo_clamp_x_mm])
          for (y_offset = [-base_servo_clamp_y_mm,
                            base_servo_clamp_y_mm])
            translate([fan_mount_radius_mm + x_offset, y_offset, -1])
              cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
                       h = base_thickness_mm +
                           servo_mount_plate_thickness_mm +
                           lower_servo_riser_height_mm + 4);
  }
}

module base_quadrant_plate() {
  difference() {
    annular_sector(base_outer_radius_mm, base_inner_radius_mm,
                   base_quadrant_sector_angle_deg, base_thickness_mm);

    // Half-holes at the two seams form the three perimeter mounting holes
    // when the identical sectors are assembled.  No extra hole under the deck.
    for (az = [-base_quadrant_sector_angle_deg / 2,
                base_quadrant_sector_angle_deg / 2])
      translate([xy_at(base_outer_radius_mm - 14, az)[0],
                 xy_at(base_outer_radius_mm - 14, az)[1], -1])
        cylinder(r = screw_hole_radius(perimeter_hole_radius_mm),
                 h = base_thickness_mm + 2);
  }
}

module base_quadrant(index) {
  assert(index >= 0 && index <= 2 && index == floor(index),
         "quadrant must be 0, 1, or 2");

  // One sector owns one station.  The station mount is kept in the same
  // local frame as the sector so all three printed pieces are identical.
  rotate([0, 0, index * base_quadrant_sector_angle_deg])
    difference() {
      union() {
        base_quadrant_plate();
        station_base(0);
      }

      // These holes pass through the integrated motor deck and the base plate
      // once, matching the full-base export while keeping the clamp removable.
      for (x_offset = [-base_servo_clamp_x_mm,
                        base_servo_clamp_x_mm])
        for (y_offset = [-base_servo_clamp_y_mm,
                          base_servo_clamp_y_mm])
          translate([fan_mount_radius_mm + x_offset, y_offset, -1])
            cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
                     h = base_thickness_mm +
                         servo_mount_plate_thickness_mm +
                         lower_servo_riser_height_mm + 4);
    }
}

// ---- EDF safety envelope --------------------------------------------------
module fan_guard() {
  // Closed cylindrical shroud with a protected outlet grille.  This is a
  // visual envelope for the purchased EDF, not a replacement impeller.  The
  // cylinder axis is local Z and the protected outlet is on +Z.
  color(fan_colour)
    difference() {
      cylinder(r = fan_radius_mm, h = fan_length_mm, center = true);
      cylinder(r = fan_radius_mm - fan_shell_wall_mm,
               h = fan_length_mm + 2, center = true);
    }

  color(fan_colour)
    translate([0, 0, fan_length_mm / 2 + 2]) {
      z_annulus(fan_radius_mm + 3, fan_radius_mm - 2, 4, true);
      // Two crossing bars and a centre hub protect the outlet in the preview.
      cube([reference_fan_diameter_mm - 4, 4, 3], center = true);
      cube([4, reference_fan_diameter_mm - 4, 3], center = true);
      cylinder(r = 8, h = 4, center = true);
    }

  color(fan_colour)
    translate([0, 0, -fan_length_mm / 2])
      z_annulus(fan_radius_mm + 1.5, fan_radius_mm - 2, 4, true);
}

// ---- Two-axis movable cradle ---------------------------------------------
module fan_drive_axle() {
  round_start_x = fan_axis_mount_face_x_mm - fan_axis_shaft_overlap_mm;
  round_end_x = fan_drive_hub_inner_x_mm + fastener_feature_size(0.5);
  difference() {
    union() {
      translate([(round_start_x + round_end_x) / 2, 0, 0])
        x_cylinder(fan_axis_journal_radius_mm,
                   round_end_x - round_start_x, true);
      translate([fan_axis_mount_face_x_mm, 0, 0])
        rotate([0, 90, 0])
          cylinder(r1 = fan_axis_clamp_boss_radius_mm,
                   r2 = fan_axis_journal_radius_mm,
                   h = fan_axis_shoulder_length_mm);
      translate([(fan_drive_hub_inner_x_mm + fan_drive_key_end_x_mm) / 2,
                 0, 0])
        rotate([45, 0, 0])
          cube([fan_drive_key_length_mm, fan_drive_key_size_mm,
                fan_drive_key_size_mm], center = true);
    }
    // The square key carries torque; this M3 bolt only retains the hub axially.
    // Cut past the rotated key's full diagonal so no thin cap seals the hole.
    translate([fan_drive_cross_bolt_x_mm, 0, 0])
      cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
               h = sqrt(2) * fan_drive_key_size_mm + 2, center = true);
  }
}

module fan_passive_axle() {
  inner_x = -fan_axis_mount_face_x_mm + fan_axis_shaft_overlap_mm;
  outer_x = -fan_passive_axle_outer_x_mm;
  nut_depth = fastener_feature_size(m5_nut_height_mm +
                                    m5_nut_clearance_mm + 0.2);
  difference() {
    union() {
      translate([(inner_x + outer_x) / 2, 0, 0])
        x_cylinder(fan_axis_journal_radius_mm, inner_x - outer_x, true);
      translate([-fan_axis_mount_face_x_mm, 0, 0])
        rotate([0, -90, 0])
          cylinder(r1 = fan_axis_clamp_boss_radius_mm,
                   r2 = fan_axis_journal_radius_mm,
                   h = fan_axis_shoulder_length_mm);
    }
    translate([(inner_x + outer_x) / 2, 0, 0])
      x_cylinder(screw_hole_radius(m5_clearance_radius_mm),
                 inner_x - outer_x + 2, true);
    translate([inner_x - nut_depth / 2 + 0.1, 0, 0])
      x_hex_prism(m5_nut_flat_mm + 2 * m5_nut_clearance_mm,
                  m5_nut_height_mm + m5_nut_clearance_mm + 0.2, true);
  }
}

module fan_ring_half(side = 1) {
  half_space_mm = 2 * (fan_ring_outer_radius_mm +
                        fan_axis_clamp_boss_radius_mm);
  lug_outer_x = fan_ring_lug_x_mm + fan_ring_lug_length_mm / 2;
  nut_depth = m3_nut_height_mm + m3_nut_clearance_mm +
              fan_ring_nut_entry_clearance_mm;
  difference() {
    union() {
      intersection() {
        z_annulus(fan_ring_outer_radius_mm, fan_ring_inner_radius_mm,
                  fan_ring_width_mm, true);
        translate([side * (half_space_mm + fan_ring_split_gap_mm / 2) / 2, 0, 0])
          cube([half_space_mm - fan_ring_split_gap_mm / 2,
                2 * half_space_mm, fan_ring_width_mm + 2], center = true);
      }
      for (y_offset = [-fan_ring_lug_y_mm, fan_ring_lug_y_mm])
        hull() {
          translate([side * fan_ring_lug_x_mm, y_offset, 0])
            cube([fan_ring_lug_length_mm, fan_ring_lug_width_mm,
                  fan_ring_width_mm], center = true);
          translate([side * fan_ring_lug_x_mm,
                     y_offset > 0 ? fan_ring_outer_radius_mm - 3 :
                                    -fan_ring_outer_radius_mm + 3, 0])
            cube([fan_ring_lug_length_mm, 4, fan_ring_width_mm], center = true);
        }
      // The boss and axle are integral with the clamp half, so torque does not
      // pass through a thin bolted connector plate.
      translate([side * (fan_axis_mount_face_x_mm -
                         fan_axis_clamp_boss_depth_mm / 2), 0, 0])
        x_cylinder(fan_axis_clamp_boss_radius_mm,
                   fan_axis_clamp_boss_depth_mm, true);
    }
    cylinder(r = fan_ring_inner_radius_mm, h = fan_ring_width_mm + 2, center = true);
    for (y_offset = [-fan_ring_lug_y_mm, fan_ring_lug_y_mm]) {
      translate([0, y_offset, 0])
        x_cylinder(screw_hole_radius(m3_clearance_radius_mm), 2 * lug_outer_x + 2);
      if (side > 0) {
        // Open the nut trap to the outside face so the M3 nut can be inserted
        // after printing.  A closed pocket here was not serviceable.
        translate([lug_outer_x - fastener_feature_size(nut_depth) / 2 + 0.1,
                   y_offset, 0])
          x_hex_prism(m3_nut_trap_flat_mm,
                      nut_depth + 0.2);
      }
      else
        translate([-lug_outer_x +
                   fastener_feature_size(m3_head_height_mm + 0.3) / 2,
                   y_offset, 0])
          x_cylinder(fastener_feature_size(m3_head_radius_mm + 0.3),
                     fastener_feature_size(m3_head_height_mm + 0.5));
    }
  }
  if (side > 0)
    fan_drive_axle();
  else
    fan_passive_axle();
}

module fan_mount_ring_body() {
  color(gimbal_colour) {
    if (show_fan_clamp_left)
      fan_ring_half(-1);
    if (show_fan_clamp_right)
      fan_ring_half(1);
  }

  if (show_clamp_liners && (show_fan_clamp_left || show_fan_clamp_right))
    %color(liner_colour)
      z_annulus(fan_ring_inner_radius_mm,
                fan_radius_mm + 0.15,
                fan_ring_width_mm - 2, true);
}

module fan_drive_hub() {
  hub_center_x = (fan_drive_hub_inner_x_mm + fan_drive_hub_outer_x_mm) / 2;
  socket_depth = fan_drive_key_length_mm + fastener_feature_size(0.2);
  difference() {
    translate([hub_center_x, 0, 0])
      x_cylinder(fan_drive_hub_radius_mm, fan_drive_hub_thickness_mm, true);
    // The square socket transfers torque from the clamp axle into this hub.
    translate([fan_drive_hub_inner_x_mm + socket_depth / 2 - 0.1, 0, 0])
      rotate([45, 0, 0])
        cube([socket_depth + 0.2,
              fan_drive_key_size_mm + 2 * fan_drive_key_clearance_mm,
              fan_drive_key_size_mm + 2 * fan_drive_key_clearance_mm],
             center = true);
    translate([fan_drive_cross_bolt_x_mm, 0, 0])
      cylinder(r = screw_hole_radius(m3_clearance_radius_mm),
               h = 2 * fan_drive_hub_radius_mm + 2, center = true);
    for (angle = servo_turntable_hole_angles_deg)
      translate([hub_center_x,
                 fan_drive_hub_bolt_circle_radius_mm * cos(angle),
                 fan_drive_hub_bolt_circle_radius_mm * sin(angle)])
        x_cylinder(drive_bolt_hole_radius_mm,
                   fan_drive_hub_thickness_mm + 2, true);
  }
}

module fan_drive_hub_body() {
  color(gimbal_colour)
    fan_drive_hub();
}

module fan_drive_hub_print() {
  translate([0, 0, fan_drive_hub_thickness_mm / 2])
    rotate([0, 90, 0])
      translate([-(fan_drive_hub_inner_x_mm +
                   fan_drive_hub_outer_x_mm) / 2, 0, 0])
        fan_drive_hub();
}

module fan_clamp_hardware_preview() {
  lug_outer_x = fan_ring_lug_x_mm + fan_ring_lug_length_mm / 2;
  bolt_start_x = -lug_outer_x + m3_head_height_mm + 0.3;
  nut_center_x = fan_ring_lug_x_mm + fan_ring_lug_length_mm / 2 -
                 m3_nut_height_mm / 2;
  for (y_offset = [-fan_ring_lug_y_mm, fan_ring_lug_y_mm]) {
    translate([bolt_start_x, y_offset, 0])
      m3_bolt_x_positive_preview(25.0);
    translate([nut_center_x, y_offset, 0])
      m3_nut_x_preview();
  }
}

module upper_horn_connection_preview() {
  horn_center_x = fan_drive_hub_outer_x_mm + fastener_feature_size(1.0);
  if (show_servo_placeholders)
    %color(liner_colour)
      translate([horn_center_x, 0, 0])
        x_cylinder(servo_turntable_flange_radius_mm - 1, 3);
  for (angle = servo_turntable_hole_angles_deg) {
    y_offset = fan_drive_hub_bolt_circle_radius_mm * cos(angle);
    z_offset = fan_drive_hub_bolt_circle_radius_mm * sin(angle);
    translate([fan_drive_hub_inner_x_mm, y_offset, z_offset])
      m3_bolt_x_positive_preview(fan_drive_hub_thickness_mm +
                                 fastener_feature_size(4.0));
  }
}

module fan_drive_hub_retention_preview() {
  translate([fan_drive_cross_bolt_x_mm, 0, fan_drive_hub_radius_mm])
    m3_bolt_z_down_preview(2 * fan_drive_hub_radius_mm);
  translate([fan_drive_cross_bolt_x_mm, 0,
             -fan_drive_hub_radius_mm + fastener_feature_size(m3_nut_height_mm / 2)])
    m3_nut_z_preview();
}

module passive_x_pivot_hardware_preview() {
  passive_inner_x = -fan_axis_mount_face_x_mm + fan_axis_shaft_overlap_mm;
  translate([-fan_passive_axle_outer_x_mm,
             0, gimbal_link_length_mm])
    m5_bolt_x_positive_preview(20);
  translate([passive_inner_x -
                 fastener_feature_size((m5_nut_height_mm +
                                        m5_nut_clearance_mm) / 2),
             0, gimbal_link_length_mm])
    m5_nut_x_preview();
  if (show_fasteners)
    %color(hardware_colour)
      translate([-fan_axis_yoke_outer_x_mm -
                     fastener_feature_size(pivot_washer_thickness_mm / 2),
                 0, gimbal_link_length_mm])
        rotate([0, 90, 0])
          z_annulus(fastener_feature_size(7.0),
                    screw_hole_radius(m5_clearance_radius_mm),
                    fastener_feature_size(pivot_washer_thickness_mm), true);
}

module fan_cradle(azimuth_deg, y_deg, x_deg) {
  // The lower servo carries the complete yoke at the fixed -43 degree home
  // angle plus its commanded offset.  This makes the model a physical serial
  // Y-then-X mechanism instead of tilting only the disconnected fan shell.
  rotate([0, 0, azimuth_deg])
    translate([fan_mount_radius_mm, 0, base_y_servo_axis_z_mm])
      rotate([0, fan_base_tilt_deg + y_deg, 0]) {
        if (show_lower_yokes)
          color(gimbal_colour)
            lower_yoke();
        if (show_yokes)
          color(gimbal_colour) {
            gimbal_link();
            link_x_servo_mount();
          }
        if (show_lower_yokes)
          lower_horn_connection_preview();
        if (show_lower_yokes && show_yokes)
          yoke_connection_preview();
        if (show_base && show_lower_yokes)
          lower_passive_y_pivot_hardware_preview();
        upper_servo_clamp_assembly();
        if (show_yokes && show_fan_clamp_left)
          passive_x_pivot_hardware_preview();

        translate([0, 0, gimbal_link_length_mm])
          rotate([x_deg, 0, 0]) {
            if (show_fan_guards)
              %fan_guard();
            fan_mount_ring_body();
            if (show_fan_drive_hubs)
              fan_drive_hub_body();
            if (show_fan_drive_hubs && show_fan_clamp_right)
              fan_drive_hub_retention_preview();
            if (show_fan_clamp_left || show_fan_clamp_right)
              fan_clamp_hardware_preview();
            if (show_fan_drive_hubs)
              upper_horn_connection_preview();
          }
        }
}

module cradles_only() {
  for (i = [0 : fan_count - 1])
    fan_cradle(fan_azimuth_deg[i], fan_y_deg[i], fan_x_deg[i]);
}

module connector_set() {
  // One complete station at the origin for inspecting or splitting the
  // printable connector solids in a slicer.
  if (show_base)
    color(base_colour)
      base_y_servo_mount();
  base_y_servo_clamp_assembly();
  translate([0, 0, base_y_servo_axis_z_mm])
    rotate([0, fan_base_tilt_deg, 0]) {
      if (show_lower_yokes)
        color(gimbal_colour)
          lower_yoke();
      if (show_yokes)
        color(gimbal_colour) {
          gimbal_link();
          link_x_servo_mount();
        }
      if (show_lower_yokes)
        lower_horn_connection_preview();
      if (show_lower_yokes && show_yokes)
        yoke_connection_preview();
      if (show_base && show_lower_yokes)
        lower_passive_y_pivot_hardware_preview();
      upper_servo_clamp_assembly();
      if (show_yokes && show_fan_clamp_left)
        passive_x_pivot_hardware_preview();
      translate([0, 0, gimbal_link_length_mm]) {
        fan_mount_ring_body();
        if (show_fan_drive_hubs)
          fan_drive_hub_body();
        if (show_fan_drive_hubs && show_fan_clamp_right)
          fan_drive_hub_retention_preview();
        if (show_fan_clamp_left || show_fan_clamp_right)
          fan_clamp_hardware_preview();
        if (show_fan_drive_hubs)
          upper_horn_connection_preview();
      }
    }
}

module connector_export() {
  if (connector_part == "lower_clamp")
    translate([0, 0, base_servo_clamp_bar_thickness_mm / 2])
      base_servo_clamp_bar();
  else if (connector_part == "yoke")
    translate([0, 0, -yoke_back_y_mm + link_back_thickness_mm / 2])
      rotate([90, 0, 0])
        union() {
          gimbal_link();
          link_x_servo_mount();
        }
  else if (connector_part == "lower_yoke")
    translate([0, 0, max(lower_yoke_height_mm / 2,
                        lower_yoke_drive_flange_radius_mm,
                        lower_passive_flange_radius_mm)])
      lower_yoke();
  else if (connector_part == "upper_clamp")
    translate([0, 0, upper_servo_clamp_bar_thickness_mm / 2])
      rotate([0, 90, 0])
        upper_servo_clamp_bar();
  else if (connector_part == "fan_clamp_left")
    translate([0, 0, fan_ring_width_mm / 2])
      fan_ring_half(-1);
  else if (connector_part == "fan_clamp_right")
    translate([0, 0, fan_ring_width_mm / 2])
      fan_ring_half(1);
  else if (connector_part == "fan_axis_drive")
    fan_drive_hub_print();
  else
    assert(false,
           "connector_part must be lower_clamp, lower_yoke, yoke, upper_clamp, fan_clamp_left, fan_clamp_right, or fan_axis_drive");
}

// ---- Preview helpers ------------------------------------------------------
module axis_preview(azimuth_deg, y_deg, x_deg) {
  rotate([0, 0, azimuth_deg])
    translate([fan_mount_radius_mm, 0, base_y_servo_axis_z_mm]) {
      // The lower red line is the first servo's Y axis.
      %color(axis_colour, 0.75)
        y_cylinder(1.5, sts3215_body_height_mm + 18, true);
      // The upper red line is the second servo's X axis on the moving link.
      rotate([0, fan_base_tilt_deg + y_deg, 0])
        translate([0, 0, gimbal_link_length_mm])
          %color(axis_colour, 0.75)
            x_cylinder(1.5, reference_fan_diameter_mm + 50, true);
    }
}

module workspace_preview() {
  // The simulated workspace is approximately an 80 mm XY radius and
  // 60..300 mm in Z.  Only the lower and upper guides are shown here.
  %color([0.15, 0.75, 0.95], 0.12)
    translate([0, 0, 60])
      cylinder(r = 80, h = 240);
}

module assembly() {
  if (show_base)
    color(base_colour)
      base_frame();

  for (azimuth_deg = fan_azimuth_deg)
    rotate([0, 0, azimuth_deg])
      translate([fan_mount_radius_mm, 0, 0])
        base_y_servo_clamp_assembly();

  cradles_only();

  if (show_ball)
    %color(ball_colour, 0.82)
      translate([0, 0, ball_center_z_mm])
        sphere(r = ball_diameter_mm / 2);

  if (show_workspace)
    workspace_preview();

  if (show_axes)
    for (i = [0 : fan_count - 1])
      axis_preview(fan_azimuth_deg[i], fan_y_deg[i], fan_x_deg[i]);
}

scale([model_scale, model_scale, model_scale])
  if (part == "assembly")
    assembly();
  else if (part == "base")
    base_frame();
  else if (part == "base_quadrant")
    base_quadrant(quadrant);
  else if (part == "cradle")
    cradles_only();
  else if (part == "connectors")
    connector_set();
  else if (part == "connector")
    connector_export();
  else if (part == "fan_guard")
    fan_guard();
  else if (part == "none") {
    if (false)
      cube([1, 1, 1]);
  } else
    assert(false,
           "part must be assembly, base, base_quadrant, cradle, connectors, connector, or fan_guard");
