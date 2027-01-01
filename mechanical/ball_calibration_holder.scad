// Hand-held ball + AprilTag calibration fixture.
//
// Units: millimetres.
// Camera direction: camera is on the -Y side and looks toward +Y.
// Front view: AprilTag on the left, 40 mm ball on the right.
// All structural connections and the hand grip are behind the ball/marker.
//
// Coordinate convention used by marker_from_ball:
//   +x = image right, +y = image up, +z = toward the camera.
// The ball and marker axes are parallel.  With the defaults, the ball centre
// is 38 mm to the right of the marker centre:
//   marker_from_ball = [0.038, 0, 0, 1, 0, 0, 0]

$fn = 96;

// ---- Ball ------------------------------------------------------------------
ball_diameter_mm = 40.0;
ball_radius_mm = ball_diameter_mm / 2;
ball_center_x_mm = 0.0;
ball_center_y_mm = 0.0;
ball_center_z_mm = 0.0;

// ---- AprilTag --------------------------------------------------------------
// Print calibration_asset/target_apriltag_36h11_id1_10mm.svg at 100%.
// Cut one copy on its 20 x 20 mm dashed line and glue it upright and centred
// on the 26 x 26 mm backing plate.  The active black square is 10 x 10 mm.
marker_active_size_mm = 10.0;
marker_cut_size_mm = 20.0;
marker_plate_size_mm = 26.0;
marker_plate_thickness_mm = 3.0;
marker_center_x_mm = -38.0;
marker_center_y_mm = 0.0;  // Front plane of the printed marker.
marker_center_z_mm = 0.0;

// ---- Rear connection -------------------------------------------------------
// The concave cup supports the rear hemisphere and is hidden by the ball in a
// front-facing image.  Use three small removable adhesive dots in this cup so
// the ball cannot rotate or separate while the fixture is moved by hand.
cup_outer_radius_mm = 14.0;
cup_front_y_mm = 8.0;
cup_back_y_mm = 28.0;
cup_clearance_mm = 0.20;

// Rear bridge is outside the camera-facing plane and rigidly joins the marker
// back plate to the ball cup.
bridge_y_mm = 20.0;
bridge_depth_mm = 8.0;
bridge_height_mm = 8.0;
marker_standoff_width_mm = 10.0;
marker_standoff_height_mm = 10.0;

// Hand grip extends directly backward from the ball cup, so its projection is
// hidden inside the ball silhouette when viewed from the front.
grip_radius_mm = 7.0;
grip_start_y_mm = cup_back_y_mm - 1.0;
grip_length_mm = 65.0;
grip_end_flange_radius_mm = 9.0;
grip_end_flange_length_mm = 4.0;

// ---- Preview switches ------------------------------------------------------
show_ball = true;
show_marker_artwork = true;
show_camera_arrow = false;

// Small overlaps prevent merely coplanar printable shells.
overlap_mm = 0.25;

assert(ball_diameter_mm > 0);
assert(marker_active_size_mm <= marker_cut_size_mm);
assert(marker_cut_size_mm < marker_plate_size_mm);
assert(abs(marker_center_x_mm - ball_center_x_mm) >
       ball_radius_mm + marker_plate_size_mm / 2);
assert(cup_outer_radius_mm < ball_radius_mm);
assert(grip_radius_mm < cup_outer_radius_mm);

// marker x = OpenSCAD X, marker y = OpenSCAD Z, marker z = -OpenSCAD Y.
marker_from_ball_x_m =
    (ball_center_x_mm - marker_center_x_mm) / 1000;
marker_from_ball_y_m =
    (ball_center_z_mm - marker_center_z_mm) / 1000;
marker_from_ball_z_m =
    -(ball_center_y_mm - marker_center_y_mm) / 1000;

echo(marker_from_ball = [marker_from_ball_x_m,
                         marker_from_ball_y_m,
                         marker_from_ball_z_m,
                         1, 0, 0, 0]);

module marker_backing_plate() {
  // The plate grows away from the camera.  Its Y=0 face is where the printed
  // marker is glued.
  translate([marker_center_x_mm - marker_plate_size_mm / 2,
             marker_center_y_mm,
             marker_center_z_mm - marker_plate_size_mm / 2])
    cube([marker_plate_size_mm,
          marker_plate_thickness_mm,
          marker_plate_size_mm]);

  // Orientation key: the printed marker's top edge points toward this tab.
  translate([marker_center_x_mm - 2.0,
             marker_center_y_mm,
             marker_center_z_mm + marker_plate_size_mm / 2 - overlap_mm])
    cube([4.0,
          marker_plate_thickness_mm,
          2.0 + overlap_mm]);
}

module rear_ball_cup() {
  // A cylinder with the ball sphere subtracted creates a repeatable concave
  // rear seat.  Its radius is smaller than the ball projection, so the cup
  // does not alter the visible outer silhouette.
  difference() {
    translate([ball_center_x_mm,
               ball_center_y_mm + cup_front_y_mm,
               ball_center_z_mm])
      rotate([-90, 0, 0])
        cylinder(r = cup_outer_radius_mm,
                 h = cup_back_y_mm - cup_front_y_mm);
    translate([ball_center_x_mm, ball_center_y_mm, ball_center_z_mm])
      sphere(r = ball_radius_mm + cup_clearance_mm);
  }
}

module rear_bridge() {
  bridge_x_min_mm = min(marker_center_x_mm, ball_center_x_mm);
  bridge_length_mm = abs(marker_center_x_mm - ball_center_x_mm);

  // Horizontal beam behind the marker and ball.
  translate([bridge_x_min_mm,
             bridge_y_mm,
             ball_center_z_mm - bridge_height_mm / 2])
    cube([bridge_length_mm + overlap_mm,
          bridge_depth_mm,
          bridge_height_mm]);

  // Standoff connects the marker plate back face to the rear beam.
  translate([marker_center_x_mm - marker_standoff_width_mm / 2,
             marker_center_y_mm + marker_plate_thickness_mm - overlap_mm,
             marker_center_z_mm - marker_standoff_height_mm / 2])
    cube([marker_standoff_width_mm,
          bridge_y_mm - marker_center_y_mm -
              marker_plate_thickness_mm + overlap_mm + bridge_depth_mm,
          marker_standoff_height_mm]);
}

module hand_grip() {
  // Straight grip behind the ball; hold it without touching the ball or tag.
  translate([ball_center_x_mm,
             ball_center_y_mm + grip_start_y_mm,
             ball_center_z_mm])
    rotate([-90, 0, 0])
      cylinder(r = grip_radius_mm, h = grip_length_mm);

  translate([ball_center_x_mm,
             ball_center_y_mm + grip_start_y_mm + grip_length_mm -
                 grip_end_flange_length_mm,
             ball_center_z_mm])
    rotate([-90, 0, 0])
      cylinder(r = grip_end_flange_radius_mm,
               h = grip_end_flange_length_mm);
}

module printable_fixture() {
  union() {
    marker_backing_plate();
    rear_ball_cup();
    rear_bridge();
    hand_grip();
  }
}

// ID 1 from OpenCV DICT_APRILTAG_36h11; preview-only.
tag_bits = [
  [1, 1, 1, 1, 1, 1, 1, 1],
  [1, 0, 1, 1, 0, 1, 1, 1],
  [1, 0, 1, 0, 0, 1, 0, 1],
  [1, 1, 1, 1, 0, 0, 1, 1],
  [1, 1, 1, 0, 0, 0, 0, 1],
  [1, 0, 0, 0, 1, 0, 1, 1],
  [1, 1, 0, 0, 1, 0, 0, 1],
  [1, 1, 1, 1, 1, 1, 1, 1]
];

module marker_artwork_preview() {
  cell_mm = marker_active_size_mm / 8;

  %color([1, 1, 1, 1])
    translate([marker_center_x_mm - marker_cut_size_mm / 2,
               marker_center_y_mm - 0.08,
               marker_center_z_mm - marker_cut_size_mm / 2])
      cube([marker_cut_size_mm, 0.08, marker_cut_size_mm]);

  for (row = [0 : 7])
    for (column = [0 : 7])
      if (tag_bits[row][column] == 1)
        %color([0.02, 0.02, 0.02, 1])
          translate([marker_center_x_mm - marker_active_size_mm / 2 +
                         column * cell_mm,
                     marker_center_y_mm - 0.12,
                     marker_center_z_mm + marker_active_size_mm / 2 -
                         (row + 1) * cell_mm])
            cube([cell_mm, 0.04, cell_mm]);
}

printable_fixture();

// Preview geometry uses `%`, so it is not exported into the STL.
if (show_ball)
  %color([0.95, 0.95, 0.95, 0.78])
    translate([ball_center_x_mm, ball_center_y_mm, ball_center_z_mm])
      sphere(r = ball_radius_mm);

if (show_marker_artwork)
  marker_artwork_preview();

if (show_camera_arrow)
  %color([0.1, 0.5, 1.0, 0.6])
    translate([19, -55, 0])
      rotate([-90, 0, 0])
        cylinder(r1 = 4, r2 = 0, h = 15);
