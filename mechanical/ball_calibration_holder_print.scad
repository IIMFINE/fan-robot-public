// Locked production export entry point for Bambu Studio.
//
// Do not edit or scale this file.  Open it in OpenSCAD and export 3MF/STL.
// Locked low-profile print orientation:
//   - grip lies nearly parallel to the build plate;
//   - ball cup tilts slightly upward, avoiding support inside the cup;
//   - marker edge, cup and grip end form a stable printing stance.
// Expected Bambu Studio bounding box at 100% scale:
//   X = 65.80 mm, Y = 93.44 mm, Z = 29.00 mm.

use <ball_calibration_holder.scad>

translate([0, 0, 16.18])
  rotate([-4.5, -3.35, 0])
    printable_fixture();
