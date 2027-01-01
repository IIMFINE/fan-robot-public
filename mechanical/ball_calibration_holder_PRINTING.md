# Ball calibration holder printing

Use `ball_calibration_holder_print.scad` as the production export entry point.
Do not export the editable preview file directly and do not change its scale.

## OpenSCAD export

STL export:

```bash
openscad --export-format stl \
  -o mechanical/printables/ball_calibration_holder_bambu.stl \
  mechanical/ball_calibration_holder_print.scad
```

## Mandatory Bambu Studio checks

- Import the STL file in Bambu Studio.
- Keep scale at `100%` on all three axes; do not use `Scale to fit`.
- Expected model dimensions are `X=65.80 mm`, `Y=93.44 mm`, `Z=29.00 mm`.
- If any dimension differs by more than `0.10 mm`, cancel the print and import
  the locked file again.
- Keep the imported orientation.  The grip, cup and marker edge form the
  intended low-profile printing stance.
- Do not place support inside the spherical ball cup.  If support is needed,
  paint support only under the rear bridge or grip overhang.

## Recommended baseline settings

- Material: PETG preferred; PLA is acceptable for indoor calibration use.
- Nozzle: `0.4 mm`.
- Layer height: `0.20 mm`.
- Wall loops: `4`.
- Top/bottom shell layers: `5`.
- Sparse infill: `25%` gyroid.
- Brim: `5 mm`.
- Supports: enable manual painted support from the build plate under the long
  grip and the rear bridge.  Add a support blocker over the complete spherical
  ball cup so no support material enters its contact surface.

After printing, verify the active AprilTag square is `10.00 mm`, the paper
cutout is `20.00 mm`, and `marker_from_ball` remains:

```json
[0.038, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
```
