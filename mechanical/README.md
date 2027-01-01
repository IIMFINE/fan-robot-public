# Three-EDF base

`fan_robot.scad` is a parameterized OpenSCAD assembly for the MVP RL
platform described in [`docs/mvp-rl.md`](../docs/mvp-rl.md).  It models three
protected EDF envelopes around the ball workspace:

- 3 stations at `120 deg` spacing and `168 mm` centre-to-fan radius, equivalent
  to an `84 mm` triangle inradius.  This larger physical layout keeps adjacent
  EDF envelopes apart throughout the independent two-axis motion range.
- A `40 mm` ping-pong ball preview at `Z=180 mm`.
- A base ring with a `240 mm` clear central opening, three perimeter mounting
  holes at the sector seams, and four M3 clamp holes per servo deck.  There is
  no additional perimeter hole beneath a servo deck.
- A serial two-axis cradle per fan.  `fan_y_deg[i]` is the lower/base servo
  angle around the station Y axis; `fan_x_deg[i]` is the upper/link servo angle
  around X.  Both arrays are independent for the three fans and are checked
  against a nominal `+-35 deg` range.
- The fan coordinate frame uses the ducted-fan outlet as local `+Z`.  At the
  default pose that outlet points inward and 47 degrees above horizontal; the
  fixed conversion is `fan_base_tilt_deg = -43 deg` around Y.
  In each station frame, `+X` points radially outward, `+Y` is tangential, and
  `+Z` is world-up before the serial joint transforms.
- STS3215 servo provisions for every fan: a lower Y-axis deck on the base, a
  moving link, and an upper X-axis plate outside the EDF.  The assembly preview
  keeps both servos at their physical `40.5 x 20 x 40.5 mm` envelope.  The lower
  deck, locating rails, clamp bars, and horn offsets also preserve the case
  clearances when changing the fan diameter.  The translucent servo bodies
  are preview-only and are not exported.
- A `70 mm` x `80 mm` protected EDF envelope with an outlet grille.  It is a
  visual fit check for a purchased ducted fan, not a printed impeller.

The layout dimensions above describe the original `70 mm` reference.  The
default `fan_diameter_mm=40` scales the fan and station spacing by `4/7`, while
servo and hardware mating dimensions stay at physical size.  The base outer
radius grows as needed to contain the lower decks and passive supports; the
default base is approximately `251.6 mm` in diameter.  Keep exports at `100%`
in the slicer so the servo mounts and screw holes retain these dimensions.
The lower servo stands on an `11 mm` riser to clear the base inner rim at the
lowest Y pose; its axis is `31.9 mm` above the base underside at the default
fan size.

The default pose uses the simulation baseline `47 deg` upward jet direction.
The MVP software can leave all six offsets at zero and treat the mechanical
pose as fixed, as required by `mvp-rl.md`; the serial Y-then-X axes are present
for the requested hardware extension and later bench calibration.

The current `src/fan_robot_rl/configs/env/sim.yaml` still uses the earlier `0.06 m` triangle
inradius.  Set `aero.fan_triangle_inradius_m` to `0.084` and retrain or recheck
the policy before comparing simulation results with this physical layout.

## OpenSCAD views and exports

Open `mechanical/fan_robot.scad` and change `part` to one of:

- `"assembly"`: complete preview, including ball, workspace volume, and axis
  guides;
- `"base"`: structural base and the three lower Y-servo decks;
- `"base_quadrant"`: one identical 120-degree sector of the structural base,
  including one lower motor mount; print this same part three times;
- `"cradle"`: three removable links, upper X-servo plates, shafts, and fan
  placeholder assemblies;
- `"connectors"`: one assembled station of connector parts;
- `"connector"`: one printable part selected by `connector_part`;
- `"fan_guard"`: one EDF envelope at the origin.

`fan_robot.scad` is the source entry point for the three-EDF base.  Keep printable STL
exports in `mechanical/printables/`; regenerate them after geometry changes.
The commands below use `$fn=96` for printing, while the default preview uses
`$fn=72`.  Complete-base exports are optional and are not kept in the repository.

For a production STL of the complete structural base, use the main model:

```bash
openscad --export-format stl \
  -D 'part="base"' -D 'export_fn=96' \
  -o /tmp/fan_robot_base.stl \
  mechanical/fan_robot.scad
```

## 120-degree base sector print files

The base is made from three identical 120-degree sectors.  Each sector
contains one lower motor mount, so print the same STL three times and rotate
the copies by `0`, `120`, and `240` degrees when assembling the base.

```bash
mkdir -p mechanical/printables
openscad --export-format stl \
  -D 'part="base_quadrant"' -D 'quadrant=0' -D 'export_fn=96' \
  -o mechanical/printables/base-quadrant.stl \
  mechanical/fan_robot.scad
```

The motor and EDF connector pieces are exported independently so Bambu Studio
can assign materials to them without splitting a large assembly:

```bash
for connector_part in lower_clamp lower_yoke yoke upper_clamp \
         fan_clamp_left fan_clamp_right fan_axis_drive; do
  openscad --export-format stl \
    -D 'part="connector"' \
    -D "connector_part=\"$connector_part\"" \
    -D 'export_fn=96' \
    -o "mechanical/printables/$connector_part.stl" \
    mechanical/fan_robot.scad
done
```

Use the STL files as the Bambu Studio inputs.  Per station, print two
lower clamps, one lower yoke, one yoke, two upper clamps, one left/right EDF
clamp pair, and one `fan_axis_drive` keyed hub.  Both fan clamp halves now have
integral 15 mm axles.  Insert those axles through the 15.5 mm yoke bores, slide
the keyed drive hub onto the 7 mm square end from the servo side, and retain it
with an M3x30 cross bolt.  The hub's four-hole face bolts to the ST3215 metal
turntable with four M3x10 screws through 3.4 mm clearance holes; the metal
turntable does not pass through the yoke.  Fasten the lower yoke to the
lower-servo flange with four M3 screws
through its plain clearance holes; the flange supplies the M3 threads, so this
joint does not use nuts.  Select the screw length from the printed yoke
thickness, spacer stack, and available flange thread depth.  Retain the
opposite hollow axle with an M5x20 bolt, thrust washer, and locknut.  The old
`fan_axis_passive` part is no longer used.  Regenerate and print
`fan_axis_drive` and `fan_clamp_right` together so the 7 mm key and socket
match.  Fit the M3 nuts in the split clamp lugs before closing the clamp around
the EDF.  Use four M3x70 screws for the
upper servo cage.  Install their four M3 nuts in the
hexagonal pockets on the inner face of the yoke, then insert the screws from
the outside of the two `upper_clamp` bars.  Both `upper_clamp` and
`lower_clamp` contain through-holes only; the lower clamp nuts remain captured
in the fixed base servo deck.  The three sectors are intended to be
joined from the underside with flat plates or metal brackets; verify the
assembled seams and fastener clearance before running the EDF.

For the default `40 mm` fan configuration, use four `M3x45` lower-clamp screws
per station.  The lower passive yoke has an `8.4 mm` bore for an `8 mm` outside
diameter metal sleeve; the fixed support has an `M5` clearance hole.  The
sleeve preview has a `5.4 mm` inside diameter and an `8.15 mm` length, with two
`1 mm` thrust washers (`8.2 mm` inside / `12 mm` outside diameter), an `M5x30`
bolt, and an M5 locknut.  Fit the sleeve length to the actual printed stack so
tightening the locknut clamps the sleeve without pinching the rotating yoke.
At the original `70 mm` fan size, the sleeve length becomes `11.25 mm` and the
calculated lower pivot bolt length becomes `M5x40`; the sleeve and bore
diameters remain unchanged.

The lower-servo four-hole flange is on the station's `+Y` side, with the
passive pivot and its base support on `-Y`.  The rectangular four-hole
connection to the yoke stays behind the passive support, with clearance for
the full-size lower servo.  Regenerate and print `base-quadrant`, `lower_clamp`,
`lower_yoke`, and `yoke` as a matching set after changing these dimensions.
The rear connecting arm runs outside the passive support.

For a preview PNG when a display server is unavailable:

```bash
openscad \
  -o mechanical/fan_robot_base.png \
  --camera=0,0,140,55,0,0,500 \
  --projection=perspective \
  mechanical/fan_robot.scad
```

Keep the exported base at `100%` scale.  Measure the selected EDF before
printing and update `fan_diameter_mm`, `fan_length_mm`, and the servo/link
clearances if the purchased hardware does not fit the 70 mm envelope.

## Ball calibration holder

[`ball_calibration_holder.scad`](ball_calibration_holder.scad) is the editable
fixture model.  Use `ball_calibration_holder_print.scad` for production exports;
the STL file is in `printables/`.
See [printing instructions](ball_calibration_holder_PRINTING.md) for export
commands and dimensions.  Printable visual calibration targets remain in
[`calibration_asset/`](../calibration_asset/).

## Mechanical and safety notes

The EDF itself must retain its manufacturer shroud and inlet/outlet guard;
the orange OpenSCAD shell is not intended to replace that protection.  Use the
base as a jig for three fixed or gimballed mounts, and verify that the actual
jet at the ball covers the MVP `8-20 m/s` working range before enabling RL.

The model does not claim that a printed bearing, servo horn, or fastener
selection is final.  Use suitable M3/M5 hardware, retaining nuts, and hard
stops for the two axes after measuring the selected servos.  Do not run an EDF
on the bench without the purchased guard, an emergency stop, and the software
throttle limit described in the MVP document.

Before printing, measure the selected STS3215 and confirm its ear and horn
clearances.  Set `show_servo_placeholders = false` for a less cluttered preview;
the lower servo decks remain part of the `base` export, while the moving links
and upper plates are part of the `cradle` export.
