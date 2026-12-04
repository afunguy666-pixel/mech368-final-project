# Rev3 chassis and navigation geometry

**The modeled car is about 164.28 mm long, 131.41 mm wide and 99.72 mm high in its driving stance. It exceeds the 150 mm upright cylinder limit.** The plate alone is 155.32 mm long. Check the course requirement before committing to this chassis.

[Download Rev3 CAD](Rev3-CAD.zip) · [Geometry in mm](geometry.json) · [Simulator in metres](../../../sim/vehicles/revd_tracker.vehicle)

## Open the December 4 assembly

Extract the whole ZIP and open `SolidWorks/寻线小车装配体.SLDASM` in SolidWorks 2025. Keep `External-context.SLDASM` beside it for older in-context references. For other CAD tools, use `Rev3.step`. The [older archive](../MECH368-vehicle-SolidWorks.zip) predates the axle move.

The new assembly was saved on December 4 at 00:28 Vancouver time. SolidWorks reopened the Pack and Go copy with all 14 documents local, 15 components and 70 mate references. The component transforms and visibility matched the source. The archive includes those transforms in metres. A fresh STEP export opened in OpenCascade and replaces the incomplete earlier export.

**Only the left wheel and motor mount are modeled.** The simulation mirrors them across the centreline. Two hidden PCB supports are excluded. Check the installed right wheel, battery and cable overhang, loaded pitch and tread spacing before driving. The dimensions above include the mirrored wheel.

| Individual STEP export | Part dimensions X × Y × Z (mm) |
| --- | --- |
| [Chassis plate](parts/chassis.step) | 155.318 × 71.414 × 3 |
| [Front battery holder](parts/front-battery-holder.step) | 68 × 45 × 18 |
| [Motor mount 2](parts/motor-mount-2.step) | 35 × 16 × 10 |

OpenCascade imported each separate part as one valid solid. The JSON records source names and SHA-256 hashes.

## How the assembly maps to the floor

The origin is the floor below the drive axle midpoint. Positive x points forward, positive y left and positive z up. All lengths below are in mm.

The axle moved from plate x = −15.25 to −45. Its new z is −9. The front holes moved from x = 58.5 to 88.5. The line row is therefore 133.5 ahead of the axle before pitch correction. With the 4.9 spacer fitted, rotating the exported geometry about the axle until the caster and wheel both touch the floor gives a **1.29866° nose-down pitch**.

For an assembly point, set X = plate x + 45 and Z = plate z + 9. With nose-down angle θ, the floor coordinates are x = X cos θ + Z sin θ and z = 22.5 − X sin θ + Z cos θ. Lateral position is unchanged.

| Feature | Nominal geometry |
| --- | --- |
| Wheels | Ø45, tread width 15. The modeled outer face is at y = +65.707. Mirroring the tread centre at +58.207 gives 116.414 track. |
| Caster | Mount centre 110 ahead of axle before pitch correction. |
| Line row | y = −30, −10, +10, +30 from right to left. The simulator projects the midpoint ray to x = (133.5 − 22.5 sin θ) / cos θ = **133.024**. Supply 133.5 to the vehicle loader to apply pitch once. |
| Line optics | LTE-4206 in front, LTR-4206 behind. Each axis tilts inward 21.8° from chassis vertical. Nominal lowest lens clearances are 4.42 and 4.54 respectively. Pitch slightly separates the two floor intersections. The model samples their midpoint. |
| Obstacle pairs | y = ±20, yaw = 0°. The nominal lens tip lies 137.60 forward before projection. The emitter projects to x = **137.661**, height 23.63. The receiver projects to x = 137.514, height 17.13. The simulator casts from the emitter. |

## Collision checks and physical limits

The simulated footprint is the union of five outward-rounded top-view boxes for wheels and mounts, plate and caster, front optics, PCB and battery holders. Their corners fit inside a radius of 100 centred 50 ahead of the axle. This disk bounds the collision search. The boxes fill gaps between parts and can report contact early.

Run `python tests/test_rev3_geometry.py` from the repository root to check archive and part hashes, projection, collision bounds, firmware constants and simulator inputs.

Before powered trials, check the fitted tread centres, floor spots, lens clearance and cable overhang. Update the boxes for protrusions. Measure rolling distance per wheel revolution and effective track during a measured turn. Check each optical channel on the actual tape and cones. Detection range, encoder scale and motor response require physical calibration.
