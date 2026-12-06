# uav_5inch_k230 CAD assembly

The 250 mm competition quad uses the simulator's base-link axes and millimeters. The assembly contains editable OpenCASCADE B-Reps. Each of the four print designs also has a flat, millimeter-scale STL.

- [Native FreeCAD assembly](uav_5inch_k230_assembly.FCStd)
- [Color AP214 STEP assembly](uav_5inch_k230_assembly.step)
- [FreeCAD generator](build_cad.py) and [GUI macro](build_cad.FCMacro)
- [Reload and print verification script](verify_cad.py)

## Assembly groups

| Group | Contents |
| --- | --- |
| `01_Frame_QAV250` | 3 mm lower H-frame, 1.5 mm upper plate, front camera cheeks, six 35 mm M3 standoffs |
| `02_Propulsion_2207_5040` | Four 2207 motors, vented bells, M5 hardware and paired CW/CCW 127 mm props |
| `03_Printable_Bambu_A1` | Four ribbed full guards, four landing legs with Ø8 mm rods, and the combined K230, camera, flow and laser tray |
| `04_Electronics_and_Battery` | LiPo, H743 AIO, K230, GC2093, MTF-02P, red-dot module, LoRa, receiver, UBEC and landing LED |

## Bambu Lab A1 print parts

| Part | Files | Starting setup |
| --- | --- | --- |
| Full prop guard, ×4 | [STEP](printable_bambu_a1/prop_guard_5in_full.step) · [STL](printable_bambu_a1/prop_guard_5in_full.stl) | PLA. Place two diagonally on the nominal 256 mm bed and use a short brim if needed. Use one guard per plate for a wide brim. |
| Landing bracket, ×4 | [STEP](printable_bambu_a1/landing_leg_bracket.step) · [STL](printable_bambu_a1/landing_leg_bracket.stl) | PLA. Use the exported flange-down orientation. The angled socket fits a Ø8 mm rod and takes an M3 clamp screw. |
| Landing foot, ×4 | [STEP](printable_bambu_a1/landing_tpu_foot.step) · [STL](printable_bambu_a1/landing_tpu_foot.stl) | Prefer TPU for grip and compliance. Use the flat tread as the build surface. |
| Integrated sensor tray, ×1 | [STEP](printable_bambu_a1/sensor_tray_k230_mtf02p_laser.step) · [STL](printable_bambu_a1/sensor_tray_k230_mtf02p_laser.stl) | PLA. Print deck-side down. Inspect the two angled camera braces in the slicer and use build-plate supports under steep overhangs if needed. |

Start PLA parts with a 0.4 mm nozzle, 0.20 mm layers, four walls, five top and bottom layers, and 30% gyroid infill. Use the filament profile for the TPU feet. The 146 mm guard envelopes fit in a pair diagonally. Three or four cannot fit on a 256 mm square bed without changing the guard geometry.

## Open and regenerate

In FreeCAD 26.3, open the FCStd file and expand `uav_5inch_k230`. The **Editable frame dimensions (mm)** spreadsheet drives the native deck extrusions and hole tools. For changes across mating parts, edit the dimension constants at the top of [build_cad.py](build_cad.py) and run the macro to regenerate the assembly and print files.

Open the AP214 STEP with **File → Open** in FreeCAD or SolidWorks. It carries the assembly hierarchy, part colors, and solid geometry. Use the FCStd file to edit the FreeCAD feature history.

From this directory on the build machine:

```bash
/home/zzm/.local/opt/FreeCAD.AppImage "$PWD/build_cad.FCMacro"
printf '%s\n' 'import runpy; _ = runpy.run_path("verify_cad.py", run_name="__main__")' \
  | /home/zzm/.local/opt/FreeCAD.AppImage -c
```

The build macro uses FreeCAD's GUI view providers and STEP exporter to write both color formats. Verification reopens the files independently and checks the solid volumes, key dimensions, sensor frustums, and printable meshes.

## Fit decisions

- The [simulator model](../../sim/models/uav_5inch_k230/model.sdf) supplies the coordinate system, rotor centers and handedness, component reference poses, and camera fields of view. The [verified BOM](../../docs/taobao-verified-bom.md) supplies the purchased part identities. The vendor parts are modeled from those dimensions and interference envelopes. Individual vendor manufacturing drawings and a physical print/fit test are still pending.
- The CAD brief places the MTF-02P at `(-16.5, -23)` mm. The SDF visual is at `(-16.6, -31)` mm. Landing clearance is checked at both flow-camera positions. The GC2093 is at `(+5, 0)` mm, and the laser and its Ø12.2 mm collar are at `(-20, 0)` mm.
- The CAD guard has 6 mm nominal radial clearance and a 146 mm maximum design diameter over its ribs. The SDF render ring is roughly 139.2 mm across. The printed flange mounts between the carbon arm and stator, and its three spokes and ring feet share a print plane.
- The standoffs have 33 mm shoulders and 1 mm deck pilots at either end. The two center standoffs move 6 mm forward to clear the rotated AIO corners. The rear XT60, SMA and UBEC, and several electronics connector and ribbon envelopes have small packaging offsets to clear adjacent parts.

## Verified in FreeCAD 26.3

The FCStd and AP214 assembly both reopened with **223 valid solids** and zero load errors. The smallest solid has a volume of 0.281816 mm³. The FCStd GUI reopened with 18 part colors, and a spreadsheet edit successfully rebuilt the deck and moved the motor drills.

| Assembly measurement | Result |
| --- | --- |
| Overall X × Y × Z | 322.767 × 322.767 × 220.600 mm |
| Coordinate extents | X and Y ±161.384 mm, Z −153.000 to +67.600 mm |
| Both opposite motor-center spans | 250.000 mm |
| K230 PCB | 70 × 45 × 1.6 mm |
| GC2093 PCB | 25 × 24 × 1.2 mm |
| MTF-02P | 21.6 × 16 mm PCB, 6.5 mm populated height |
| Laser | Ø12 × 32 mm, axis at X −20 mm and Y 0 mm |
| All four foot bottoms | Z −153.000 mm |
| Minimum landing-part clearance from the 80° K230 frustum | 9.866 mm |
| Minimum landing-part clearance from the 42° flow frustum | 26.055 mm at the CAD placement and 20.539 mm at the SDF placement |

The frustum test used cones that contain the camera fields of view down to the landing plane. All four printable STEPs are single valid solids. All four STLs are watertight manifold meshes with no detected self-intersections. Both formats have a minimum Z of 0.000 mm and fit within 256 × 256 × 256 mm.

| Part | STL facets | STL X × Y × Z (mm) |
| --- | ---: | --- |
| Prop guard | 6,036 | 145.887 × 145.291 × 28.000 |
| Landing bracket | 4,888 | 30.000 × 28.000 × 32.268 |
| Landing foot | 4,554 | 20.000 × 19.994 × 8.000 |
| Sensor tray | 17,916 | 100.600 × 64.000 × 25.200 |
