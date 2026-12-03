# ME 696 magnet stage: early concept (not printed)

This was our first CAD idea. We replaced it with the simpler 8-part design (V1 first print, then V2) before printing anything from this folder.

All dimensions are in mm. The parts are already oriented for printing (flat face down).
Recommended settings: PLA, 0.2 mm layers (0.12–0.16 mm for the pinion and the base so the teeth come out clean), 4 walls, 30–40 % infill. No supports needed.

| File | Qty | Size (mm) | Notes |
|---|---|---|---|
| 01_base_rail_rack.stl | 1 | 220 × 110 × 36 | Base plate, dovetail rail, and rack. Needs a bed of at least 230 mm. |
| 02_carriage.stl | 1 | 122 × 95 × 8 | Slides onto the rail from one end. Has cut-outs for the X servo (hung upside down) and the yaw servo (upright). |
| 03_pinion_m1_z40.stl | 1 | Ø42 × 6 | Module 1, 40 teeth, pitch diameter 40, giving about 94 mm of travel over 270°. The horn recess faces the servo. |
| 04_yaw_hub.stl | 1 | Ø44 × 14 | Sits on the yaw servo's horn. Press 3 M3 nuts into the hex pockets on the bottom. |
| 05_head_bracket.stl | 1 | 62 × 83 × 44 | Bolts to the hub with 3× M3. The continuous servo bolts to the wall, lying horizontal. |
| 06_magnet_holder.stl | 1 | Ø44 × 22 | Goes on the continuous servo's horn. The hollow tube gives screwdriver access to the horn screws. |
| 07_magnet_cup.stl | 1 | Ø44 × 25 | Holds the 19.05 mm cube. Bolts to the holder with 4× M3. |
| 08_bridge_frame.stl | 1 | 224 × 150 × 6 | Has a pocket for a 140 × 70 × 2 mm acrylic sheet. Print with the long side along the bed's long axis. |
| 09_bridge_leg_x4.stl | 4 | 30 × 30 × 130 | Free-standing posts. The pins locate the frame. |
| 10_spacer_10mm_x8.stl | 8 | 16 × 16 × 14 | Stack under the frame. Each spacer adds 10 mm of magnet-to-robot distance. |

## Heights (with the carriage on the base)
- Magnet center: 100 mm above the table.
- Robot (top of the 2 mm acrylic): 132 mm, so 32 mm above the magnet center (about 50 mT, dipole estimate).
- +1 spacer under each leg: 42 mm (~22 mT). +2 spacers: 52 mm (~12 mT).

## Hardware
- 12× M3×16 screws + nuts: servo ears (holes are 4.5 mm slots, so M4 also fits).
- Horn screws: put each round aluminium horn in its recess and use it as a drill template (3 mm drill). Fasten with M3 screws into the horn's tapped holes: pinion M3×8, hub M3×16, holder M3×6.
- 3× M3×10 + nuts: hub to bracket. 4× M3×10 + nuts: holder to cup. **Use nylon or A2 stainless (non-magnetic) screws near the magnet.**
- 140 × 70 × 2 mm acrylic, or glass slides taped into the pocket.
- Dry lubricant or graphite on the dovetail.

## Assumptions to check before printing
1. Every servo is standard size: 40 × 20 mm body, ear holes 49.5 × 10 apart, ears 28 mm above the bottom, output shaft about 9.8 mm off the body center. Measure yours. The continuous servo especially must be standard size too.
2. The horn fits a Ø25.4 recess, and its outer face is about 7 mm above the servo case. This sets the pinion and hub heights. The rack teeth are 22 mm tall so they tolerate some error.
3. Check which face of the magnet is N with the Infineon sensor or a compass. Insert it so N faces **sideways** (perpendicular to the spin axis), never out of the cup opening. Glue it in.

The parametric source is `make_stage.py` (Python 3 + numpy/scipy/matplotlib). Edit the numbers at the top and re-run to regenerate.
