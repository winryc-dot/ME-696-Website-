# ME 696 magnet stage: simple version

All parts were built from the team's own servo and horn models. Everything fits the Bambu X1 Carbon except the platform sheet, which goes on the H2S. Units are mm.
Suggested settings: PLA or PETG, 0.2 mm layers (0.12 mm for the gear and track teeth), 4 walls, 30 % infill. The parts are already oriented for printing, and none need supports.

| File | Qty | Size | What it does |
|---|---|---|---|
| 01_track_rail_rack.stl | 1 | 200 × 135 × 28 | Base with a dovetail rail and the rack the gear runs on. |
| 02_cart.stl | 1 | 119 × 107 × 24 | Slides on the rail. Holds the drive servo upside down and has a pedestal for the steering servo. |
| 03_gear_m1_z64.stl | 1 | Ø66 × 6 | Module 1, 64 teeth. Bolts to the drive servo horn. 270° of servo rotation is about 150 mm of rack, but the track allows about 80 mm of cart travel, so limit the servo range in code. |
| 04_head_bracket.stl | 1 | 62 × 70 × 55 | Bolts to the steering servo horn and holds the continuous servo on its side. |
| 05_magnet_holder.stl | 1 | 43 × 24 × 44 | Bolts to the continuous servo horn. The magnet glues into the cup. |
| 06_leg_40mm_x4.stl | 4 | 36 × 36 × 144 | Holds the acrylic sheet so the robot is **40 mm** from the magnet center (~25 mT). |
| 07_leg_50mm_x4.stl | (4) | 36 × 36 × 154 | Optional second set for **50 mm** (~13 mT). Print whichever set you need, or both. |
| 08_platform_sheet.stl | 1 | 150 × 262 × 3.2 | **Print on the H2S** (too big for the X1C). The robot rolls on it. It has ruler ticks every 10 mm (long ticks every 50 mm) and marks at each end showing the line the magnet travels along. |

## Assembly
1. **Drive servo:** mount it upside down (shaft pointing down) in the cart's side cut-out. The ear rib drops into the slot. Fasten with 4× M3×16 and nuts underneath. Put the horn on the shaft, then the gear (its pocket fits over the horn), with 2× M3×8 into the horn's arm holes. Slide the cart onto the rail from one end so the gear meshes with the rack.
2. **Steering servo:** shaft up. **Slide it in sideways** from the open side of the pedestal (the side away from the rail), with the ears riding on top of the pedestal. The wire grommet goes in the small notch, and the cable bends down through the opening. Fasten with 4× M3×12 and nuts, reached from the open ends. Put the horn on.
3. **Head:** set the bracket onto the steering horn (the pocket fits over it) and fasten with 2× M3×8. **Drop the continuous servo into the open-top slot** in the wall, with the shaft facing away from the wall and the cable end behind it. Bolt it with 4× M3×14 and nuts.
4. **Magnet:** put the horn on the continuous servo, then the magnet holder, with 2× M3×8 (use stainless or nylon screws if you have them). Find the magnet's N face with the Infineon sensor or a compass, and glue the magnet in so **N faces sideways**, not out of the cup opening.
5. **Stand:** the printed sheet sits on the 4 legs, one under each corner, with each leg's L-shaped lip on the outside. Line the end marks up over the magnet's path (the long side of the sheet runs across the track). Print the sheet on a smooth plate, or turn on ironing, so the robot rolls on a smooth surface. A brim helps keep the corners from lifting. Measure the actual magnet-to-sheet distance with the sensor.

## Key heights above the table
- Magnet center: 104.1
- Robot surface: 144.1 with the 40 mm legs, or 154.1 with the 50 mm legs
- Highest point of the spinning holder: 135.1, which leaves 5.8 mm below the sheet

## Hardware
About 20 M3 screws (8–16 mm long) and 12 M3 nuts. Check that M3 threads into the horn's Ø2.5 arm holes. If it doesn't, drill those holes out to 3.2 mm and use longer screws with nuts.

The generator is `make_stage_v2.py`. Edit the numbers at the top and re-run to regenerate.

## Changes (Dec 1)
- Horn pockets (gear, head bracket, magnet holder) now include the horn's **10.5 mm hub-to-arm fillet**, measured from the horn model. There's about 0.24 mm of clearance all around.
- Steering-servo pedestal: the servo **slides in from the side**, so the wire never has to pass through a hole.
- Head bracket: the wall cut-out is an **open-top slot**, so the servo drops in from above.
- The drive-servo spot is unchanged, since its wire stays above the plate.
- (Dec 2) Ø7 hole over each horn's center screw: a through-hole in the gear (screwdriver access), and a 3 mm deep recess in the magnet holder (clearance for the screw head).
- (Dec 2) Head bracket center hole changed to Ø3.4, the same as the two arm screw holes, so an M3 screw can go through the bracket into the servo shaft.
