# Findings: the 700 class helicopter

A helicopter of our own in the 700 class, every part a CAD solid laid from one
page of numbers (`machine.aircraft.heli700.form`): the drive
(`tools/render/heli_drive.py`), the rotors (`heli_rotor.py`), the frame
(`heli_frame.py`), the canopy (`heli_canopy.py`). `heli_solids.py` weighs it,
tries it for room and tells it to a STEP file, `heli_prints.py` to a printer.
Held by `test_heli700.py`.

## What it is

| | |
| --- | --- |
| rotors | 1.558 m and 0.284 m, blades 690 and 105 mm |
| drive | a 4530 class motor on the 63100 board, 10.13 : 1 in one ring of 57 teeth, 21 + 18 and 33 + 12 |
| tail | a belt inside the boom off a pulley on the mast: HTD, 3 mm pitch, 6 mm broad, 687 teeth, on 59 and 12, 4.92 : 1; the tail's shaft 975 mm behind the mast |
| weight | 5.02 kg with two 6S packs of 5 Ah, balanced 4 mm behind its mast |
| inertia, kg m2 | 0.298 pitch, 0.355 yaw, 0.122 roll |

- The board, the motor, the gear, the pulley, the mast, the swashplate and the
  head stand on one axis, 30 mm from the ground to the board's heatsink, 315 to
  the disc. The board is as high as its library says, 15 mm, and mostly air: a
  laminate of 1.6, its parts, a finned strip. Drawn as a solid disc with the
  strip under it once more, it held the whole craft 18 mm higher.
- The belt is the size the class's own is sold in, 2 061 mm: its length says where
  the tail stands (`heli_drive.belt_long`). The pulley is broader than the boom
  (28 mm against 20): two rollers lead the belt's strands into it, 2 mm off
  its wall.
- The links that turn the blades stand on balls on the swashplate's turning star,
  30 mm out toward each blade's arm, and lean 13 degrees. Led to the ring's
  middle they leaned 27 and ended in the air over the ring.

## The sides

Two prints 10 mm thick, 243 x 198 mm, 157 g each, shaped by eight loads
(`heli_plate.py`, the robot's optimiser): 6 g up the mast, 430 rad/s2 of
pitch, the tail's 60 N, 10 g on one leg ahead and behind, the packs at 20 g
ahead and down, a stalled servo. The outline as it is laid, solved anew,
carries each of them more than the 2 times asked (`heli_plate.py --laid`).

- The legs' edges are kept, 10 mm broad: left free, the optimiser drew each leg
  as one thin strut. The rear leg's edge is kept on up to the boom's clamps:
  kept to the front one's height it ended as a stump that carried nothing.
- A side is one voxel through: its stiffness is badly conditioned, and conjugate
  gradients took 26 s a load case where one sparse factor takes 0.4
  (`topo_solve.moved(thin=True)`), 4e-6 apart.

## How it swings

By finite elements, the sides as thin shells, the boom, the mast and the bows
as beams, the drive, the packs and the tail as masses, held by nothing:

- The frame swings at 50 Hz up and down, 55 across, 87 fore and aft. The two
  blades beat twice a turn: 68 Hz at 2 035 rpm, between those.
- A boom reckoned alone, its root held stiff, misled: 67 Hz for the 40 x 38 mm tube, on the
  beat, 94 for 50 x 48. With the sides that hold it the broader tube
  swings at 62 and 63, nearer the beat: the tail shakes 32 g where the narrower
  one's shakes 10 (10 N across the head, 5 N m over it, 1 950 to 2 200 rpm, the print
  as stiff as told and three quarters of that).
- Sides of 10 mm in place of 8, and the tray's floor run on aft to a third screw
  either side, moved the swings across and fore and aft apart: 10 g for 26.
- The head droops under load, and the beat with it: at 1 650 rpm it meets the
  swing across, and the tail shakes 67 g. A power line's damper (Stockbridge's)
  under the boom's end, two 6 g slugs on a strand of seven 0.6 mm steel wires
  swinging at 52 Hz, takes that to 25 g and the board's from 20 to 8.
- What damps in it is the strands sliding on one another: no number for it is
  measured here. Reckoned with 2, 4 and 8 % the tail is left 28, 25 and 24 g;
  tuned 8 Hz off, 44 to 53.

## Room

- The swashplate at its whole travel, 4.8 mm up and down and 6.7 degrees over
  any way: 15 mm over the frame and 4.5 mm off the canopy at the least, its
  servos' rods with it.
- No two parts stand in one another; the belt lies on its pulley and its
  rollers.

## Prints

Sixteen prints, none with a support, on the 256 mm printer: the sides and the
fin lie, the tray lies on its floor, the clamps, the bows and the guide stand
on their profile, the canopy in three. What leans more than 45 degrees over
the bed is a bore's roof or the nose's, 6 mm broad (`heli_prints.overhung`).

- The canopy is cut 150 mm ahead of the mast and over it: the nose (66 g) and the
  middle (59 g) stand on that first cut, the tail (54 g) on its end. The skin
  leans 42 degrees at the most, the nose's; the opening's edges 44. The opening
  below closes ahead in an arch: with a square end its roof hung over 124 mm.
- Each joint has a flange either side, 5 mm broad, drawn in over 7.5 mm: drawn in
  over 5 it leaned 45 degrees and the wall's own lean on top.
- The case at the boom's end stands on a spigot in it, its roof a funnel: the
  spigot alone, in a box open ahead, touched no wall of that.
