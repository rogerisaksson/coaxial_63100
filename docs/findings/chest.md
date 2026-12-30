# Findings: the chest that bears the shoulders

Each shoulder is lifted aside by a drive on the chest, through a crank, a rod
and a horn on the shoulder's gimbal (`tools/render/shoulder_kinematics.py`). The
rod ran ahead of the drives, 126 mm out at the collarbones. There the chest was
as deep as at the bust, and from the side the robot was a box.

## Turned back to front

The drive's gearbox faces the back now, and crank, rod and horn lie in one plane
between the drives and the spine. How far ahead of the trunk's axis the bare
chest reaches, by height in the trunk's frame:

| Height, m | Rod ahead, mm | Rod behind, mm |
| --- | --- | --- |
| 0.34 | 126 | 77 |
| 0.30 | 126 | 97 |
| 0.28 | 126 | 99 |
| 0.22, the cups | 130 | 120 |

- The horn is a lug of the gimbal's own front carbon cheek, so no arm of its own
  reaches round. The crank clears the drive's motor on a raised boss.
- The least lever over the travel is 0.44 of the crank for 0.40 before. An arm
  held straight out asks about half the torque of its drive.
- The bus no longer climbs over the shoulder. What stands highest behind it is
  337 mm up for 362, and the shoulder blades are 10 mm shorter for it.

## One sheet of carbon for two printed arches

Each drive hung on a printed arch of 131 g off the spine's tube, and the two
went through the trunk's own drives by more than 2 000 pairs of triangles. One
sheet of carbon, 6 mm thick and 151 g, bears both drives now
(`tools/render/chest_plate.py`): between the clevises' front pins, and down to a
tongue of the spine's seat by three screws on the centre line. The least margin
past the factor of 1.5 is 2.4, at the drives' flanges' screws.

The drive's printed collar holds at 3.5 in the FE on 1.7 mm voxels.

## Shown in the wrong place

The page turned a shoulder's stage about the arm's origin, 49 mm beside its own
axis. With the arm level the drawn arm stood 7 cm from where the model has it.
Every segment and every stage stands as the model's now, to the last bit
(`test_views_hoses.py`).

## The cups

Two low domes over the drives, 10 mm high, of the same honeycomb as the other
guards (`[guards.cup]`). Laid as the drives' own flat covers they stood out of
the chest as a shelf. The upper chest runs down to them in one line.
