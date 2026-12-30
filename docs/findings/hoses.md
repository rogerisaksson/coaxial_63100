# Findings: a hose over a joint

The robot's bus runs in a hose of 10 mm from drive to drive, and may bend at
20 mm. Over a joint it hangs between two outlets, one on each side
(`tools/render/hung.py`; on the page `machine/world/hoses.py`). Everywhere else
it lies still, clipped.

## Two outlets that face each other give it two lies

At the knee, the elbow, the hip and the shoulder both outlets were aimed at the
joint's axis from either side of it. Midway through the travel they faced each
other. A hose with any slack buckles there to one side or the other, so it lay
in one of two ways and went from the one to the other as the joint turned:

| Joint | Where it changed sides, deg | Through |
| --- | --- | --- |
| knee | 127 bending, 44 straightening | the knee's drive and its stator |
| elbow | 73 and 67 | the stator |
| hip | -63 | the roll's link |

In the wrong one of the two the shoulder's bent at 12 mm. Which one it took hung
on the number of links it was told by: 20.6 mm at one length, 12.3 at 2 mm more.

An elastica clamped in both fittings tells which lays have one lie alone, and
how tight it bends over the whole travel. The still outlet 40 degrees round from
across the other, its arm 5 degrees off the way to the axis and the other's 44
to the same side (`tees.BOWED_DEG`), nothing else moved:

| Joint | Least bend facing, right lie and wrong | Bowed one way |
| --- | --- | --- |
| knee | 28.3 | 30.4 |
| elbow, the other way round | 21.5 and 11.6 | 21.7 |
| shoulder, its own angles | 20.6 and 12.3 | 22.8 |

Bowed as the knee is, the elbow's cross stood 56 mm behind the arm. With the
arms hanging it went into the back's plates from 44 degrees of the waist's turn
on. Bowed the other way and 60 degrees round it stands up along the upper arm
and clears them by 8 mm at the end of the turn (`elbow_hosed.BOWED_DEG`).

There and back they lie alike to a tenth of a millimetre, seen along the joint.
The hip turns through 210 degrees and its thigh's outlet is a straight riser:
bowed one way it wants 45 mm more of hose. There the two still face each other.
On the page that hose alone is told the drive's guard to keep off.

## Slack

- A hose is cut 6 mm longer than its outlets ever stand apart
  (`hung.SPARE_M`), the knee's as the rest. At 2 mm the joints' ends drew them
  near taut, and at 10 two of them bend tighter than they may.
- One shorter than 50 mm, ten of its radii, has no slack and is bent by its
  fittings. Such a stretch is a pipe (`tees.bound`).

## What rays found

`tests/hose_kit.py` lays the drawn robot's parts in MuJoCo as they are, no hull
of them, and looks out from the middle of each hose with fans of rays, which
told what no eye had:

- The elbow's hose hung 14 mm off its rotor's outlet on the page. The elbow's
  drive stands on the forearm's own hinge, 12 degrees oblique, and the hose was
  laid as if that were square. The outlet it leaves was not drawn at all.
- The hip's trunk ran 20 mm into the block's ear. Wound round the roll's axis
  from an arm straight aside it bent at 15 mm too. An arm 50 degrees behind and
  one curve from there to the pin clears the block and bends at 31.
- The calf's trunk ran its last 30 mm inside the shank's seat. The hose ends at
  the seat's face now, and the cable goes on alone.
- The hip's yaw's hose went 3.7 mm into the yoke's eye with the hip turned out.
- The shoulder's bus ran through the gimbal's bridge, its block and its housing.

## Not yet

- No print has a hole where a cable goes into it. The channels through the seats
  and the saddles are told in the sketches' words alone.
- The pipes are drawn, not bought: none has a stock's size or a row in the bill
  of parts.
