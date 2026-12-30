# Findings: what lies down the robot's back

Between the pelvis's end and the trunk's lowest guard the back stood open. Bowed
58 degrees the gap was 22 cm for 9 standing, and the robot looked broken in the
middle. Plates lap there now as on a lobster's tail, two runs of them and a
shoulder blade a side, of the same honeycomb as the other guards. Where each lies
is one sum (`machine/body/lapped.py`, `[guards.lapped]` of the build): the model
weighs what the page draws (`coaxial/graphics/back_plates.py`).

## A plate hangs by its head

Triangle pairs that cross, seven to nine plates over the spine's travel
(`clips.crossed`):

| A plate is laid | Pairs a pose |
| --- | --- |
| by its middle on the strap's curve | in the housing and the drums in every pose |
| by its head, along the curve there | 3 000 to 13 000 |
| by its head, on the plate under it | none |

Along the curve a plate stands in the next one wherever the back is hollow: 11
degrees a plate make 10 mm at its foot. So each is turned out from the one under
it until it clears that one's head and, at its own foot, its face
(`lapped.hung`). Across, two that stand askew take what that lifts their
edges by.

The strap is held by the pelvis at its foot and the trunk at its head, and
stretches alike all along, so the plates stand even: 19 mm apart upright, 39
bowed 85 degrees, 14 leant back 30. They are 56 mm tall and lap by 15 at the
least.

## No angle at the pelvis

Strung from the top edge of the pelvis's beam the first plates took the whole
bend: 0, 40 and 71 degrees over the lowest three at a bow of 58. The beam bears
the rods' balls 85 mm behind the spine's joint, so its rear edge stands out
whatever bends over it. Held lower, over the seat, and leant 16 degrees in, the
run goes over that edge as one arc from the seat to the trunk, no plate more than
23 degrees from the next at the travel's end.

- A strap that keeps to the trunk further than to the pelvis goes clear of the
  cranks with the waist turned 50 degrees, and bends sharper at the pelvis. The
  lower hold does both.
- The upper hold is 97 mm behind the trunk's axis, level with the ribcage's lower
  edge. At 85 a notch showed there between ribcage and small as the robot bowed.
- Of 49 poses two cross: bowed 10, rolled 20 and turned 30 at once a crank's eye
  comes in over a plate's side, and bowed 85 so the beam's corner does. The suite
  holds the robot's own poses and each joint's ends (`test_views_back.py`).

## The neck had armour already

- The back's one stiff guard, a V 98 mm behind the trunk's axis, stood out at the
  nape as a collar: the neck reaches 75 there. The upper run ends at the neck's
  foot in its place, 75 mm behind.
- The neck wears four vertebrae and three ribbed hoses round the head's leads.
  They flexed where the head is drawn alone, and on the page they were one stiff
  piece: nodded 60 degrees the lowest vertebra swung out 37 mm behind the line
  from the trunk to the neck. They bend there too now (`head_coax.BENDS`): the
  foot stays with the trunk, the top goes with the head.

## The shoulder blades

A man's shoulder blade turns a third of his arm's lift once the arm is well up,
and so do these, past 30 degrees: 22 degrees with the arm level, 48 with it
straight up.

- 109 mm behind the axis, 8 over the shoulder's own covers, with their feet 26
  over the plates, they read as a hunch. Close on the covers and their feet leant
  in 3 degrees, the dressed back's outline from the side is within 4 mm of the one
  without them.
- Leant in, a foot met the shoulder's stage as the arm went past 135 degrees. The
  foot comes out with the lift, level once the arm is.
- They stood 349 mm up, over the bus that climbed the shoulder. That lies lower
  now ([chest.md](chest.md)), and they end at 339, 3 mm closer in.

## Printed

A plate is a skin of 0.9 mm with a rim and a honeycomb of 0.6 to 0.9 on it, each
a closed body. Standing on its foot 0.2 to 0.4 cm2 of it hang more than 45
degrees, under the drawing's own noise of 0.5 (`tools/render/solids.py`); on its
back 36 do. All sixteen stand on one 256 mm bed:

    python -X utf8 host/tools/render/prints.py --group back --stl FOLDER

They weigh 90 g with their strap, and the V and its hoop are gone: the robot is
60 g heavier. The strap is not drawn.
