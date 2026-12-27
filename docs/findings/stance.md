# Findings: how the robot stands and reads from the side

The coax build stands with a straight back, as the stock does. What the eye
reads as posture comes from form: the seat's net and the cut of the clothes.
A back leant back and a chest set lower were tried and are not built.

## A back leant back costs the walk

The trunk leant back on a level pelvis, the legs leant ahead to keep the mass
where a straight back has it. Walking 10 s, the double supports from 3 s on,
and of the 13 windows a tuner's table may be laid in (`tap.due`) those with a
pass that has both soles locked (`patch.locked`):

| The back's lean, deg | Double support, ms | Windows with a locked pass |
| --- | --- | --- |
| 0 | 39.4 | 6 |
| 2 | 36.0 | 6 |
| 3 | 34.7 | 2 |
| 4 | 32.6 | 0 |
| 5 | 29.4 | 0 |
| 6 | 27.9 | 0 |
| 8 | 23.2 | 0 |

- At 8 degrees no table was laid while the robot walked: `test_tune`'s walk
  stayed silent for its whole wall time and its table's test never ended.
  Docks, errands, the leap, the walk's form and the stand's campaign went red
  with it, seven suites in all.
- At 2 degrees the walk and its tables held. Three hops in a row on the loop
  in C still landed 25 degrees over, and the campaign told the pelvis's base
  parameters otherwise than ten.
- At 0 both passed again, so the lean's value is the cause, not the code that
  carried it.
- The legs' lean is innocent: legs leant 1.5 degrees under a straight back
  gave 40.5 ms; a back leant 8 over plumb legs 29.3 ms, from 12 to 66.
- Even a straight back locks in every other window alone, for 3 to 18 passes:
  the margin the tuner lays its tables in is thin.

## A round seat

- The seat's net stays the dome it was, 35 mm behind its drive, and is worn
  under the jeans. Laid tight over the drive, 15 mm behind it, or left off a
  dressed robot, the jeans hung straight down from the tee's hem and the seat
  read as flat.
- Over that dome the tee falls in 18 mm at the small of the back, from the
  line between its blades and its seat. Taken in further at the back to
  make that fall on a tighter seat, the tee stretched: 7.2 % in the moves on
  one platform and 10.4 on another, for 5.8 as cut.
- The net is drawn alone: the robot's model and its law are as they were.

## A lower bust has room, and is not built

- The chest's drives 8 mm lower have room: the pushrod 141.4 mm for 134, the
  four-bar's least lever 0.409 for 0.402, the shoulder's check still 1.5 mm
  of air and its loads x1.17. Between a drive's guard and the trunk's clamp
  stay 11.4 mm as the stock stands, 5.6 at 8 mm lower, 2.8 at 12 and 0.1 at
  20, where the trunk bowed and rolled also set the drive on a hip's.
- Built so the robot's mass and its chest's place change, and the stand's
  campaign told the pelvis's base parameters otherwise than ten and a
  rotor's inertia 2.01 % off for 2 (`test_sysid`).
- The chest stands as the stock's until those are met on the new mass.

## A T-pose

- `joints.PROGRAMS['t_pose']`, said with the legs and the trunk kept
  (`{'joints': 't_pose', 'keep': 'legs trunk'}`): each shoulder rolled out,
  held 30 s, then hung as the robot stands. The law balances the robot under
  the arms the program drives.
- Asked 80 degrees the shoulders hold at 78.4. The elbow stands 27 mm under
  its shoulder and the hand level with it, 0.527 m out: the forearm's
  carrying angle lies between them. Asked 84 the elbow is level and the hand
  52 mm over.
- Stood through it the pelvis sinks 1 mm and moves 7 mm ahead.
