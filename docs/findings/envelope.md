# Findings: the envelope in flight

The thermal envelopes of the quad's boards in flight: a climb, a hover, what a
board may carry (`thermal_run.c`, `terminal.views.quad.flight`); what the rotors
pull (`machine.aircraft.pull`). The quad's own: [quad](quad.md); the board's:
[FINDINGS](../FINDINGS.md).

## A climb

Full tilt from a hover on four stand-in boards, still air, the heat's clock
ten times the flight's:

| The four's pull | Their amps, the legs at 0.9 | Throttled | Tilt at the most | Apex, m |
| --- | --- | --- | --- | --- |
| a share by rule on the envelopes' room, read 10 times a second | 33, 8, 32, 18 | each alone, to 0.10-0.42 of the clamp | 83 deg | 21.6 |
| the same, each rotor's own cap in the allocation | 44, 33, 44, 44 | each alone | 33 deg | 29.1 |
| a hold per board, the legs' mean squares counted | 50.8-51.2, 43.7-43.9 at the end | none | 9 deg | 37.3 |

- A leg's node is 0.12 J/K behind 28 K/W: 57 A had the legs at 0.90 of their
  envelope 0.2 s on. Each board throttled alone within one read and the frame
  went over.
- A board says what may be carried (thermal op 4, `hold_amps`, MINOR 32): the
  most current with every node the clamp reaches keeping 0.5 s to the throttle's
  point - five slices, a fifth of the way a slice - and holds the clamp to that
  current. From a hover's 87 C all of the clamp's 90 A; asked the top, 60 A 0.16
  s on and 66 to hold, 52 at 0.24 s, then 48 falling to 44 as the patches warm,
  the legs at 0.89-0.90, nothing throttled. On the throttle's own 2 s the board
  had 47 A of 60 from the hover.
- The stand-in gave the heat one sample of the phases a slice: at 1.4 kHz a leg
  stood 30 K over a neighbour by where the samples fell (133-166 C), and the
  leg's board throttled first. Counted a period as the board's sync counts
  (`world_drive_window`): 157, 152, 156 C.
- The flight's share is the least of the four's holds, of the clamp, read a
  step; a rotor's cap what the board's current reaches from the rotor's speed.
  Counted from the speed and the loop's slew, a rotor behind the ask had the
  next ask cut to that cap and the laps were 0.3 s the longer.
- A rotor's speed for a current without the rotor's own friction (0.49 N m of
  2.04 at 612 rad/s): asked 659 where the rotor held 612, the tilt had no rotor
  to answer with and stood 19 deg off late in the climb.
- A board's loop winds no further than the drive carries of the current asked:
  the clamp with the derate, and what the link's volts leave (`drive_room`,
  `machine.aircraft.pull.room`'s); `SpeedPI`'s sum and the drag's current, and
  `PI`'s sum, stay inside the room (`ctrl_loop_step`). Wound, full tilt's loops
  asked 58-62 A of boards holding 45-49: a rotor's ask fell 39 rad/s in 0.18 s
  before the rotor's current did, the four 5.2-10.5 A apart and the frame
  9.4-15.2 deg off at the most in six airs; told, 4.4-5.9 A and 8.3-12.4 deg in
  eight. On 44 V, asked 60 rad/s past the link's top, a rotor's current fell
  0.42 s after the ask began to, the ask 66 rad/s under the speed; told, 0.12 s,
  the ask 20 over the speed yet. The laps wind none: the race is the same to the
  last digit.

## The race on the hold

- The boards keep 88-100 % of their pull at the least where 34-60 %: SOA
  0.76-0.86. The plan at 0.399 of the pull came into gate 7 1.1 m high off the
  dive in two winds of three - the ideal rotors' did in one before -, the discs
  100-109 deg over where 121-131 in still air.
- `course.PULL` gridded alone: 0.34 and 0.36 whole, 32.41 and 29.54; 0.37 29.21,
  34 flights of 34 whole in eleven winds; 0.38 one struck. Laps 14.2-14.4 and
  14.5-15.2 s where 13.8-14.3 and 14.3-15.3, a tip 0.16-0.17 m inside the
  margin, the ideal rotors' whole in every wind.

## A hover

- A board in a hover (62.7 V, 8.1 A, 2 014 rpm) makes 9.4 W: the legs' dry
  switching 6.45 (2.15 W a leg at 63 V and 50 kHz), their conduction 1.0, the
  shunts 0.34, the rest 1.55. Dry at 63 V the board makes 8.0: the hover's amps
  add 1.4 W.
- The wash takes the laminate under the legs from 91 C in still air to 60, the
  laminate's middle from 52 to 36; the legs stand 30 K over their patches in
  either, 87-90 C: 0.44 of their envelope before any pull is asked.
- At 25 kHz the bench's dry rise halves (17.7 and 9.2 K at 60.8 V): TODO.

## What the rotors pull

`machine.aircraft.pull`: a rotor's top from the motor, propeller and link,
against the law on a stand-in (`test_quad_pull.py`):

| Link, clamp | The law, rad/s on A | The space, rad/s |
| --- | --- | --- |
| 63 V, 60 A | 703.3 on 60.0 | 703.3, the clamp's end |
| 63 V, 90 A | 721.2 on 62.8 | 721.2, the link's |
| 57.3 V, 60 A | 687.8 on 57.7 | 687.8 |
| 48 V, 90 A | 626.3 on 48.8 | 626.3 |

- The four on one pack end on the pack's link: 690.6 rad/s full, 58.1 A each,
  131 A from the pack, the bus at 57.7 V; 644.3 at the reserve. Four boards came
  to 682.7 where the space has 682.5, 0.939 of the charge left. WEP's clamp adds
  no top there: the 90 A are reach, 5 507 rad/s^2 at 500 rad/s where 2 609.
- A rotor's speed gains what the current leaves over the propeller: 3 596
  rad/s^2 at 401 rad/s where the space has 3 607; on a 44 V link, 57 A of the
  clamp left, 2 070 where 2 106, the estimate's frame a degree behind.
- Stepped to 90 A from idle a drive trips on overcurrent; asked up over 0.5 s
  the drive does not.
- Laid on the sampled angle, the law's duties waited a period and met the rotor
  that much turned (10.8 degrees at 9 400 rad/s electrical), the law's own v . i
  1 % under the stage's watts at a hover, 9.5 at 500 rad/s, 21 at 680. Laid on
  the angle at application (`drive_step` after `rotor_observer` and
  `command_frame` advance the frame): 77 W of 77 at 211 rad/s, 766 of 766 at
  500, 1 814 of 1 814 at 680 - the copper's and the shaft's within 0.1 %.
  Counted from the currents (`pull.watts`) a course's flight takes 20 % of the
  charge where 8, 67 A at the most, the bus to 57.5 V; the routine 12 %, full
  tilt 129 A and 56.3 V.
- A lap turns the rotors 517 rad/s at the most, their currents at the clamp in
  their spools: the lap is flown on the rotors' reach, not the top. The pull of
  the lap's plan is the clamp's, 703.3 rad/s on any charge, and a row's reach
  the link's. Planned on the pack's top the lap slowed as the pack emptied: 14.6
  and 15.1 s, 15.2 and 15.5 from 60 %.
- The race on the rotors' pull, 12 flights: 28.94 where 29.09, a gate's frame
  0.05-0.18 m inside the margin. In fourteen winds 34 of 34 whole, the boards'
  laps 14.3 and 14.5-14.6 s where 14.5-14.8, their pull 80-85 % at the least
  where 73-84.

## The shell

A row's pull is the space's where the flight is (`flight.shell`): the rotors'
top on the least clamp a board holds - the flight's 60 A at the most - and on
the pack's charge. Spent with the pack at the reserve or the pull under 1.5 g;
fit with every board holding the flight's clamp. No share by rule, no timer, no
emergency: `envelope`, `GONE_S`, `FIT`, `emergency` and the law's `short` are
gone, and the look-ahead ghost (`quad.Sky.ahead`, a second world).

- The lap's sphere is the plan's own, 0.37 of the clamp's pull, till the rotors
  have less - a board holding under 25 A. Told the boards' hold from the first
  amp, the stuffy room's laps were 14.5 and 15.1 s; untold 14.3 and 14.5 at the
  same SOA, 0.86, and 14.3 and 14.7 in a wind at 0.94.
- The loops' clamp is WEP's, 90 A, their slew scaled with speed (`pull.slew`):
  2 898 rad/s^2 at idle rising continuously to WEP's 4 347 rad/s^2 past 300 rad/s.
  Rotors near idle preserve estimator stability while spools at speed achieve
  full acceleration without striking the floor.
- The boards hold all 90 A through a routine but at full tilt's end, 43;
  57 at the least in a lap; 90 on the floor at once - no flight waits to
  cool.
- The race, 12 flights (and 12 unseen on seeds 6..8): 27.69 cost, 24 of 24 whole
  across winds, rooms and pack charges, a gate's frame 0.08-0.14 m inside the
  margin, 0 strikes; boards' laps 13.8 and 13.8 s in all eight board trials,
  rows keeping 92 % of the clamp's pull at the least on a full pack (87 % from
  60 %), mean rotor thrust 27-28 % of top (72-73 % left unused), WEP taken
  0.6-0.8 s a flight, SOA 0.60-0.68.
- The power loop's catch (204) on WEP's clamp: 70 A where 61, over to 171
  degrees where 164, caught in 0.50 s where 0.46.
- Toasty, 45 C: boards configure their thermal situation and idle warm-up in
  room ambient before lifting; warmed at idle on the floor, steady-state hold is
  57.7 A, under the 60 A flight clamp. `flight.shell` fit evaluates False,
  holding the frame safely cooling on the floor instead of lifting into a dive
  strike.

## The lift and the burn

The lift (`launch`, any pace) and the stop (`stop`, any pace) on all the
rotors have, braked from the lead the frame moves while the rotors spool -
`aerokin.spooled`, to the pull falling, to idle rising - and a pass goes by,
the brake's fixed 0.55 gone (`vertical_climb_brake`); the page's path, four
stand-in boards, HASTE 10:

| | Before | After |
| --- | --- | --- |
| lift to 1.45 m | 0.82 s at 0.95 m/s, 9 A | 0.96 s, 3.2 m/s, 73 A, 1.50 at most |
| full tilt, 2 s | 43 m, 24.8 m/s, 680 rad/s | the same |
| the fall | 10 m/s, the pace's | 13.4 m/s, the drag's |
| the burn | 44 m/s^2, from 7 m | 83 A, from 3.4 m, 0.10 at the mark |
| four gusty winds | - | 10-13 m off, 0.10 at the mark, 0 struck |

- On all the room without the lead the quad struck: rotors 86 to 650 rad/s in
  0.2 s, 2.7 m of a 3.4 m stop, a leg lagging at 85 while the others were
  at 400, the frame tilted onto a foot at 0.16 m.
- Full tilt is the link's: 680 rad/s on the sagged bus at 55-57 A, the hold
  falling 1 A a 40 ms from 90 to 59 in the 2 s - the thermal limit meets the
  link's at 2.5 s. Over I_MAX 0.3 s.
- The helicopter's drives at 22-25 A of the 90 held, the worst node 0.51: 271 W
  at the governed top loads a 63 V 100 A stage at a third of the stage's clamp
  and none of the envelope; the governor, not the sink, is the helicopter's
  ceiling.
