# Findings: the aerobat down on its wheels

The aerobat's landings (`machine.aircraft.wingborne.flare`, `aerobat.observer`),
what its wheels and its legs are in the simulator (`wing_substep`), and its way
home with half its wing gone (`aerobat.lame`, `aerobat.homed`, `aerobat.torn`);
held by `test_aerobat.py`. The wing, the propeller and the figures:
[aerobat](aerobat.md).

- The landing: the circuit and the final laid lines flown as the lap is
  (`airfield.CIRCUIT`, `APPROACH`), the course's off the last lap: up the
  runway's line, slowed 1.5 m/s^2 to 12 m/s by the first turn 20 m along, round
  to the near side on 20 m turns 1.8 m up, the final a glide of 0.035 to 2.5 m
  past the threshold, 11.5 m/s into the flare at 0.22 m. On 12 m turns at
  12 m/s - 12.3 deg of the stall's 15, the angle swinging 6-27 deg in gusts -
  every gusty course stalled in the last near turn and hung on the aerobat's
  propeller down the final at 2-9 m/s; on 20 m, 9.6 deg, no final of 13 past the
  stall, the circuit 0.3-1.0 s. At 10.5 m/s turns at 50 deg/s had asked CL 1.20
  past the stall's 1.10; the far side's gates stood 1.3-2.9 m off a 20 m turn.
- The flare: throttle closed, the nose up as `1 / v^2` through the air to 16 deg
  (`HARRIER_RAD`), the aerobat's sink the height over 0.5 s, 0.15 m/s at the
  least; the roll-out tail up, down on slowing, the tyres gripping across at 0.8
  of the load, 2.35 m/s^2 along. On the ground's speed a 1.1 m/s tail wind left
  the aerobat's lift 16 % short, a touch at 0.34-0.50 m/s; held off at 5 cm to
  the stall: a float of 12-38 m. Still air: a touch at 0.22 m/s and 11.0 m/s,
  0.04 m off the centreline, stopped 8 m along. Gusty, a 1 m/s tail wind on the
  floor: 13 of 13 at 0.11-0.22 m/s, 0.19-0.68 m downwind, stopped 15-22 m
  along - past the strip's first end at 16 in 10; the end now 30. Of the 13
  gusty touches five land 0.50-0.68 m downwind of the centreline: the line's
  crab eased out under 0.2 m, the aerobat's float drifting in the floor's 1 m/s
  crosswind.
- The landing, softer: flared from 0.40 m with its sink the height over 0.8 s,
  its nose let down over 0.8 s once its wheels are on, not by how near the
  floor it is: the last centimetres let go of the lift at once. In twelve airs
  it touches at 0.15 m/s in the mean and 0.20 at the most, 0.23 and 0.46
  before; its bank 0.8 deg and 3.9, 4.3 and 11 before. The aerobat's weight
  comes onto its wheels over 0.8 s and they never bear more than that, 2.9 of
  it before.
- MuJoCo kicks what slides on it: a sphere with friction that goes at 10 m/s
  is given 200 N for a step of 2 ms some 14 times a second, its cone a pyramid
  or round. The aerobat hopped 19 times over 1.4 s of each landing. The wheels
  have no friction there now (`condim="1"`); what holds them back along,
  across and as they turn on the spot is `wing_substep`'s own, by what they
  bear.
- The aerobat's tail dropped 0.17 m at 1.4 m/s in every landing, however soft:
  let down under 4.4 m/s, where the elevator has 1.4 N m for the 1.8 its
  weight takes. Let down from 8 to 5 m/s, where that has 5.5 to 2.1, it comes
  to rest at 0.3.
- A propeller of a fixed pitch does not brake: the law turned its pull about
  as it rolled out, at 0.22 g, and it hissed 20 dB over the glide. The
  propeller turns with the air it meets now, 300 rad/s to its idle in 2.5 s,
  no faster than 140 a second; the wheels brake at 0.35 of what they bear, and
  the aim is 2.5 m nearer: it stands 3 to 4 s after, 27 m along at the most,
  the runway's end at 30.
- The aerobat's page flown whole, show, laps and both landings, in sixteen
  airs, struck the limbo bar or the floor in most of them on those legs, where
  the suites had flown 75 s of it and landings told true heights. Held on its
  brakes for its run-up its law was not stepped: it began on a heading of none
  and turned the aerobat 50 deg off the runway in 0.3 s, 15 m off the line at
  its near end. And its height is told 1 to 3 cm too high with its satellites
  lost a while: its wheels touched at 12 mm, it counted itself down at 10, and
  floated on them 40 m at 8 m/s; then their drag was read as 5 to 11 m/s of
  wind on its nose, its tail held up and its propeller turned for that till it
  stood, and the stick, held back at once, dropped the tail at 2 m/s on its
  own hull. Now the law stands on the brakes with it, a touch is counted 37 mm
  up, a landed aerobat holds the wind it had, its tail is down by the time it
  rolls 0.6 m/s, and the stick comes back once that is: nothing struck in
  sixteen of sixteen, 0.15 m/s as it touches (`test_its_page_flies_the_laps`,
  `test_it_knows_its_wheels_bear_it`).
- Half its wing torn off as it flies (`aerobat.torn`, `aerobat.lame`,
  `aerobat.homed`; B on the aerobat's page): what is left weighs 1.87 kg of 2,
  its middle 21 mm out to the half that stands, and turns about its nose by
  0.028 kg m^2 of 0.044. That half lifts 0.29 m out, and its aileron's push is
  no couple any more, so level flight is none of its ways. On its side the half
  meets the air edge on and lifts nothing: the fuselage's side, 0.19 m^2, and
  the propeller bear the weight, its nose 18 deg up at 16 m/s and 24 at 13,
  with a third of the rudder.
- The gyro alone tells of it: its roll beside what its ailerons, its propeller
  and both halves would give sums to 2.5 rad/s in 0.02 to 0.7 s, and to none
  over a show in rough air. Which half is gone is told by how the air on the
  other rolls it as that is loaded, what has long been there left out: a wind
  read 0.5 m/s wrong rolls it all the time and had it on the wrong side for
  seconds. The wing's own damping and where the servos stand are reckoned with,
  or they are taken for that.
- The way home: to 60 m short of the runway's middle at 16 m/s, braked at
  2.5 m/s^2, round on its propeller and in along the line, down 5 m/s and
  flared. Of two nights' moments a wing was torn off at, 220 of 220 come down
  on the runway in gusts and turbulence on the instruments, 211 to lie on the
  side and nine blown over on the back; on the laps one in fifty strikes, a
  gate less than a second ahead. Climbing at full tilt the half stands across
  the air and holds the roll with the aileron at its stop: the nose goes into
  the air first, past 5 m/s through the wing.
- The motor is cut as the tail's tip is 10 cm off the runway, at 13.6 m/s. That
  is down 0.18 s after at 0.56 m/s, the nose let down then at 75 deg a second,
  and the propeller meets the asphalt 0.4 s later and stops: what turned in it,
  0.8 N s at the blade's tip, throws the nose aside by 2 deg. The aerobat
  slides on its low wheel, its cowl's side and its tail's tip at 0.4 of what
  they bear, 4 s and 24 m, and lies with its wing up: those three hold it, 45 mm
  inside, so that 5 m/s across the wing blows it over.
- Rolled over on its wheels at the end it could not be at any speed it flies
  at: the half lifts back by the speed's square, 3.9 N m at 11 m/s where its
  aileron has 4.7 and the motor's torque takes 0.7 of that, with the left half
  gone. Slowed to 5 m/s on its tip it can, hung on its propeller.
- Blown for what its lone aileron was asked in a gust, its tail had it climb
  at 10 m/s to 230 m: its propeller is turned up for its elevator and its
  rudder alone. MuJoCo lays a body's middle once and for all where it is
  built: the shapes are moved about that instead, and their boxes not asked.
  A wheel grips and rolls where its belly is down, and not as it lies on its
  side with its middle as low.
- Legs that give: its wheels' contacts were stiff, 0.03 s to rest, and a craft
  put down at 1.5 m/s stayed where it came down. Each wheel stands on a spring
  now, as stiff as it bears, so that all sink as far: 11.7 mm as it stands
  (`leg_sag_m`), 4.6 swings a second as a filmed one's, damped by 0.08 as a
  carbon leaf on foam is taken to be and by the air over its wing by as much.
  MuJoCo gives a contact its own share of what it bears, its impedance: at 0.9
  a craft stood 1.2 mm into such a spring, at 0.05 as far as it weighs. In
  twelve airs it lands as it did, 0.14 m/s in the mean and no hop; down at 1.9
  m/s it is thrown 12 cm up for 0.3 s and comes down twice more, and over 2
  its propeller meets the floor. The legs hang longer in the air, so the
  aerobat levels its wings from 0.125 m and not 0.09: a low wheel met the
  ground at 12 deg of bank.
