# Findings: aircraft

The helicopter, the ornithopter and the aerobat on two boards each, one core
under three names (`machine.aircraft.helicopter`, `machine.aircraft.ornithopter`,
`machine.aircraft.aerobat`, `machine.aircraft.wingborne`); the quad's own:
[quad](quad.md); their shows, and the hold they are caught on:
[routines](routines.md).

## Helicopter and ornithopter

`machine.aircraft.helicopter`, `machine.aircraft.ornithopter`: one core, a
swashplate's or four wings' names on the core; their routines on ideal rotors at
120 Hz, a line a stage (hover, pirouette, orbit, spiral, flip, inverted,
tic-toc, roll, full tilt, burn, land).

| | Helicopter | Ornithopter |
| --- | --- | --- |
| hover: collective, lean | 0.34, 1 deg (the tail's thrust) | 0.34, 0 |
| pirouette | 195 deg/s, tail 0.27 | 195, aft 0.27 |
| orbit, spiral: bank, L/W | 32-36 deg, 1.19-1.45 | 32-36, 1.19-1.47 |
| flip, inverted hover | 247 deg/s, 2.0 L/W; -0.97 held | 247, 2.0; -0.98 held |
| tic-toc / wing rock | 602 deg/s, 2.9 g, L/W -3.2..3.2, tail at the stop | 648, 2.9 g, -3.3..3.2 |
| piro-flip / slash: drift | 2.4 m off the helicopter's spot, caught at 1.95 L/W | 2.4 m, 6.1 m low, 3.4 L/W |
| full tilt | 703 rad/s, 11.1 L/W, 9.6 g, 26 m/s, 46 m | 703, 10.6, 9.1 g, 25 m/s, 44 m |
| burn | from 61 m to 0.13, 3.9 g | from 55 m, 3.8 g |
| landing | -0.06 m/s, 1.6 g for a step, one skid 53 deg/s | -0.07 m/s, 0.6 g |

- The main rotor at 703 rad/s is 6 700 rpm: the 0.5 m blades' tips at 351 m/s,
  Mach 1.03. A helicopter governs the head and pulls by collective, 2.9 times
  the weight at the governor's 360 rad/s. The ornithopter's beat at the governor
  is 29 Hz (gear 2), 56 in full tilt; the wings were drawn at the rotor's angle,
  twice the HUD's beat.
- `quad.Sky.state` read every craft's height from the quad's rest on the skids,
  0.135 m: the ornithopter's and the aerobat's is 0.150, their hover 1.485 m and
  their burn's stop 85 mm; each sky carries the craft's own `rest`.
- A board's stage is leased by its host's writes, and a flight's pass lays its
  asks in the loops itself: no write a board heard. The lease ran out 5 s of the
  wall after the arming and the stage dropped at the next look, the rotor driven
  on: over 260 s the helicopter's board told its heat 0 A for 96 % of them, the
  ornithopter's 94 %, 113 and 127 C at the hottest where 156 and 146, their
  drivers held to 175. The ornithopter's look came as its throttle began, so
  each run went its own way by how fast the host was. The flight tells its boards
  its seconds and renews their leases a step (`drives.hosted`): the same to the
  bit at full pace and with 30 ms more a step, both cards flown whole.
- The HUD's rotor rows at 40 cells: `CONV 93%` was `CONV ...` behind `SOA`, the
  title `POWER OF ALL FOUR  last 30 s` cut at `last 3`.
- Governed: the head at 360 rad/s, 403 boosted in the figures, the pull planned
  on the head's speed (`PULL_MAX`, 3.6 g). Full tilt 10.2 m/s and 16.4 m, 2.9
  L/W, 1.8 g; the burn from 20.9 m on no collective, held at 0.13; the figures
  to the digit as before. The tail a 0.15 m rotor at 6e-5 N s^2 geared to the
  head (0.88): 0.73 of the tail's pitch in the piro-flip where the tail stood at
  the stop. The ornithopter's aft wings alike (0.94, k_yaw 3e-5): 0.91 in the
  slash.
- The ornithopter's beat through a 6:1 crank: 9.7 Hz at the governor, 11 boosted
  (the BionicOpter's 15-20 Hz at 175 g, by the sixth root of the mass 10). The
  lift of the ornithopter's pairs pulses 0.3 of the mean twice a beat in
  antiphase: a pitching moment of 0.4 N m at 19 Hz, 0.07 deg of rock, 10 deg/s
  in the hover - under a dot.
- Pulled against the axis - a burn's brake - a lean leant the frame the wrong
  way: the horizontal ask turned with the thrust's sign; the helicopter's burn
  leans 17-19 deg where 20, the lean no longer against the burn.
- The arrows are the force from the hub, inverted too, drawn over whatever
  covers them; `NEG_ARROW_INK` where a thrust pulls against the axis.
- The laps. Planned on `PULL` of the governed pull - the quad's share of the
  drive's whole - the helicopter lapped the quad's line in 39 s at 4.3 m/s; on
  the full pull (3.2 g) the helicopter struck gate 4, on 2.6 gate 7, on 2.0 g
  lapped in 18 s whole, on 1.5 in 23 (`COURSE_SPHERE`, the page 19.5 s at
  8.6 m/s, 13.2 at most); the ornithopter on 2.0 and 1.7 struck gate 7, on 1.5
  lapped in 24 s whole. The head idles up (the stunt boost) where the plan leans
  past half of gravity, as in the figures.
- Both lap the course and land on their instruments (`machine.aircraft.senses`).
  The ornithopter's dive turns the lean over the top - 1 m/s^2 asked up, the
  lean 80 deg each way -, the cyclic end to end in 30 ms: 1.37 a pass on the
  truth, 1.50 on the instruments; 1.32-1.64 in ten gusty seeds, 0.80-1.90 with
  the air and the ground at the floor, the check 2.0.
- Each two-drive craft flies a headroom sphere and race card derived per craft
  (`course.craft_sphere`, `course.craft_card`) on crossings whole and its own
  (`course.HELI_WAYS`, `course.ORNI_WAYS`: turn, tension, across, up - no
  craft's line moves another's). The ornithopter's bench headroom less peak
  weather drag and outer tracking reserve gives 2.90 g, under the 3.05 g its
  crossings hold on (`inflow_v0 = 12.21 m/s`). The helicopter's head leaves
  11.3 g and its crossings hold on 8 g (`HELI_WAYS_G`): two laps in 20.5 s on
  the law, 19.5 s on its two boards at 68 A, whole in 12 gusty and 12 turbulent
  airs (`tools/sim/craft_laps.py`); 9 g struck gate 14 in two turbulent airs of
  twelve, 10 g in every one. Two bounds laid for a weaker head held it to
  2.70 g: the smooth target's pole, rate and acceleration (now as quick as each
  rotor craft's own attitude loop, `kit.quick`: 1.85 the helicopter's, 1.22
  the ornithopter's, the aerobat's as laid), and the dive's thrust axis held
  19 degrees past level (`dive_tilt_share`, now 45: the helicopter came 2.4 m
  high into gate 7's 10 m dive in turbulent air). The ornithopter laps in 38 s
  on both, whole 24 of 24. Moving each crossing against the craft's miss of
  its gate's middle lost flights that were whole (6.5 g: 8 of 8 to none).
- The helicopter's card is a 3D machine's (`flights/helicopter.lisp`, the
  blocks `heli_3d_*` in `kinematics.lisp`): flips and rolls at three turns a
  second (2 280 deg/s at the most), the tic-toc at 2.5 Hz ended on its old
  phase (1 200 deg/s; ended mid swing the piro-flip after it lost 0.8 m), the
  funnel at 10 m/s round 3 m, the sweep at its own speed (21.6 m/s), figures on
  one deck at 1.5 m and the double turns at 3 m - under 0.9 m the law bounds
  the lean by the disc's rim over the floor, and the quad's figures at
  0.3-0.75 m were why the helicopter's looked slow. On its boards the card
  takes 42.0 s where 54.5, 84 A at the most, nothing struck.
- A stage's change, measured on the smooth target as laid (before `kit.quick`)
  on the stunt cards calm at 120 Hz and on gusty seeds 1-12 (the plan at
  50 Hz, the step at 500 Hz, as the page flies): the
  heading filter stepped its acceleration from 0 to its most in a tick and the
  torques took the step whole - the tail 0.28-0.39 at home, funnel and poise.
  Fed forward at each axis's own jerk (`solved.jerk`: the drive's moment slew
  over the inertia; 6 418, 3 080, 15 258 rad/s^3 the helicopter's pitch, yaw
  and roll, 3 959, 2 694, 4 468 the ornithopter's), the tail steps 0.22-0.25,
  a stage's own 0.05-0.06; the whole flight's peak angular acceleration as it
  was (138.6, 227.2 rad/s^2), four pirouette entries 0.6-2 % higher, inside
  two sigma of the seeds. Slewing the course gate's own rate at the heading
  loop's acceleration (`head_kp * head_rate_max = 7.2 rad/s^2`, `M_GRATE`) and
  easing the governor's yaw share removes the 0.22-0.24 `poise`, `ridge` and
  `home` tail steps at 120 Hz (`< 0.08` on the helicopter) while holding
  pirouette peak angular acceleration at 74.8 rad/s^2 (was 74.9) and cutting the
  ornithopter's from 84.7 to 57.2 rad/s^2. Easing oscillator stunt entries over
  the first quarter-cycle (`_osc_ang_np`), ramping `jerked` from zero after a
  stunt, and skipping the flip-exit reference turn (`M_RWAS_STUNT`) drop
  `ornithopter` `piro-dive -> wing-rock` 1.000 -> 0.264, `fold -> dive`
  1.075 -> 0.628, `double-flip -> catch` 1.015 -> 0.542, `double-roll -> catch`
  1.002 -> 0.502, `slash -> catch` 0.852 -> 0.262, and `helicopter`
  `piro-flip -> catch` 1.115 -> 1.032, `piro-flips -> catch` 1.009 -> 0.889
  (zero strikes; `tic-toc`, `side-toc`, `wing-rock` tilts preserved).
  Aligning inverted roll-axis oscillators (`rot_y(yaw + pi) * rot_z`) and
  pacing `piro` with `paced(through)` remove `smack -> side-toc` (0.973),
  `piro-flip -> catch` (1.032) and `tic-toc -> piro-flip` (0.774), and cut
  `smack -> scoop` 0.932 -> 0.592 and `scoop -> chaos` 0.744 -> 0.516.
- Continuum, Dryden scales and instruments: all 22 aircraft law modules carry
  zero threshold branches, and every stage change on the helicopter and the
  ornithopter keeps control step and angular acceleration within the adjacent
  stages' own maxima (`test_helicopter` 0 violations). With Dryden's spatial
  eddy scales (`weather.EDDY_M` = 15.0 m, `weather.EDDY_DISC_M` = 2.0 m,
  `weather.RISE_M` = 1.0 m) and `senses.eyes` wired into the live pages,
  `flights.stepped` and `decked.py`, all 20/20 five-air deck flights land
  with 0 strikes (lowest figure 0.193 / 0.228 m, stop 0.090 / 0.095 m, `catch`
  off 0.034 / 0.014 m) and both gusty 16-gate courses land cleanly (`max_dc`
  1.07 / 1.14, `mean_dc` 0.078 / 0.073).

## Drawn

Four meshes of lofts, surfaces, drums, tubes and boxes, each judged by PNG at
150 x 62 cells alone and at 80 x 30 on the craft's page: the aerobat an Extra
300's and the helicopter a T-REX 700's, measured off models
(`machine.aircraft.aerobat.form`, `machine.aircraft.helicopter.form`); the quad
a Hunter long-range quad's, measured off a model - two plates on flat arms, the
pack under them, the camera ahead, a GPS mast, an aerial; the ornithopter
designed, no model - a ribbed glass head, a segmented abdomen, veined dragonfly
wings, a V-tail, insect legs. Skin, plate and accent paints: carbon's halftone
leaves a cloud of dots, so the bodies are light and the fittings dark.

Each laid on what the sky flies and stands on. The T-REX at 0.831 a unit, the
tail hub at the boom's 0.85 m, the disc 1 cm over the sky's 0.22 m; the tail
rotor 0.11 m (0.15 at the 1.0 m rotor, the tip 7 mm over the ground); the skids
at the sky's feet 0.17 m out, the model's 0.086, the bows spread to the feet.
The Hunter at 0.0216 m a cm, the motors' 19.6 cm reach at the rotors'; the legs
on the sky's feet at 0.7 of the arms (the rails before stood 0.1 m out, 0.11 off
the feet); the two-bladed props on the planform at 16 in, the aerobat's on the
same. The 63100 stacks coaxial: under each motor, the helicopter's main under
the mast, the tail's out from the boom's side.

The Extra at the 1.4 m span, off a model 21.9 units across: fuselage 1.27 m to
the spinner's tip, the stabiliser's quarter chord 0.671 m behind the centre of
gravity at 27 % of the mean chord, the drawn wing 0.346 m^2, the tail wheel
0.81 m. The aerobat's surfaces on hinge lines: the ailerons 28 % of the chord
from 0.10 to 0.64 m out, the hinge swept 5 deg with the trailing edge; the
elevator's halves behind 0.71 m; the rudder full height behind the fuselage's
end. Both the flight model's wing area and tail arm (`machine.aircraft.compile`,
`polars.aerobat_geometry`) and the model's contacts come from `aerobat_form` -
the wheels at 0.093 and -0.819 m, 0.147 out; the fuselage four boxes along the
sections, one box at the belly's depth to the tail having struck the runway
rolling at 5.6 s. The low hover's floor 0.55 -> 0.74 m: at 0.55 the rudder's
foot went 13 cm into the runway, at 0.74 the foot holds 5.8 cm over the runway.
The main legs 6.7 cm longer than the model's, the sky standing the aerobat
12 deg nose-up on them. The lettering read mirrored from above until the columns
ran tip-in on +x.

## Aerobat

The aerobat's own page: [aerobat](aerobat.md).

## Motors

Shaft power is `k_drag w^3` at the governed top (`GOV_RAD_S * STUNT_BOOST`),
the quad's at hover (211 rad/s a rotor, 4.9 N). Cans drawn to that load,
diameter x length; the Coaxial 63100 board (68 mm) behind each stator, on
the helicopter's frame faces (the frames 64 mm apart, the board too wide).

| Craft | W | Can mm | Board |
| --- | --- | --- | --- |
| quad, a rotor | 39 | 42 x 27 | under the can on the arm |
| helicopter, main | 271 | 42 x 48 | frame's left face |
| helicopter, tail | - | 28 x 20 | frame's right face |
| ornithopter, a pair | 304 | 42 x 40 | behind the can in the thorax |
| aerobat, each | 292 | 42 x 40 | behind the can in the cowl |

Layers (S on a page): shell, frame (the quad's two plates, the heli's
frames and tray, the orni's spine, the aerobat's longerons, firewall, spar
and ribs), pack (a 6S brick, 140 x 45 x 40 mm, or the heli's tray lit),
bare (shafts, mast, swashplate, cranks, spars, every blade and surface).

- Drawn to their pictures: the ornithopter's pod dusky (58, 54, 48) with one
  canopy ahead and wings 16 mm in chord; the quad a slate hump (86, 92, 100) on
  round arms, the two skid rails 100 mm out at SKID_M; the Extra the quad's
  skin, the cowl, fin, rudder and spats amber, black lettering on top; the
  Goblin's canopy a loft over the front frame, lime above the floor, the blades
  lime past 0.8 of their reach.

## A 700 class helicopter on this inverter

The one drawn since: [the 700 class helicopter](heli700.md).

Tried apart from the tree, by such a machine's manual: rotors of 1.558 and
0.284 m, 5.2 kg all told, the head at 2 035 rpm, a 4530 motor of 525 KV
(12N10P, 12 mohm across two leads, its inductance taken off its flux) at 10.1
to 1, the card the small helicopter's own.

- 65 A at half pitch, WEP's 90 A at six tenths, 144 A asked at the whole of
  the pitch; such a machine is flown on 160 to 200 A. The pull at WEP is 6 g.
- 130 s of the card: over 60 A 7.9 % of the time, 1.6 s at the longest, at 90 A
  1.7 %, 2.7 kW off the pack at the most, the head from 1 816 down to 1 677 rpm
  there. Four flights of four fell in the figures after the sweep: the card
  asks what the drive has not.
- On the crafts' 63100 at 3.2 to 1: over 60 A 20 % of the time, 86 A at the
  most, four flights of four fell in the sweep.

## Rotor inertia, blade-pitch inflow, and overshoot control

- Reflected rotor inertia and pitch-aware inflow (`machine.aircraft.pull`,
  `polars`, `aeroblocks`, `helicopter`, `ornithopter`, `aerobat`,
  `terminal.views.*.flight`): every craft now turns the craft's own reflected
  rotor inertia on both pages (`arm(..., slot=...)`) and MuJoCo suites
  (`ornithopter.ROTOR.j < pull.ROTOR.j < helicopter.TAIL_ROTOR.j <
  aerobat.ROTOR.j < helicopter.ROTOR.j`, with helicopter main > 3.5x quad and
  ornithopter < 0.6x quad), integrating real rotor spool dynamics instead of
  instantaneous speed steps, and scales disc inflow by each craft's own blade
  pitch and collective rather than the quad's 14 in prop (`test_quad_pull`,
  `test_compiled` 37/37).
- Turn-exit, brake and reversal overshoot without slowing (`aero/src/aero.c`,
  `aerokin.py`, `so3_step.py`, `helicopter/{law,step}.py`,
  `ornithopter/{law,step}.py`, `design.py`): adding a branchless
  predictor-corrector spin ESO in `aero/src/aero.c` plus free-velocity
  (`home = 0`) feasible slew, spot anti-windup, damping boost, ground-track
  heading alignment and angular acceleration feedforward (`a_ff`, gated by
  `(1 - home)` so `home = 1` course racing stays untouched) reduces turn-exit
  bank overshoot (8 m/s, 80 deg/s -> 0) from 14.34 / 11.42 / 9.39 deg to
  0.77 / 1.51 / 0.00 deg (quad / helicopter / ornithopter), 10 m/s -> 0 brake
  snap-back from 3.53-3.63 m to 0.041-0.045 m (80-88x less), and +8 -> -8 m/s
  reversal velocity overshoot from 4.39-4.73 m/s to 0.00-0.03 m/s. Acceleration
  0 -> 8 m/s t90 holds or improves (0.57 / 0.583 / 0.583 s vs 0.57 / 0.592 /
  0.600 s), and race-course laps improve (quad 14.16/14.14 s, helicopter
  46.04 s, ornithopter 45.72 s; `test_rotary_overshoot_and_speed`).
- CARE LQR robust outer/inner control and ornithopter beat ESO demodulation
  (`machine/solver/loops.py`, `machine/aircraft/{design,solved,compile,course,aerokin,so3_step}.py`,
  `helicopter/step.py`, `ornithopter/{observer,step}.py`, `aerobat/step.py`):
  `loops.lqr(q_pos, q_vel, r)` and `loops.lqr_zeta(vel_weight)` solve the
  double-integrator continuous-time algebraic Riccati equation analytically for
  both inner attitude damping (`ATT_LQR_VEL_W = 0.32`, $\zeta = 0.762 >
  1/\sqrt{2}$, 0.00 dB resonant peak) and outer hover/hold position tracking
  (`HORIZ_LQR_CASCADE_X = 1.85`, `HORIZ_LQR_VEL_W = 3.0`,
  `HORIZ_LQR_HOME_X = 1.25` -> `LQR_KP = 4.28`, `LQR_KD = 4.63`,
  `LQR_HOME_K = 2.59`). Speed-blended hold activation (`hold = home * (1 -
  path) * hold_share`, smooth $C^1$ square-root braking `home_brake_share =
  0.50` and `most * dt` slew) eliminates stage-transition whiplash while
  preserving zero-oscillation high-speed path following (`sweep`, `lap`,
  `orbit`); demodulating intra-stroke wing-beat pitch rate `w_rock` prior to
  the ornithopter's spin ESO removes beat leakage from `turn_hat`. Across the
  rotary benchmark, 4 m hover steps speed up 31-34 % (`t90`: 2.39 -> 1.57 s
  quad, 2.54 -> 1.75 s heli, 2.52 -> 1.74 s orni) with zero overshoot
  (`-0.002` to `-0.003 m`), gusty hover peak position error drops 32-50 %
  (`0.020 -> 0.010 m` quad, `0.023 -> 0.014 m` heli, `0.022 -> 0.015 m` orni),
  and gusty `sweep` tracks straight on rails (`< 1 deg` ripple on quad,
  `cyc = 0.00` on helicopter; `test_rotary_lqr_step_and_gust`,
  `test_metacompiler_solver` 32/32, `test_compiled` 3/3 bit-exact). The rotorcraft's
  hold since: critically damped at 1.5 of the cascade ([routines](routines.md)).
