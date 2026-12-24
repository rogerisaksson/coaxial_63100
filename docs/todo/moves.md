# The 32 base moves

A palette of 32 moves (`0x00`-`0x1F`), each a task frame, a selection, an
impedance, a feed-forward wrench and a guard, composed in sequence. Here the
palette is a catalogue of what the robot is to do, read against what the robot
does: the robot's one law (`latent` -> `impedance.ask` -> `wrench.step`)
realizes every move the texts say (`defbehavior`, the suite's
`defpatch`/`defmaneuver`, the kernel's `defprimitive`/`defmodifier`); a guard is
a phase's wait on the robot's support (`impedance.PROP_ON`) or a funnel's inlet
window in manifold shares (`define-postural-funnel-topology`), not a boolean
with a fallback slot; a move's numbers are the robot's dimensions or a text's as
given. No second law, no move table in C: the step runs on the host, the boards
are drives (the WBC device benchmarks the step on a model's stand).

| ID | Move | The robot's own | Left |
| --- | --- | --- | --- |
| 0x00 | idle, gravity alone | the robot's rest; the bed's sleep `gate-inverter-high-z` (0 W) | a text with every mode's stiffness 0 floats the robot where held |
| 0x01 | freeze, damped | `latch-current-encoders`, `cascade-actuator-gates`; the STO chain is the stop | - |
| 0x02 | yield to a push | the robot's shield (`schema`, the pairs' ECBF), the jamb's yield; `specialize-with-tactile-surprise-reflex` | the room's boxes in the robot's shield (protocol 5) |
| 0x03 | hang along gravity | the robot's arms held hanging (`maneuver._armed`, `W_STILL`); `specialize-with-deep-squat-suspension` | a load carried: `splice-carried-payload-envelope` on the loop |
| 0x04 | ballistic reach | `mode_arm_reach`, both arms a scalar; the texts' shapes (`ortho.SHAPES`) | a hand's task frame in the robot's step (item 1) |
| 0x05 | guarded approach | `on-contact-threshold` at `PROP_ON`, the descent's soft landing | a hand's, on item 1 |
| 0x06 | tactile edge probe | `specialize-with-tactile-arm-sweep` (text); the robot's skin's touches (`edge.TOUCH`, `touch`) | on the loop, on item 1 |
| 0x07 | soft land, settle | the handover's press (5.7 mm), `substrate-*`, the settle | a carried object's (`splice-manipulated-object-adjoint`), on item 1 |
| 0x08 | retract clear | `specialize-with-nullspace-limb-retraction` (the capsules' pairs, live) | a hand's retreat along the contact's normal, on item 1 |
| 0x09 | compliant slide | the Coulomb slide: `ask['slide']`, `(slide v)`, `somatic` (seats) | the slide's driver (protocol 4); a hand's on item 1 |
| 0x0A | constrained arc | - (the lodge's door is ajar, Test 1; the door's quadric in the robot's registry) | item 2 |
| 0x0B | prismatic glide | - | item 2 (no drawer in the lodge) |
| 0x0C | pivot, lever, pry | - | item 2 (the door has no handle) |
| 0x0D | rolling cylinder | - | item 2 |
| 0x0E | bimanual hold | `allocate-grasp-matrix-wrench` (8 N squeeze, 95 N crush), `splice-carried-payload-envelope` (texts) | on the loop: two hand frames and the internal squeeze, on item 1 |
| 0x0F-0x15 | spiral mate, wiggle insert, thread start, ratchet, snap, saw, strike | - (`couple-non-prehensile-shove` the nearest, a forearm's) | item 4 |
| 0x16 | power cage grip | the robot's grippers (`figure`: a wrist and a gripper a side, 1 DoF) | item 3 |
| 0x17 | slip guard pinch | `engage-incipient-slip-reflex` (text: palmar shear piezos, 80-250 Hz) | item 4: no tactile sense on the board |
| 0x18 | scoop and cradle | `specialize-with-encumbered-payload-clearance`, `modulator-inertial-payload` (texts) | on the loop, on items 1 and 3 |
| 0x19 | gravity pivot regrasp | - | on item 3 |
| 0x1A | quiet stance | `stance_hold`, the robot's knee 6 deg, the capture point's barrier (`barrier`, `enforce-dcm-barrier-zcbf`) | - |
| 0x1B | pendulum gait | the robot's walk: the rows' rhythm, `xform-balance-biped-zmp`, `topology-pendular-walk` | - |
| 0x1C | capture step | `parry_shove`, xi = c + v / omega, `specialize-with-reactive-capture-step`, the stride hop's parry | - |
| 0x1D | brace and anchor | `borne.read` takes any pushed segment as a contact; `specialize-with-unilateral-wall-brace`, `-assistive-egress-bracing` (680 mm, 0.25), `recruit-brace-support` (texts) | a hand placed to brace, on item 1; Test 4's rise on a carpal heel |
| 0x1E | counterweight squat | `crouch`, `lie_floor`'s kneel; `specialize-with-deep-squat-suspension` (text) | a lift from the floor, on items 1 and 3 |
| 0x1F | saddle dock, charge | - (nearest: the bed's sleep at 0 W) | hardware out of the texts: 150 A through seat plates against a 63 V, 100 A board |

1. **A hand's task frame in the robot's step**: `wrench.step` and wbc_step.c lay
   a fist's point rows where `ask['hands']` names the hand, {side: (the point,
   the point's velocity, the point's acceleration)} (`wbc.sense`'s `hands` at
   `figure.FIST_AT`, `W_HAND`, the task's gains), bit for bit; an asked arm's
   posture rows keep their damping, not their spring (`wrench._reaching`); on
   the stand the fist meets a still point on the shoulder's arc to 13.3 mm in
   1.5 s (test_wbc), the arm near straight. The walk with a fist asked 0.15 m
   ahead of rest in the pelvis's frame, the point's velocity asked, walks as
   without the hand (0.641 m/s both) and keeps the fist 19.8 mm off on average
   from 4 s on (test_wbc); asked a still point the fist trailed 158 mm and the
   walk slowed to 0.635. The pelvis point's acceleration, taken from the last
   answer's, did not help (26.6 mm). Left: nothing on the loop says a hand (no
   ask word in `machine.law`); an arm is a shoulder's and an elbow's pitch
   alone; the closed chains' step (`chain.tasks`) lays no hand; the kernel's
   grasp, shove, sweep and brace on the frame. DOD: a hand said to a point of
   the room gets there within the robot's reach, balance held and walk as
   solved; the forearm's `couple-non-prehensile-shove` on the frame (Test 2's
   chair).
2. **The door's arc, a drawer's glide, a handle's lever**: on item 1, the
   hinge or axis from the thing's quadric in the robot's registry, the arm's
   radial stiffness 0 about the axis, force along the tangent alone; a handle
   and a drawer in the lodge. DOD: the lodge's door swung from shut to 85 deg by
   the robot's hand, 0 N m to the ankles.
3. **A grip said**: the robot's grippers as a mode of the text, closing to the
   drive's peak current (`bemf.PEAK`), holding; a thing to grip in the lodge.
   DOD: a handle lifted and set down (0x07) without slip told by the handle's
   motion.
4. **Tools and slip**: 0x0F-0x15 want a tool frame at the robot's hand (on
   item 1), 0x17 a force or tactile sense at the wrist the board has not (the
   board's AFE: phases, the DC link, an NTC; IMU and A1335 on the buses). DOD:
   the robot's wrist or palm sensed on the board's buses into the loop, and
   `engage-incipient-slip-reflex` (0x17) on the sense catching a held thing's
   slip; a tool frame at the robot's hand on item 1.
5. **On all fours** (asked; the kernel's `multimodal_*.lisp`,
   `machine.moves.fours`): the robot's loop plays none of the texts. Left:
   item 1 for a fore limb to swing; a limb's share from the robot's clock
   (`MANIFOLDED` is a manifold's, `LET_GO` a leg's); the descent onto the hands
   (the floor scoot's); the centre back where the legs bear the text's 0.68 of
   the weight. DOD: the robot laid on toes and fists holds 10 s, the arms 0.32
   of the weight or less; then crawls 1 m in the lateral sequence, never fewer
   than three bearing.
6. **On the floor** (asked; the kernel's `floor_*.lisp`,
   `ground_rolling_and_transitions.lisp`, `machine.world.groundwork`): the
   robot's loop plays none of the texts. Left: the robot's shins, front and
   forearms as what bears the weight (`ortho.MANIFOLDS` has plantar, ischial,
   trochanter, dorsal, palmar); the kernel's origins on the robot's body - the
   tall kneel, the prone's arms in the sagittal plane, the tripod's fists level
   with the buttocks; the roll's push-off heel planted; a way from the knees to
   the buttocks within the hip's turn. DOD: `compile-complete-groundwork-soa`
   played on the robot's loop - knees, hands and knees, buttocks, back, rolled
   180 deg onto the front and 360 deg on, up to standing - with no fall, each
   1.5 s dwell held; the roll on the lodge bed too.
7. **On soft ground** (asked; the kernel's `deformable_*.lisp`,
   `machine.world.substrate`): the robot's loop plays none of the texts. Left:
   item 6 first; a mattress, deep snow and a trampoline as floors of the robot's
   world; a contact's surface speed for the work loop, the contact's anchor
   sinking in the robot's estimator; the identifier telling plastic from damped
   by what stays sunk, not by energy; the fists on all fours within snow's
   ceiling. DOD: `compile-deformable-groundwork-suite-soa` played on the robot's
   loop on the three floors, no fall, the estimator's height within 1 cm of the
   centre's through every sinking.
8. **Off the feet** (asked; the kernel's `terrestrial_*.lisp` and
   `substrate_overlay.lisp`, `machine.moves.crawl`): the robot's loop plays none
   of the texts. Left: items 5 and 6 first; the robot's anchors carrying the
   share of the weight a sled's drag needs (`crawl.sled`); the supine bridge's
   origin on the hands and feet. DOD: the four segments of
   `compile-terrestrial-multimodal-suite-soa` played on the robot's loop, 1 m
   each - the crab on the back and belly down, sideways; the scoot; on the back
   up and down a 175 mm step - with no fall and the shoulders under the held
   torque on the step. And from its back: a walk told where the robot lies on the
   floor begins its scoot and gets nowhere, 0.03 to 0.80 m in the first 2 s and
   still from there, 25 of 25 starts: the scoot sits from a stand alone.
9. **At a seat's or a bed's edge** (asked; the kernel's `bedside_*.lisp`,
   `machine.moves.bedside`): the robot's loop plays none of the texts. Left:
   patches in the robot's registry, felt by the observer, for the calves (the
   chairs' and the lodge bed's edges), the shoulders (the escape) and the skull
   (the pillow); the robot's escape planted once a quarter turn, as in the text.
   DOD: `compile-complete-stool-and-bed-lifecycle-soa` played on the robot's
   loop in the lodge - the stool sat and left, the bed lain along from the side,
   rolled onto a side, front and back within the bed's margins, risen to
   standing - with no fall, each dwell held.
10. **Onto and off a stool over the hips** (asked; the kernel's
    `overheight_*.lisp`, `machine.moves.bedside`): the robot's loop plays none
    of the texts. Left: a stool at the robot's hips in the lodge (the lodge's
    stool stands at popliteal height); the robot's hands bearing as the texts'
    flat palms, where the fists, a point each, hang the robot leaning back; the
    robot's arms past the held torque within the peak. DOD:
    `compile-overheight-vault-and-dip-soa` played on the robot's loop on a stool
    at the hips - vaulted on, 4 s seated, dipped off onto the forefeet - with no
    fall and the stool upright.
11. **Walk to run, a brake, a jump and a leap** (asked; the kernel's
    `ballistic_*.lisp`, `machine.moves.ballistic`): of the texts the robot's
    loop runs only the leap in stride (`ballistic.bound`) and the standing
    jump's crouch (`ballistic.crouch`). Left: the split-leap posture the atlas's
    header names; the robot's launch with the hips and ankles beside the knees
    (`ballistic.launch`). DOD: `compile-ballistic-velocity-lifecycle-soa` played
    on the robot's loop on a flat floor - walk, brisk walk, double-time, the
    leap, the run, the brake to a walk, the standing jump - with no fall.
