# Architecture: Planners

The loop in a synthesizer's terms, a term a thing: [synth](synth.md).

The latent loop, the robot's one way to move: a text compiled to rows, the
latent state stepped, the body's modes and their springs rendered into the
whole-body loop's ask ([solvers](solvers.md)), then the drives. Run by the
robot's law ([robotics](robotics.md)). Findings:
[orthokinematics](../findings/orthokinematics.md),
[leap](../findings/leap.md).

| Module | Is |
| --- | --- |
| texts/ortho | orthokinematics: the robot's movement as text - `(stream_inject ..)`, `(defbehavior ..)`: latent targets, a stiffness and a damping a mode, rhythm, task constraints - compiled to rows of numbers (gynoid_mesomorph_medium.lisp, examples.lisp) |
| law/latent | the robot's latent state stepped with no branch: a row laid by a mask, the state a lerp, the rhythm one angle; each mode's reference and impedance out |
| law/modal | the robot's modes on the body, no branch: the soles' places from the centre of mass as sums and differences, the standing legs' compression, the turns; what is sensed and the loop's ask laid flat |
| law/statics | the statics of what is sensed standing: the frame, the mass each mode moves, the rest vector |
| law/impedance | the robot's modes' springs rendered, no branch: the centre of mass's acceleration with the ZMP in the soles (`poise`), a sole not standing sprung to the place the modes give the sole or to the stride's landing (`stride`), the turns, arms and knees last (`posed`) - the whole-body loop's ask |
| law/posed | the turns, arms and knees into the loop's ask, `impedance.ask`'s last: the trunk's and the pelvis's pitch, list and turn each on a spring, a seat bearing the robot holding the list; the arms' swing, reach and elbows on the posture's spring; the knees bent with the height and folded under a sole asked up; the yaw momentum past the limit bled |
| law/composer | the law's pass composed of the parts at work: a part's activity picks run or rest, no switch |
| law/upright | `motion.control`'s weighing between the law's parts, in C bit for bit (wbc_upright.c): the robot sat upright on the seat as far as the ischia are told and the pelvis bears, the arms' hold, the neck's, the base's and the hop's weights, whether the pelvis bears |
| law/poise | the robot's ZMP into the spanned support polygon, the capture point kept in the polygon; which soles stand, with no branch |
| law/stride | the robot's stride from the drive's phase: when a limb swings, how far it is, the clearance |
| law/landings | where each striding sole lands - the capture point, its own side of it, as far out as the other was held -, its swing held off the one that stands |
| law/rocker | how a sole rolls, no branch: the rock's pitch, a knee's fold before the swing, a standing heel's rise |
| law/treads | a floor told the robot: where each swing lands on the treads, the height under a place and between two |
| law/vault | the robot's hip over a standing leg: the arc about the ankle, or held where the heel rises for |
| law/surety | the surety field, how sure the robot is of the stance: wbc_surety.c's python on the law's arrays |
| law/support | sparse upper-body admittance coupling between driven joint innovations and modal references, with no branch |
| law/upper | the robot's upper body's yield and the loop's ask in C: `support.couple` and `impedance.ask`, bit for bit; the lateral reference recoiled off a swinging shank struck past a quarter of the robot's weight |
| law/brace | the brace on the solve: the tuck the robot contracts into on a topple, the cervical joints held |
| law/melt | the robot's leg springs melted by the share of the weight told off soles told nothing or but to rest |
| law/release | each joint's clamp's share of the robot's drives, as what bears the robot needs the joint: a joint nothing bearing the robot needs at the suite's passive cone (RELEASED, -32 dB), a let-go leg's whole, a hung leg's knee and ankle muted as a passenger's while the seat alone holds the robot's centre of mass (`passengers`); compiled into `motion` |
| law/se2 | the robot's twist on the loop, a pass in C bit for bit (`twisted`, wbc_twist.c): the heading slewed to a heading told or turned at the twist's stance turn, aligned to the walk and kept within a slack of the pelvis's yaw, the frame turned with the heading; the walked twist eased from the measured velocity; the rhythm flipped to the sway's way and modulated (`rhythm`); the waist and the head turned to look along the way; the floor's height and pitch under the bearing soles' cells (`floored`); `se2_gaits` re-exported |
| law/se2_gaits | the robot's gaits by twist: the build's speeds and stopping distances, the gait a twist walks the robot by (`GAIT_BOXES`, `gait_for_twist`), a heard twist governed into the gait or the gym's entry said (`heard_twist`), the lead, brake, stand and rise horizons, the limp rest on the floor or the back (`limp`), the stunts' modes and phases, the walk's own stream a gait resumes on (`WALK_ON`) |
| law/rhythm | the rhythm under a twist told: the gait's drive, turn and arms, and the rhythm's rate |
| moves/leap | on the whole-body stack: which soles stand, told from one pass - a bearing one, an unloaded one beside one that bears or with the robot at rest; one not standing is asked to a landing (reach); the standing jump's rows by the held Space's charge after the human's take (`standing_leap`), the leap in stride `ballistic.bound`'s (`stride_leap`) |
| moves/leap_queue | a hop queued on the robot's table (`stride_hop`): walking or running ahead on a flat floor, gathered as the swinging sole lands and leapt in stride; else braked, stood, hopped and the gait resumed; the load phase's rows stretched by the held Space's charge (`update_leap_charge`); both `leap`'s |
| moves/emancipation | the legs released on purpose from what bears the robot: the gate, the cascade, the leg held till free |
| moves/cascade | the robot's legs' release in arrays alone: `emancipation`'s arithmetic, each compiled by `motion.laid` |
| moves/anatomy | the anatomy of the robot's moves: each joint driven as the phase says, the trunk held by the hips |
| moves/phases | what a phase of those moves is: what the robot senses, its parts, how a phase ends, what it asks and keeps, the names of the tables |
| moves/sensed | moves whose phases end by what the robot senses, each a table of the suite's lisp (`defmove`): over, the robot goes on with the first phase after that takes it as it is, else the nearest before (`onward`) |
| moves/fours | on all fours, no branch, not yet on the loop: the kernel's torus clock (limb phases pulled to their lags), a morph's lags on the torus's shortest arc, the fifth limb antiphase to the limbs' swing, the virtual truss (a wrench met, each edge squeezed as told), a limb bent to a length |
| moves/crawl | off the robot's feet, no branch, not yet on the loop: a floor twist's coronal index and the turnout asked, a sled's share of the robot's weight over the axial phase, the anchors' friction use and share of the vault; a dead leg's drives in High-Z partitioned out, the far hip a roll onto one buttock lifts, the arm's boost on the dead leg's side |
| moves/scoot | the scoot on the floor as the robot's twist tells: a crab on the seat, heels in turn, then a stroke |
| moves/clocked | the kernel's scoot segment on the robot's loop: the descent to the floor and the seat, legs out ahead |
| moves/ballistic | walk to run, a brake, a jump and a leap: the jump's crouch and the leap in stride (`bound`, the push timed by `launch`: the hips leaving the floor at the knees' back-EMF bounds with the rotors) on the loop through `leap`; the rest not yet: a gait's Froude number and the text's duty map, a step's brake on a floor's friction and the steps to a walk, a flight's apex and span |
| moves/bedside | at a seat's or a bed's edge, no branch, not yet on the loop: the skin's reach behind the robot within a band of heights, a slide's speed under the rim's barrier, a hung limb's swing, the robot's drift rolling on a floor and the shrimp's counter-scoot; the thighs' share crossing a seat's edge, an edge's capstan drag, a stool's centre of pressure on the floor |
| world/substrate | on soft ground, no branch, not yet on the loop: a contact's work loop and regime, the damping ratio returning an energy, a mass's compression stroke, flat capsules' area, a power law's stiffness, a bed's phase and tick |
| world/groundwork | on the floor, no branch, not yet on the loop: the robot's centre over the floor beneath (the skin's support along the robot's up), where the robot rests round a turn, the roll's circumferential ring and the girdles' lag, a substrate's sinkage and the text's torque out of the trough |

- The texts: `gynoid_mesomorph_medium.lisp` (and the builds' `_bought`,
  `_coax`, `_packs`, `_performance`, `_r80`, `_s95`, `_s105`),
  `gait_base.lisp`, `postures_base.lisp`, `motion.lisp`, `situations.lisp`,
  `examples.lisp`.
- `host/tools/sim/`: ortho (the robot's latent loop as run on the page,
  traced; `--walk --look` the walk's look); hop (a hop on the whole-body
  stack, `--core` on the loop in C: thrown, landed, the soles released by
  `leap`).

## Suites

| Suite | Holds |
| --- | --- |
| `test_ortho_texts.py` | a text compiled to rows, what is no text refused, the law's code branchless; the gym's entries' cache following the compiler's files |
| `test_ortho.py` | the state blended and turned; crouched, shifted, bowed, on one sole, hopped; the walk on the robot's own payloads, held to the band and the form (`normal.BAND`, `looks.FORM`); the first texts as given; the gym's worker, keys |
| `test_fours.py` | the kernel's multimodal texts read whole; each symmetry locked from 64 random starts and bearing as the symmetry pairs the robot's limbs; the trot-to-crawl morph, two limbs bearing; the fifth limb through the limbs' swing; the toes-and-fists stance levelled on the robot's figure; the truss meeting the weight, squeezing nothing |
| `test_groundwork.py` | the kernel's groundwork texts read whole, every manifold they name a patch; the ring's quarters, the girdles' twist within the robot's waist; a roll onto the side on a hard floor, arms at the sides, slotted, levered; the trough's law at the thresholds; the six ground origins laid on the robot's figure, the tall kneel along the axial column |
| `test_crawl.py` | the kernel's terrestrial texts read whole, the overlay bridged; the coronal index and the robot's knee's and elbow's stroke sideways; a sled's anchors on the patches' frictions; the four origins laid on the robot's figure; the supine ratchet on the drives; the degraded scoot's and low crawl's texts and origins; a dead leg in High-Z over the sleds |
| `test_bedside.py` | the kernel's bedside texts read whole, every frame they touch one of the robot's patches' but the calves'; what meets the chairs, the lodge bed and a stool behind the robot; a stool's rim halt, the lean, the hung shank, the perch; the pendulum on the bed's length and width; the roll's drift, the escape and the stroke |
| `test_ballistic.py` | the kernel's ballistic texts read whole, the brisk walk's leap held on the robot's world; the regimes on the leg, the run's stance on the knee; the jumps, platform and leap from the drives; the brake's steps on a floor's friction and energy on the robot's DC link |
| `test_vault.py` | the kernel's overheight texts read whole, every landmark a segment of the robot's own; the dip hung from the fists, the lift, travel and torques; the edge's unweighting and drag, the stool's cone at the robot's hips, the reach along a seat; the way down |
| `test_substrate.py` | the kernel's deformable texts read whole; the work loop against a linear contact's energy return, the regimes as damping ratios; the robot's patches' areas and pressures against the texts' ceilings; a power law's stiffness and the tamp's gate; a bed under the robot still centre, the kip on the drives |
| `test_postures.py` | the seat's chain the robot's landing's; the legs blended over what bears the robot, the soles' the crouch bit for bit, a let-go hip hung; the kernel's posture atlas read; sat on the chair, the ask the legs' |
| `test_leap.py` | which soles stand, from one pass alone; a landing within reach; the loop in C against the python stack, no sole standing; the leaps scaled by the held Space's charge; the standing jump on both soles; a hop on both, three in a row on the loop; a leap in stride walked on; the page's held Space, and Shift+W's run, leap and stop |
| `test_chair_seated.py` | sat deep on a chair through a 5 s hold, then risen: the hands on the thighs, the soles bearing no more than the shanks', feet's and toes' own weight (passengers); the judge refusing every shortcut; the lodge's loose chair sat on without tipping |
