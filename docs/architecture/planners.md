# Architecture: Planners

The loop in a synthesizer's terms, a term a thing: [synth](synth.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/law`,
`host/machine/moves`, `host/machine/texts`, `host/machine/world`). A row here
says what the module does not.

The latent loop, the robot's one way to move: a text compiled to rows, the
latent state stepped, the body's modes and their springs rendered into the
whole-body loop's ask ([solvers](solvers.md)), then the drives. Run by the
robot's law ([robotics](robotics.md)). Findings:
[orthokinematics](../findings/orthokinematics.md),
[leap](../findings/leap.md).

| Module | Is |
| --- | --- |
| law/posed | the turns, arms and knees into the loop's ask, `impedance.ask`'s last: the trunk's and the pelvis's pitch, list and turn each on a spring, a seat bearing the robot holding the list; the arms' swing, reach and elbows on the posture's spring; the knees bent with the height and folded under a sole asked up; the yaw momentum past the limit bled |
| law/upper | the robot's upper body's yield and the loop's ask in C: `support.couple` and `impedance.ask`, bit for bit; the lateral reference recoiled off a swinging shank struck past a quarter of the robot's weight |
| law/se2 | the robot's twist on the loop, a pass in C bit for bit (`twisted`, wbc_twist.c): the heading slewed to a heading told or turned at the twist's stance turn, aligned to the walk and kept within a slack of the pelvis's yaw, the frame turned with the heading; the walked twist eased from the measured velocity; the rhythm flipped to the sway's way and modulated (`rhythm`); the waist and the head turned to look along the way; the floor's height and pitch under the bearing soles' cells (`floored`); `se2_gaits` re-exported |
| law/se2_gaits | the robot's gaits by twist: the build's speeds and stopping distances, the gait a twist walks the robot by (`GAIT_BOXES`, `gait_for_twist`), a heard twist governed into the gait or the gym's entry said (`heard_twist`), the lead, brake, stand and rise horizons, the limp rest on the floor or the back (`limp`), the stunts' modes and phases, the walk's own stream a gait resumes on (`WALK_ON`) |
| moves/leap | on the whole-body stack: which soles stand, told from one pass - a bearing one, an unloaded one beside one that bears or with the robot at rest; one not standing is asked to a landing (reach); the standing jump's rows by the held Space's charge after the human's take (`standing_leap`), the leap in stride `ballistic.bound`'s (`stride_leap`) |
| moves/leap_queue | a hop queued on the robot's table (`stride_hop`): walking or running ahead on a flat floor, gathered as the swinging sole lands and leapt in stride; else braked, stood, hopped and the gait resumed; the load phase's rows stretched by the held Space's charge (`update_leap_charge`); both `leap`'s |
| moves/phases | what a phase of those moves is: what the robot senses, its parts, how a phase ends, what it asks and keeps, the names of the tables |
| moves/ballistic | walk to run, a brake, a jump and a leap: the jump's crouch and the leap in stride (`bound`, the push timed by `launch`: the hips leaving the floor at the knees' back-EMF bounds with the rotors) on the loop through `leap`; the rest not yet: a gait's Froude number and the text's duty map, a step's brake on a floor's friction and the steps to a walk, a flight's apex and span |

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
