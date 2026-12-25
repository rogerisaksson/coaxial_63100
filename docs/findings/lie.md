# The robot's lie on the floor

## Refused by the robot's legs

`motion.lisp`'s lie_floor and rise_floor were axial-compression phases
mislabelled floor_rest: said on the floor mattress the robot stood at pelvis
0.763 and the scenario's 'lay' read met. Deleted; both route through the suite's
patches (`maneuver.PLAYED`). At the floor mattress's 0.00 m top the patch asks
compression 4.10 where the robot's legs realize 3.4 - the robot froze
mid-descent at 0.505 m - so a seat asking the robot's pelvis under the legs'
floor is refused by name (`maneuver.text`): top + the ischia's 0.128 (`figure`'s
seat capsules) against `figure.pelvis_at` at the knee drive's 154.7 deg, 0.299
m; the bed's 0.44 plays (0.568), the floor mattress refuses (0.132) till the
deep landing (item 12). A stunt said with nothing among the robot's things looks
till a sighting is the stunt's own and refuses with none: unseen, the patch's
default 0.45 m seat played a descent onto nothing. The mattress scenario holds
the refusal; the bed scenario's miss (rolled 10.8 deg of LIST's 8.6) is the
baseline's own, bit for bit at a31b9186.

Laid supine, the fall window was the spasm: fallen, the loop kept driving
(`motion.drives`, `edge.drive`) and the rest law fought the ground - 1 658 deg/s
and 3 793 N into the mattress, 40 deg/s and 45 N with the drives off - the
thrash of every fall and tipped lie until the epoch relays the robot. Fallen the
robot's drives let go now (`worker.stepped`, `edge.off`, the bench's STO):
torque clamps zero within the flag's 0.1 s, the window's rest the laying
transient's own scale (934 deg/s, 1 219 N against the passive transient's 1 420,
2 936). The suite's wake patch at seat 0 compiled targets past the modes' own
range and the loop refused them (compression 6.62, sagittal -2.06): the robot
rises over its front since, a move of its joints ([floor_rise](floor_rise.md)).

## The rise's true dependency

Asked a deep crouch straight (a text at mode_axial_compression 4.0 on the flat
floor), the robot's ankle was driven to 215.8 deg of the -45..42 range by t 2 s
and the robot fell at 3.0: the compression mode's one pattern (hip -K/2, knee K,
ankle -K/2) binds at the ankle's -45 near knee 90 deg, and past the bind the
robot's feet fold. A setpoint stays within the drive's range now
(`motion.drives` clips `ref_q` into the manifest's, laid once in `sprung.laid`):
the same ask keeps every joint in range (ankle 40.2 of 42) and physics refuses
the depth - the robot overbalances at 4.7 s instead of breaking at the ankle -
and nothing out of range can reach the bench's boards; the robot's walk is
unmoved to the digit (0.70 m/s, 408 J/m, 2.52). The loop's realized floor is
pelvis ~0.51; the robot's legs' geometry allows 0.299 (knee 154.7) only with the
heels up - the kernel's :metatarsal-equinus-bilateral manifold, named in the
kernel's texts, not yet among the support buses (plantar, ischial,
trochanter-lateral, scapular-dorsal, occipital, palmar). Below that the robot's
joints are driven by a move, not by its modes: on its knees and hands, then
back onto its soles to a pelvis of 0.45 m, where its law, its legs' springs told
back, holds it and stands it up ([floor_rise](floor_rise.md)). The deep landing
from above still waits on the same dependency.

## The robot lies down on the spot

The robot lets itself down by a move since: [floor_entry](floor_entry.md). What
follows is the text it did it by before; the limp rest at its end is the same.

`lie_floor` is the robot's gym's own text again (motion.lisp): kneel
(compression 3.2), tip (pitch -2.0 past what statics can hold, the ZMP's polygon
let go and the support panned off the soles - at -0.9 the robot balanced a
reclined crouch at 0.422 and stood there), floor_rest limp. Three mechanisms
carried the lie: `se2.GROUNDED` (kneel, tip, floor_rest) holds the fall judge
off an intended lie - unexcused the robot was epoch-reset mid-tip -; the
grammar's per-phase `(maintain_zmp (polygon 0))` and `(contact_manifolds ..)`
let the text release the balance law; and `se2.LIMP` (floor_rest) zeroes the
drives' clamps over the bus (`motion.drives`) - resting on the text's own
springs the robot churned on the floor, 200-1 400 deg/s, pitch rolling full
circle; limp the robot lies at 0-1 deg/s, 88-107 N, pelvis 0.198, no reset, 60
s. Measured on the page ('lay on floor' in the prompt): down at T+12, quiet. The
robot's arms went as a propeller in the tip - the balance rows windmilled
against the backward fall, the shoulder sweeping 1 to 234.7 deg at 1 385 deg/s,
the hand slamming 1 359 N - where a human sets the hands behind beside the legs,
four points: the kneel and tip place and hold the hands (mode_arm_reach -1.4
then -3.9, `seated.braced`'s shoulder flexion at the trunk's pitch over the
unit's 0.35; arm stiffness 1200, the palmar manifold panned 0.6): the shoulder
stays -75..-27 deg at 207 deg/s and the palms take the landing, 1 065 N, resting
at 10. The pose is a heap - folded back over the robot's heels, pitch -122 - not
a tidy supine: the recline to flat (the bed's 'lay' bar, rolled within LIST) and
the rise are the rest; the robot's walk unmoved to the digit.

## The clamps frozen by the limp

The limp's branch-free form rebound the robot's clamps to their own product each
pass (`g['cmd']['limit'] = limit * (1 - limp)`): from the first pass on the
clamps never took the step's live ones (`motion.drives`'s kept limit), and a
rise from the low chair - sat 22.4 s, stood - sat at 25.5 and fell at 31.9;
found by the live gynoid suite, bisected to the commit. The cmd's limit a buffer
laid once, the live clamps multiplied into the buffer: sat 22.4, stood, the
floor lie as before (pelvis 0.200), the robot's walk to the digit.

## The lie on the bed

The closed chains' step and the lie on the lodge's bed: [lie_bed](lie_bed.md).
