# Architecture: Process

The robot's processes, identification and analyzers, out of
[robotics](robotics.md).

| Module | Is |
| --- | --- |
| process/sprung | the latent loop run: the robot's world read and told through the edge, the law's pass between; the process, paced to the clock: the one thing that moves the robot |
| process/gym | a gym's entries: each stream and move of a gym's text compiled to the move's wire, said by name (`entries`); the robot's own with the suite's stunts and the clocked gaits |
| process/worker | the robot's outer loop and session: discrete commands mapped to continuous setpoints, each logged with the epoch and pass, falls recovered; the page's states |
| process/worker_heard | the worker's commands decoded (`heard`): a say, an entry, a walk, a twist (a key's, an errand's), a charge, a heading, a push, a grip, a floor; a floor's profile told into the robot's map (`told_floor`), a point to come to rest over (`told_rest`) |
| process/gaits | the robot's gaits as said: a gait entry heard, laid as rows on the table from where the robot is |
| process/gait_rows | a gait's rows laid on the robot's table: begun from rest or a stand (`start_mode`), or after a brake out of another gait (`brake_and_switch`, `retarget_brake`) |
| process/governed | the robot's twist governed toward the twist asked, slewed within the clothoid and braking envelope a pass (`govern_twist`), the gait the twist asks heard (`gaits`), a turn's a step at least (`gait_for`) |
| process/joints | the robot's joints driven as said: a program of poses on the drives' own servos, the law's torques aside |
| process/beats | a joint program's beats as the pose they ask, whole at any moment or as a score played pass by pass |
| process/bank | the robot's moves laid warm once a session and kept across resets (`laid`, `reset`): joint moves, C tables, bound drives, decoded gait tables; a move begun with C0 pose continuity (`activate`), the law handed back over HANDOVER_S with no jerk (`release`, `blend_exit`) |
| process/sensed | the law's sense of the robot at the lay (`wbc.sense`), by the sensors and the estimate |
| process/page | the robot's state as heard by the page: the stage, modes, horizon and things; the tilt from the world |
| process/rcu | the robot's loop and a tuner apart with no lock: rings of the passes, a double bank of tables in 64-byte lines (SoA), a seqlock and a took word between the loop and the tuner; the loop's side C (wbc_rcu.h), the block locked in memory |
| process/tap | the side of a tuner in the robot's loop: the raw passes copied (the contacts in C, `wbc_pass_tapped`), cooked and measured on the tuner's core, a table laid at the barrier (lateral crossing, both soles locked, the last blend done) blended minimum-jerk |
| process/worn | the windows of the robot's wear beside the loop: each read and filtered, the load laid LAND passes on |
| process/watch | the robot's telemetry reduced: analyzers firing sparse events on the body's own triggers |
| process/introspect | the latent, impedance and wrench layers of the robot's loop live, for a debugger or the local model to attach to; the analyzers' events, gates, and hotswap and checkpoint commands served beside the snapshots |
| process/fields | a module's vectors' fields by the code's own slices and ints (`layout`), and the names a field's entries go by (`counted`) |
| process/introspect_client | the TCP client of `introspect.attach`: snapshots (`read`), the analyzers' events (`events`), a gate's notices (`gated`), and the reader `python -m machine.process.introspect --attach PORT` runs (`main`) |
| process/kinematics | the robot's measured modes, way-frame kinematics and drive commands named for introspection |
| process/checkpoint | a session captured and restored bit for bit (`capture`, `restore`): MuJoCo's data, the law's and the worker's state restored in place, the C delegates still bound; a session run on till a predicate holds (`advance_until`) |
| process/checkpoint_world | the checkpoint's copies: values cloned, dicts and a `World`'s MuJoCo data restored in place (`copy_val`, `restore_inplace_dict`, `capture_world`, `restore_world`) |
| process/hotswap | hot-swap and checkpoints on a live session: a core or an engram compiled, dry-run checked and swapped or unloaded (`swap`, `unload`); states saved and reloaded at a pose (`save_state`, `reload_state`); candidates run from one state across the cores (`iterate`); the commands the page's TCP port hears (`apply_hotswap`, `apply_checkpoint`), sent by `remote` |
| process/set_down | the robot set down elsewhere in the robot's world or in another pose (`place_robot`): MuJoCo's rows laid, the estimate, the filter, the drives' targets and the law's heading told with them |
| process/hotswap_cores | a model-written unit compiled and dry-run checked before a swap (`compile_unit`, `compile_batch`): a C11 core built as a shared library, a Python hook, a Lisp engram; outputs held to the stock's shapes, no new NaN or Inf |
| process/c_core | a C11 microkernel called as the Python function the kernel stands for (`CompiledCCore`): the arguments' buffers, values and lengths by their descriptors, what it returns or writes |
| process/engrams | hot-swappable motor engrams: a sensed move's C tables (`tools.cores.sensed`), a latent wire (`ortho.ROW`) or a beat-paced program compiled (`compile_engram`), swapped into a running session with C0 pose continuity (`swap`) and unloaded back to stock (`unload`); the catalog's suites and a stunt's bundle (`suites`, `stunt_bundle`) |
| process/engram_handover | a live slot handed over from one engram to another (`handed`): pose, drives' state and phase as they stood, the jumps told |
| process/engram_catalog | the engrams modeled on the mocap takes (`CATALOG`: an `Engram` a slot, a kind - sensed or wire -, a task and a take each), the candidates by task and slot (`SUITES`), a stunt's default bundle (`STUNT_BUNDLES`) |
| process/apart | a world stepped in a process apart, paced to the wall and kept to what the page has shown |
| process/aside | a process beside the robot's loop: a module of the tree served alone, asks pickled down stdin |
| process/placed | the robot's processes placed by the host's own topology: a core apart, the loop's on a cache apart |
| process/win_cores | Windows' word on the host's processors (GetLogicalProcessorInformationEx): each physical core's and each last-level cache's as masks, for `placed` |
| process/collector | a live loop's heap held still (`Held`): the heap collected and frozen, no collector pass in the loop, the collector restored at the loop's end |
| process/commit | the commit the robot's recordings are made at: HEAD of the checkout the recordings' folder sits in (`head`) |
| identify/sysid | the robot's body identified of the edge alone: Newton-Euler down the tree, the base parameters; the pelvis's rows off the insoles or a load cell |
| identify/sysid_fit | the fit `sysid` calls: the base parameters by pivoted Cholesky on the scaled Gram matrix (Gautier, `base`), fitted by Huber's estimate, each drive's rows against the rows' own scale (`identify`); one drive off the drive's own rows (`motor`) |
| identify/robust | a linear fit as Huber's M-estimate: least squares within `huber(EFFICIENCY)` of a row's scale and a straight line past the threshold, each group's scale the group's median absolute residual (`fitted`) |
| identify/regressor | the robot's Newton-Euler regressor: tau = Y(q, v, a) theta, the drives' torques at N states of the model; numpy's, compiled to C bit for bit (`tools.cores.held`) |
| identify/campaign | the stand's campaign: the robot's pose, a limb a stage at tones; each gearbox and rotor read |
| identify/campaign_kinematics | the stand campaign's kinematics: the robot's unmeasured pendulums (`hems`: the jeans' hems, the hair) integrated with the pendulums' stops off the IMU and encoders (`hemming`), the drives between two overlapping capsules a step (`self_hit`); in C (`tools.cores.identify`), numpy the oracle |
| identify/wear | the robot's drift and a load off the rows on-line; bands, alarms, service |
| identify/identified | the robot's corrections over the build: the least move of the links and drives that fits a campaign, TOML, laid over the law's model whole |
| analyzers/said | what the robot was told and how the robot fared |
| analyzers/phases | the robot's doing's flips, as `told.Run` counts the flips |
| analyzers/motion | the robot's joints' motion a phase, on the peaks held between snapshots |
| analyzers/support | what bears the robot, as read by `told.Run.borne` and the fall probes |
| analyzers/landing | what of the robot strikes what the robot falls on, how hard and how fast: the world's truth (`struck`) |

## Suites

| Suite | Holds |
| --- | --- |
| `test_sysid.py` | the robot's identification: the regressor against MuJoCo's inverse dynamics, the regressor's C against the numpy; drives and links on the stand and hung in a harness; a payload; corrections laid over the build; a world 15 % off the figure read back; the gearboxes and rotors; a motor off the motor's own rows |
| `test_wear.py` | on-line: a load read walking and laid into the law, a knee's friction and a hip's torque named; a box's play and a slipped encoder zero; a load on the back off the insoles; the windows read apart landing as here; the campaign's kernels in C as in Python; no false alarm sitting, rising or falling |
| `test_sysid_live.py` | the robot's identification off the stand: the model held to the walk on a world off the figure; the robot's weight and the weight's moments standing on the insoles; a link's tensor corrected within the rigid-body constraints |
