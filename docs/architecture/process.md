# Architecture: Process

The robot's processes, identification and analyzers, out of
[robotics](robotics.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/analyzers`,
`host/machine/identify`, `host/machine/process`). A row here says what the
module does not.

| Module | Is |
| --- | --- |
| process/sprung | the latent loop run: the robot's world read and told through the edge, the law's pass between; the process, paced to the clock: the one thing that moves the robot |
| process/worker | the robot's outer loop and session: discrete commands mapped to continuous setpoints, each logged with the epoch and pass, falls recovered; the page's states |
| process/introspect_client | the TCP client of `introspect.attach`: snapshots (`read`), the analyzers' events (`events`), a gate's notices (`gated`), and the reader `python -m machine.process.introspect --attach PORT` runs (`main`) |
| process/checkpoint | a session captured and restored bit for bit (`capture`, `restore`): MuJoCo's data, the law's and the worker's state restored in place, the C delegates still bound; a session run on till a predicate holds (`advance_until`) |
| process/checkpoint_world | the checkpoint's copies: values cloned, dicts and a `World`'s MuJoCo data restored in place (`copy_val`, `restore_inplace_dict`, `capture_world`, `restore_world`) |
| process/hotswap | hot-swap and checkpoints on a live session: a core or an engram compiled, dry-run checked and swapped or unloaded (`swap`, `unload`); states saved and reloaded at a pose (`save_state`, `reload_state`); candidates run from one state across the cores (`iterate`); the commands the page's TCP port hears (`apply_hotswap`, `apply_checkpoint`), sent by `remote` |
| process/hotswap_cores | a model-written unit compiled and dry-run checked before a swap (`compile_unit`, `compile_batch`): a C11 core built as a shared library, a Python hook, a Lisp engram; outputs held to the stock's shapes, no new NaN or Inf |
| process/c_core | a C11 microkernel called as the Python function the kernel stands for (`CompiledCCore`): the arguments' buffers, values and lengths by their descriptors, what it returns or writes |
| process/engram_catalog | the engrams modeled on the mocap takes (`CATALOG`: an `Engram` a slot, a kind - sensed or wire -, a task and a take each), the candidates by task and slot (`SUITES`), a stunt's default bundle (`STUNT_BUNDLES`) |
| identify/campaign_kinematics | the stand campaign's kinematics: the robot's unmeasured pendulums (`hems`: the jeans' hems, the hair) integrated with the pendulums' stops off the IMU and encoders (`hemming`), the drives between two overlapping capsules a step (`self_hit`); in C (`tools.cores.identify`), numpy the oracle |
| analyzers/said | what the robot was told and how the robot fared |
