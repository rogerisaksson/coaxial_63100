# Motor Engrams, Checkpoints & Stunt Similarity

Motor engrams (`engrams`) are closed-loop sensorimotor programs swapped into a
running robot session live: no cold restart, C0 pose continuity, and an unload
back to the stock move. An engram (`engram_catalog.Engram`: name, slot, kind,
task, stunt, description, spec) is one of three kinds:

- `sensed`: a sensed move table (`machine.moves.sensed.Tables`: a stock `base`
  move under `rate_scale`, `phase_rate_scales`, `phase_goals` and `constants`,
  or a Lisp `defmove`) compiled to a C `CustomMove` (`tools.cores.sensed`, the
  `wbc_sensed_t` tables).
- `wire`: an `ortho.ROW` wire - a mocap take's latent curve (`take`), a take's
  gait modifiers over the standard walk (`pattern`, `gait.modified`), a base
  wire, or a gym entry (`base_entry`) - scaled in tempo and per voice.
- `program`: beats, each `(beat, seconds, goals)`.

## Core Modules

- `host/machine/process/engrams.py`: `load` (pre-warmed, nothing swapped),
  `swap` (C0 handover; pose, tracking and rate jumps reported), `unload`,
  `unload_all`, `register`, `load_specs` (JSON), `variant` (a bounded random
  mutation), `active`, `catalog`, `suites`, `stunt_bundle`.
- `host/machine/process/engram_catalog.py`: `CATALOG` (45 engrams: 31 wire,
  14 sensed), `SUITES` (the slots a task's sweep combines: chair mount and
  dismount, bed entry, crouch down and up, kneel down, turn) and
  `STUNT_BUNDLES` (the verified engrams of 22 stunts), modelled on the mocap
  takes in `stunts/` beside the repo.
- `host/machine/process/checkpoint.py` and `checkpoint_world.py`: `capture`,
  `restore`, `advance_until`; MuJoCo's data copied by `mj_copyData`, the
  controller's C-bound arrays and structs restored in place, so a restored run
  matches an uninterrupted one bit for bit. A capture refuses a session whose
  vision, camera or wear runs in another process (`allow_apart` overrides).
- `host/machine/process/hotswap_cores.py`: compiles C11 cores
  (`tools.cores.build`, the host's SIMD flags), Python/NumPy `motion.HOOKS`
  cores (to C through `bodied` where the target is known) and JSON/Lisp
  engrams, and dry-runs each for shape and finiteness before a swap.
- `host/machine/process/hotswap.py`: live swap and unload of cores and
  engrams, named states saved and reloaded (`save_state`, `reload_state`; the
  robot set down by `set_down.place_robot`: where, yaw, qpos, zero velocity),
  parallel candidate iteration (`iterate`), and the commands an attached
  session takes over TCP.
- `host/tools/sim/hotswap.py`: the CLI - offline compile; swap, unload, save
  and reload on a live HUMANOID page (`--attach PORT`, the page's `--telemetry
  PORT`); iteration from a state.
- `host/tools/sim/engram_mc.py`: parallel Monte Carlo over engram
  combinations from pre-dock or pre-maneuver checkpoints; scenes in
  `engram_scenes.py` (`chair_dock`, `chair_low_dock`, `lodge_chair_dock`,
  `bed_dock`, `crouch_dock`, `turn_dock`), and any `staged.STUNTS` key.
- `host/tools/sim/stunt_similarity.py`: a 0..100 anatomical score and the
  bottlenecks against the mocap references (`host/tests/takes/stunts.json`).

## When to Use

- Use `engrams` and `checkpoint` to explore chair and bed docking variants,
  posture transitions, or gait and turn shaping without tuning global
  constants.
- Capture a checkpoint right before docking or the task's transition, then
  restore in place between trials so every engram bundle branches from
  identical physics.

## Parallel Workflows

1. **One stunt with a bundle of engrams in parallel** (`--engrams A,B` tries
   each alone, `A,B;C,D` the product of the slots, against one scene):

   ```powershell
   python -X utf8 host/tools/sim/engram_mc.py crouching_down `
     --engrams crouch_down_mocap,crouch_down_calm,crouch_down_brisk --jobs 16
   python -X utf8 host/tools/sim/engram_mc.py chair_dock `
     --engrams "chair_mount_stock,chair_mount_brisk;chair_dismount_stock,chair_dismount_calm"
   ```

2. **Many scenes in parallel** (a dock scene sweeps the product of the task's
   `SUITES` slots; a stunt sweeps none, each engram naming the stunt, and the
   stunt's bundle):

   ```powershell
   python -X utf8 host/tools/sim/engram_mc.py chair_dock bed_dock crouch_dock turn_dock `
     --samples 3 --jobs 24
   python -X utf8 host/tools/sim/engram_mc.py --all-stunts --samples 1 --jobs 24
   ```

   `--samples N` yaw wobbles per combination (default 3: -0.03, 0, 0.03 rad),
   `--quick` a compact subset, `--explore N` random variants per scene,
   `--spec FILE` engrams of one's own, `--sight` the stereo vision (no
   checkpoint: each trial placed anew), `--chunk` combinations per worker
   shard, `--json FILE` every trial; `--list` prints the catalog and each
   scene's combinations. A row: pass rate, mean score, mean distance, the
   worst handover jump and jerk, the failures counted.

3. **Anatomical & kinematic stunt similarity analysis** (the score: 50 from the
   signature's distance `far_sig`, 25 from every measure's `far_all`, 15 from
   the torque headroom `scale_min` over 0.75 while standing, 10 from the
   hands' 99th-percentile jerk; bottlenecks `fell`, `torque_clip`, `high_jerk`
   and the three measures furthest off; `--against` deltas):

   ```powershell
   python -X utf8 host/tools/sim/stunt_similarity.py --jobs 24 --save baseline.json
   python -X utf8 host/tools/sim/stunt_similarity.py --bundle best --against baseline.json --jobs 24
   python -X utf8 host/tools/sim/stunt_similarity.py running_forward --spec cand.json
   ```

4. **LLM-generated cores & engrams: compile, live hot-swap, and MuJoCo reload**
   (`--compile` reports each unit's kind, C build and warnings; `--reload`
   takes `--where x,z` or `x,y,z`, `--yaw-deg`, `--zero-vel` and `--say`;
   `--iterate` runs each candidate `--steps` passes, default 500, from a
   `--checkpoint-file` or a `--scene` settled `--settle-steps` 300):

   ```powershell
   python -X utf8 host/tools/sim/hotswap.py --compile candidate.json
   python -X utf8 host/tools/sim/hotswap.py --attach 8765 --save pre_dock
   python -X utf8 host/tools/sim/hotswap.py --attach 8765 --swap candidate.json
   python -X utf8 host/tools/sim/hotswap.py --attach 8765 --reload pre_dock --where 0.2,-0.4 --yaw-deg 15
   python -X utf8 host/tools/sim/hotswap.py --iterate candidates.json --scene chair_behind --say sit_chair --jobs 16
   ```
