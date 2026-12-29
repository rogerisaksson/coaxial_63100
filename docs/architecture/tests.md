# Architecture: Tests

How the tree is held together: sizes measured, the cores built through gcc,
the structure, the relay, tiers, CI. Each subject's suites: the subject's
document.

- Sizes live in `host/tests/.counts.json` (measured each run); no document
  quotes them.
- Portable C cores are built with host gcc and driven through ctypes
  (`test_<core>_core.py`), each beside the core's Python twin.
- A suite is named once: `tools/dev/suites_named.py`, a constant a suite
  file (`test_views_flying.py` is `VIEWS_FLYING`), laid by
  `tools/dev/suite_names.py --write`; host/ outside its tests reads the
  names there, and the pre-commit stops a suite's file named bare.
- `test_structure.py` holds host/ together: imports, cycles, names, shape,
  docstrings, the token budget. The wire's three answers: `test_mirrors.py`
  (`cmd.h`/`boot.h` vs `protocol.py`, host mirrors vs the C),
  `test_wire_shapes.py` and `test_wire_requests.py` (every reply and
  request vs the decoders), `test_protocol_doc.py` (PROTOCOL.md's op tables
  vs the handlers). These, `test_layout.py`, `test_atlas.py`,
  `test_ortho_texts.py` and the meta-compiler's suites are the structure
  family (`suites.STRUCTURES`). A run's queue starts a job heavier than the
  batons' even share first, then the arithmetic family (`test_platform.py`,
  `test_libm.py`: what this machine computes) and the structure family, the
  suites last red on this host, those CI last left red
  (`suites_failed.FAILED_FIRST`), the rest longest first; `--bare` with
  `--file` runs the named suites alone.
- Suites run on the relay, as many at once as the host's width (`--jobs`, a
  baton a physical core, every process held to a core; `--float` leaves the
  cores to the system); a long suite goes on as shards side by side
  (`suites.SHARDED`). Bench, pace, conformance and live run alone
  (`ALONE`), the real-time suites alone on four batons or fewer
  (`REAL_TIME`), mcp and parity one at a time beside the rest (`PORT`). A run
  stops at the first red suite, the rest told NOT RUN; `--measure` runs every
  suite whole.
- A suite that starts Renode asks the relay for Renode in a line apart
  (`RENODE = {word: machines}`, `suites.asked`): the tests the word picks run
  as a job apart, let in when a core a machine fits the width beside the
  job's own, the cores sent along with the job and Renode bound to them
  (`probes.Cored`); the suite's rest runs without the word's tests
  (`--but=word`). An emulator nobody asked for (a page's, a flight's, a
  tool's) takes free cores or any of the batch's, never the owner's one
  core, and books them in the ledger.
- What a run takes (`run_tests.py --help` lists every option):
  `--file test_daq_api.py:capture,pick` a suite's tests by words in their
  names (repeatable), `--offline` the gate's set (the default suites, parity
  and bench left out), `--all` every check (`--conformance` a board on COM4,
  `--live` the model), `--bench` the benchmarks above normal priority,
  `--part k/n` one of n parts of equal work, `--container [TARGET]` the jobs
  in warm Linux containers (`linux`, `amd64`, `avx`, `avx2`, `avx512`,
  `arm64`, `sve2`, `sme2`), `--linux` the offline gate in containers shaped
  as CI's runner.
- Tiers: `run_tests.ps1` sells checks by percentage (`--coverage N`, the
  cheapest per check first); suites join by seconds per check. `--smart`
  runs what a change reaches, the whole lot every tenth commit (`--dry-run`
  says the pick and why): the suites that read a changed file themselves,
  by the atlas' import ties (`tools/dev/readers.py`: a file beside the
  suites needs no row), and those `touches.TOUCHES` maps the path to, for
  what no import shows - a suite that runs the file by way of another, a C
  source, a text. Every one of them runs; a pick of `CHEAP` suites alone
  settles without the model, else the local model may add to it
  (`tools/dev/pick_tests.py`); `test_smart.py` holds the choice and the tiers.
- CI: one workflow, `gate.yml`, on every push to main and every pull
  request, twenty machines laid out by the first job, `workflow`
  (tools/dev/workflow.py), a matrix an architecture and a job of it named
  by its system, its Python and its part: `arch-stm32h7` builds both images
  in Debug and Release, fails on any warning, keeps the ELFs and runs
  `test_emulator.py` and `test_parity.py` on each image under Renode, and of
  `test_baselines.py` the `swd` and `table` groups on Release - both
  baselines' commits fetched and built there - and the `blank` group on Debug;
  `arch-x86-64` runs every offline suite on x86-64 Linux, the reference, on
  one Python, and the parity suites again on the other; `arch-arm64` runs
  each a second time on the other Python where its turn is by the run's
  seed (tools/dev/spread.py: arm64 Linux, the parity suites every run, and
  arm64 macOS - a Mac asked for as the gate begins, in a run of its own that
  nothing waits for, arm64 Linux running the same turn, and told by the job
  `macos` once the rest has ended, tools/dev/given.py), the suites not
  run on a platform yet each with its reason (tools/dev/spread_left.py). No
  job names an instruction set: each machine builds the robot's C for the
  widest its processor runs (tools/dev/metal.py). Each platform's machines
  as many as end together, their parts of equal work by that runner's own
  measure
  (tests/runner.json, runner_arm64.json, runner_macos.json; tests/work.json
  where none holds one); what a push to main built of the robot's C is kept
  for the runs after (tools/dev/carried.py). A red job leaves the log's tail,
  its seed and the command that repeats it as a comment on the commit.
  `python tools/dev/spread.py SEED` says where each suite ran. Asked by hand,
  `gh workflow run probe.yml -f probe=test_native.py` runs one suite again
  and again on a runner (`-f runner=ubuntu-24.04-arm`), each run bounded by
  the suite's work there, the reds counted and one failing its job
  (tools/dev/probed.py) - a probe's Macs in a run of their own, judged by
  those that came (tools/dev/given.py);
  `gh workflow run gate.yml -f measure=true` runs every suite of the gate
  whole.
- Setup on new machines: `setup.yml`, apart from the gate. `tools/dev/fresh.py`
  goes from a clone to the front page as a person does: the launcher,
  INSTALL on its install page, setup's list to its end, the terminal it
  opens, on a machine stripped of what its runner came with
  (`tools/dev/linux_fresh.py` the same in containers here). One job a
  machine, named by its family of systems and the machine - Linux
  (ubuntu-24.04-arm), \*nix (freebsd 15), Windows (windows-11-arm) -, the
  kind of setup choosing its steps (`tools/dev/fresh_machines.py`). GitHub
  runs short of Macs, so each is asked for in a run of its own, three times
  at most, and followed to its end: its red is the run's red, and one that
  never came is a warning (`tools/dev/given.py whole`). Each
  tenth push to main the gate's `tenth` asks for each system and processor
  on its own metal, once its Mac is asked for; the week's run takes those, the
  distributions and a Mac with no Homebrew and no Xcode. A green run of
  each, from nothing to the front page:

  | System | Processor | How | Green |
  | --- | --- | --- | --- |
  | Linux | x86-64, arm64 | ubuntu-latest, ubuntu-24.04-arm | setup 51295432256 |
  | macOS | arm64, x86-64 | macos-latest, macos-15-intel | setup 51295432256 |
  | Windows | x86-64 | windows-latest | setup 51295432256 |
  | Windows | arm64 | windows-11-arm; setup's Python is x86-64's, run translated: MuJoCo, VTK, cadquery-ocp and casadi have no win_arm64 wheel | setup 51295432256 |
  | FreeBSD | x86-64 | a guest under KVM on ubuntu-latest (`tools/dev/guest.py`) | setup 51295432256 |
  | Debian 12, Fedora, Arch, openSUSE | x86-64 | each image as it comes, in Docker on ubuntu-latest | setup 50690001305 |
  | macOS bare | arm64 | macos-latest without Homebrew, Xcode or its tools | setup 50690001305 |

  FreeBSD on arm is not supported: no arm64 runner of GitHub's shows a KVM,
  and a guest is never emulated. The gate holds each platform's own code:
  arm64 Windows runs its own arm64 Python there, laid without what has no
  win_arm64 wheel (`.github/withheld.txt`), the suites that hold there
  (`tools/dev/spread_left_windows.py`).
- The machine's ledger (`tools/dev/ledger.py`): every relay's jobs and
  every container of the gate booked in one place a machine, admitted while
  the batch's width (four fifths of a desk's threads, measured busy past its
  cores: `tools/dev/load.py`) and the free commit hold, else queued;
  `run_tests.py --tune width=54 reserve=0.08` turns both while relays run
  (`tools/dev/tuned.py`); `run_tests.py --ledger` shows the ledger, and
  each start cleans what relays that are gone left behind. A job is booked at
  the most the job's last runs held, weighed while running
  (`tools/dev/bookings.py`), over a reserve of a tenth of the host's commit;
  under half of the reserve free, a relay's youngest job ends and runs again,
  twice at the most.
- `run_tests.py --verify` runs the relays a push needs side by side - the
  offline gate here and in the Linux container, the parity suites in an
  `sve2` container where the tree touches C - each tally kept by the tree
  (`tools/dev/verified.py`); the pre-commit tells, never stops, where the
  committed tree has no such relay, or one redder than CI's last run on main.

```text
tools/dev/          the relay: run_tests, runner (the suites as jobs, the
                    tallies merged), focus (a suite's tests by name, the
                    suite's watchdog, the batons, a
                    queue longest first, as the free commit holds),
                    relay_queue (the next job that fits), suites,
                    suites_named, suites_failed and touches (the families,
                    the tiers, the path map), scope, readers and pick_tests
                    (what a change reaches; the suites that read a file; what
                    the model adds), machine_detector (the
                    host measured; `--keep` lays tests/work.json), background
                    (a batch below the pages), census (the machine's cores,
                    free commit and processes, read once an ask), ledger and
                    bookings (`--ledger`), counts, cover (the checks and the
                    line coverage off one run), verified (`--verify`)
                    CI: ci (`--green`: the last commit CI left green),
                    workflow (the gate laid out over the machines), gate (the
                    offline gate on a commit, in a worktree of the gate's
                    own), linux (CI's runner as containers), linux_pool (the
                    warm containers of `--container`), linux_cross (an arm64
                    relay's C built crossed), sanitized (the C cores' suites
                    under a sanitizer)
                    the tree: host_map, target_map, atlas, pinned and depends
                    (`constraints.txt` laid; what a machine needs written
                    where setup reads it, held to the lock), named (sentences
                    opening on It or Its), misra (own C under MISRA C:2012),
                    hang_audit, leak_audit, magic_audit
                    hooks: pre_commit, smoke (the pre-push), incoming (after
                    a pull or a rebase), lint (markdownlint + pyright, the
                    agent's post and stop hooks), measure_first (the prompt
                    hook: a movement described, measured), relay_first (the
                    tool hook: suites through the relay), state_header (the
                    stop hook: an answer opens with its state); the last two
                    laid in `.claude/settings.json`
                    beside: ab (electronics.md), warm_model
tools/cores/        build: the portable cores' gcc build; each core's ctypes
                    harness in its subject's document
tests/              suites, .counts.json (measured sizes), work.json (each
                    suite's most work over every host), runner.json (the
                    gate's runner's measure)
```
