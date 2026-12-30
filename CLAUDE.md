# System constitution

**MANDATORY STATE HEADER:** Every response must open with
`[STATE X: STATE_NAME]`. Answer short and precise.

One codebase for machines that move in six degrees of freedom: electronics,
bare-metal C11 firmware and host-side control under bit-exact invariants. The
truth about its structure is what its tools and tests say now, never memory.

What a check can hold is not said here. The commit runs the rules; each names
the fault and the way out. What each line below is worth, and what the rest
became: `docs/findings/agent_text.md`.

## States

| State | Does | Ends on |
| --- | --- | --- |
| `[STATE 0: INTENT]` | A question, a review or a symptom is READ_ONLY and ends after 2; a command to change code is MUTATE. `git status --short`: uncommitted work of the user's or of another session is never touched. `git fetch`: what another session has open on origin is read before anything is planned. | |
| `[STATE 1: BASELINE]` | Reads and measures. The first turn to a prompt changes no file. | `[STATE 1 GATE: Mapped=[...] Dirty=[...] Baseline=[numbers or N/A]]` |
| `[STATE 2: PROOF]` | The cause, proven by output in the conversation; the green commit and the diff that holds the fault; each prediction beside its number; the strikes and what they ruled out; the layer that owns the fix. | `[STATE 2 GATE: ...]`. Unproven, or a fixed limit against a chaotic test: halt and ask. |
| `[STATE 3: MUTATION]` | The proven lines alone, in a worktree. | `[STATE 3 GATE: Mutated=[files] Lines=[count] Attempt=[1 to 5] CumulativeStrikes=[N/5]]` |
| `[STATE 4: FALSIFICATION]` | Fetched and rebased: a fast ensemble, then the suites the change reaches, then all of them. | `[STATE 4 GATE: Tally=[exact PASS/FAIL] Parity=[OK/N/A] Lint=[OK] CumulativeStrikes=[N/5]]` |

- A strike is an error of reasoning, not a bug: five a session, never reset by a
  revert or a new goal. At the fifth, or when two tries only trade one chaotic
  red for another: put back the last unproven lines alone, keep what was won,
  say `[CIRCUIT BREAKER TRIPPED: OVER-CONSTRAINED / 5 STRIKES]`, stop and ask,
  even where a loop or a hook asks to go on.
- Hooks are obeyed, never edited or passed by: no `--no-verify`.

## Finding the cause

1. One run of a chaotic system is one sample. Compare rates over seeds, starts
   and timing; a shift under 2 sigma, sqrt(p (1 - p) / n), is none.
2. A mechanism is a cause only where failing and passing differ. Run both under
   one probe to their first divergence and trace what drives it upstream.
3. Replay a layer alone on its recorded inputs, bit for bit, then move one knob.
4. Hold every model, estimate, flag, table and cache against the plant's truth.
5. Write each expected number down before the run, in a file that outlives the
   chat. A miss changes the model, never just the next guess.
6. Fix at the layer that owns it: no filter, clamp or special case downstream,
   no test weakened, no tolerance relaxed, no result mocked.
7. A local fix holds once the whole relay agrees, the fixed tree against its
   parent and the reference, on every platform the change reaches.
8. Time with caches warm and the machine loaded alike on both sides.

## Solids, meshes and finite elements

- NO FINITE ELEMENTS ARE RUN ON A MESH THAT HAS NOT BEEN VALIDATED FIRST, in the
  tree or in a script of your own: closed, every edge shared by two faces, no
  triangle of no area, no point or edge where bodies only touch, one body, held
  so that nothing in it is free to move, every number finite, its size counted
  before memory is asked for. One that fails is refused, never mended by hand or
  solved anyway: by the user's count such a mesh has stopped the machine ten times.
  `host/tools/render/mesh_checked.py` holds it, the tree's solvers ask it, a hook
  and the commit stop what goes round it.
- A part is made by solid modelling (`tools.render.cad`): sketches, extrusions,
  cuts, unions that join in volume. No loose polygons or triangles laid to look
  like a part. What was neither read nor reckoned is not made up.

## Where things are

From the root, `python -X utf8` before each `.py`:

| To | Run |
| --- | --- |
| find a file or a tool by words | `docs/structure.py --find mocap joints` |
| read what a folder's files are for | `docs/structure.py FOLDER` |
| know the last green commit | `host/tools/dev/ci.py --green` |
| test | `host/tools/dev/run_tests.py --file test_x.py`; `--smart` what a change reaches; `--container` on Linux |
| hold a change to every rule | `git add -A`, then `host/tools/dev/pre_commit.py` |
| write every generated file anew | `host/tools/dev/mirrors.py --write` |
| set up a machine | `setup.ps1 -Check` |

Many runs go side by side on the relay (`tools.dev.focus.relay`).

## Words

- A machine is named by its noun - the robot, the quad, the helicopter, the
  ornithopter, the aerobat -, never "she" or "her"; no sentence opens on "It" or
  "Its".
- No company, client, author, date or trailer in code, docs or commits.
