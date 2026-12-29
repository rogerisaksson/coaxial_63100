# Models

The local model with the board's tools: `host/coaxial_ollama/`,
`host/board_chat.ps1` (`coaxial_ollama/bench.py`), `host/dbg.py`, tools in
`host/coaxial_mcp/`. What the models got wrong is the last section, What the
models did; the runner's own faults are in `docs/findings/host.md` (Local
model).

## Picking and pulling

### Picker

`python -m coaxial_ollama.capability`: VRAM minus reserve, free RAM,
cores -> tag. `choose(prefer='speed')` takes the tag most right on the live suite of those that fit VRAM
whole (a hybrid split measured ~5x slower); `--prefer capability` takes the
next size up, spilling layers onto the CPU. With nothing whole, the largest
tag up to the VRAM left plus 8 GB (the CPU ceiling) runs split between card
and CPU; a 12B on 32 cores ran 6.4 tok/s. `--json` answers `setup.ps1` and
the bench.

| Tag | GB | Note |
| --- | --- | --- |
| gemma4:e4b | 4.6 | 224 of the live suite's 224, 69 s; what `auto` takes |
| gemma4:12b | 7.8 | 224, 296 s; the chat's default |
| llama3.1:8b | 4.9 | 218, 204 s; for little RAM; invents tool arguments |
| qwen2.5:32b | 20.0 | not judged |
| llama3.3:70b | 42.0 | needs 64 GB RAM |

The seconds are a GTX 1080 Ti's, `test_live_model.py` whole on the stand-in
board. By size alone llama3.1:8b came before gemma4:e4b on an 11 GB card. A
model whole on the card commits its size again in RAM (8.7 GB of gemma4:e4b):
the picker counts the commit charge left, not the RAM alone - a bench of 64 GB
and no page file hung. A size asked is that size (`client.pulled_as`).

### Rules for a small model

gemma4:e4b picked the right tool and wrote the call into its answer - `devices
op=buses`, `self_test{}` - on 29 of 40 questions that need a call of its own.
What brought it to the bus, of 40, half of them never tuned on:

| Step | Right |
| --- | --- |
| SYSTEM of 16 lines | 11 |
| the host makes a call spelled out (`replies.spelled_call`) | 33, 28 of them spelled |
| SYSTEM of 7 lines | 33, 2 spelled |
| `devices` told as the robot's joints | 38; 35 cut to a description's 140 characters |

One rule more, wherever it stood, gave nothing (5 to 8 of 20, 7 without);
thinking on gave as much as the short SYSTEM at three times the time. One joint
as an example was picked for another. A line about the bus among the intent's
kinds took the Swedish for 'readings' for the map: 215 of the live suite, put back.
Left: the Swedish for 'ankle' came back as the foot.

### Reserve and pull

Reserve = max(quarter of card, 2 GB, used + 2 GB), at most the card;
override `COAXIAL_VRAM_RESERVE_GB`, `--reserve-gb` or `board_chat --reserve`.
Cards are read off `nvidia-smi`, else the registry; Windows' `AdapterRAM` is
32-bit: read `qwMemorySize`. What ollama already holds counts as free.
`python -m coaxial_ollama.pull TAG` is the one pull (the daemon's stream drawn
as a braille bar, `--ascii` plain): the bench runs the pull before loading,
and `cli.ensure_pulled` pulls a missing tag for `dbg.py` and the BOARD CHAT
page.

### Decision model (`coaxial_ollama/decide.py`)

Ollama's `/v1/systemone` (0.35.0 on, images from 0.35.1): a state (text or
JSON) and typed questions in, one forward pass, a probability an option out;
no text, no tools. `decide(state, {key: choice() | noul() | score()})`:
`choice` of 2-26 named options, `noul` true or false, `score` on an ordered
scale; the first of `MODELS` (`clef:4k`, `clef-flash:latest`) pulled answers.

| Tag | GB | Measured |
| --- | --- | --- |
| clef:4k | 17 | `ollama create clef:4k -f` a Modelfile `FROM clef:27b-q4_k_m`, `PARAMETER num_ctx 4096`: 53/65 layers on the 16 GB card, 21 s cold, 5.3 s a decision warm, the same answer every pass; over three faults rounds the model picked stand 0.57, faults 0.28 |
| clef:27b-q4_k_m | 17 | at the model's 16384 the runner wants a 5.4 GB compute buffer beside 11.7 GB of weights: OOM; `options.num_ctx` and OLLAMA_CONTEXT_LENGTH ignored |
| clef-flash | 10 | every request "non-finite logit" on 0.35.1 (ollama issue 18769) |

### The robot's prompt (`coaxial_ollama/gynoid.py`)

The HUMANOID page's prompt in the operator's own words: the page's model
(`gynoid.MODELS`: gemma4:e4b; else the chat's DEFAULT_MODEL, gemma4:12b) picks
one row of the robot's catalog (`machine.texts.says`, every row generated from
the code that plays the row - errands, stunts, behaviours, gaits, takes, the
tour), held to the rows by
a JSON Schema string enum, `'none'` when nothing fits (a JSON null read the
same), the mocap takes named after the robot's own rows and chosen only when
asked; thinking off, `num_ctx` 4096 for the warm load and every ask alike.
Asked off the page's thread, the plan sent on arrival (`gym.drain_plan`);
loaded off the thread as the page opens and at `/`, held 5 min, released as
the page closes; a smoke run loads nothing.

Measured on 20 prompts in Swedish and English, and the cases of
`tests/test_live_gynoid.py` judged on the robot's loop (nine; gemma4:12b ran
the first eight):

| Tag | GB on the card | Warm s | Cold s | Right of 20 | Loop |
| --- | --- | --- | --- | --- | --- |
| gemma4:e4b | 4.6 | 0.11 | 7.5 | 17 | 9 of 9 (3 of 3 runs, seated chair rise included) |
| gemma4:e4b-it-q8_0 | 6.3 | 0.15 | 8.1 | 17 | 'res dig' lying lie_floor as Q4 |
| gemma4:12b | 8.1 | 0.39 | 6.3 | 17 | 8 of 8 |
| gemma4:e2b | 3.1 | 0.15 | 6.5 | 12 | |
| qwen3.5:4b | 3.8 | 0.19 | 4.2 | 11 | |
| qwen3:4b | 3.2 | 0.16 | 11.7 | 11 | |
| d3:2b | 3.8 | 0.07 | 3.6 | 13 | decision model, 72 options in one pass |
| tev1:4b | 5.6 | 0.24 | 3.8 | 13 | decision model |

Using `'none'` in a pure string enum alongside trimmed single-clause op
descriptions and explicit `RISE_OF` posture hints (while avoiding shared patch
descriptions on `rise_*` rows in `says.catalog`) brings `gemma4:e4b` to 9 of 9
across 3 consecutive runs of `tests/test_live_gynoid.py`, including `'res dig'`
from `floor_rest` (`rise_floor`) and seated `'stand up from the chair'`
(`rise_chair`).

No better: a fits flag before the op, the kinds beside the lines, the request
put in English first, repeat_penalty 1.0 or 1.05 (the same 20 answers).
With the takes in one list the robot's walk came out running_forward and 'stand
up from the chair' sit_to_stand. 'buga' and Swedish 'spring' missed on every
model; hop's line was the specialization's header ('propulsion spring
specialization') till `says` passed over a self-extending behaviour.
strands-decider needs MLX. The live suite's first run found the catalog's errand
command carrying a documentation placeholder for `at` into the robot's loop.

## Daemon and client

### Tuning (`coaxial_ollama/daemon.py`)

| Variable | Value | Why |
| --- | --- | --- |
| LLAMA_ARG_CACHE_RAM | 0 | prompt cache ~343 MiB a question |
| LLAMA_ARG_CTX_CHECKPOINTS | 0 | restoring one threw `std::bad_alloc` |
| OLLAMA_MAX_LOADED_MODELS | 1 | two copies of weights: `cudaMalloc failed` |
| OLLAMA_NUM_PARALLEL | 1 | the same |

`python -m coaxial_ollama.daemon --check` exits 0 where the running daemon has
the tuning; `--tune` writes the tuning into the user's environment. The bench
starts the daemon tuned, or tunes and restarts the daemon once; `--no-tune`
skips the tuning, `--keep-others` the restart. A failed preload is reported
in the daemon's words; `llama-server binary not found` is an install without
the runner: the bench stops and asks for `setup.ps1` (`./setup.sh --ollama`).

### Client (`client.py`)

Host 127.0.0.1: `localhost` tries ::1 first and paid 2.04 s a connect, the
daemon on IPv4 alone (1-14 ms). A host off the local machine or a `:cloud`
tag is refused without `--allow-remote`. Temperature 0, seed 7, `num_ctx`
8192, keep_alive 30m (REPL) / 2m (one question). A crashed runner is asked
again twice; out of memory, the ladder frees the other models and the
client's own, then halves the context (floor 2048), then raises. `unload()`
sends keep_alive 0. Never a second client at another `num_ctx` (reloads
7.6 GB).

## Prompt loop (`dbg.py`)

`coaxial_ollama/debug.py` `Chat` = `budget` (the prompt inside the
window), `turn` (one question, the rounds and calls) and `commands` (the /
lines); the command line is `cli.py`, the fixed words are `words.py`.

### SYSTEM and tools

The SYSTEM prompt (`words.SYSTEM`): every line answers a measured failure
(`test_ollama_prompt.py`). Hints join only with their tools (`docs`,
`build_firmware`, `run_command`, `link_diagnose`). Tool sets (`SETS`): read,
code (the default), pins, build, motion, docs, all, none; the set's schemas
are re-sent every turn, `/ctx` tells what the next turn costs and how much of
the cost is tools. A call repeated in a turn with the same arguments is
answered from the first (`unchanged this turn`), except the `REPEATABLE`
three: `analog_read`, `run_python`, `run_command`. `run_command` = argv
allowlist (`sandbox.Shell`); `run_python` = persistent `sandbox.Scope`.
Output clipped at 4000 chars.

### Slash commands and prose orders

`/py`, `/sh` (no model), `/reconnect`, `/model TAG|auto` (releases VRAM
first, clears the context), `/board simulated|auto|rs485|COMx`, `/node N`
(0 = broadcast), `/tools`, `/detail terse|full|auto`, `/confirm`, `/lang`,
`/ctx`, `/clear`, `/history`, `/clear_history`, `/cost`, `/help`, `/q`. A
sentence asking to switch boards is carried out by `board_switch()` for no
tokens (`BOARD_WORDS`, `_BOARD_VERBS`).

### Intent, language, replies, context

- `intent.py` classifies a sentence on the turn's own client (map, read,
  power, devices, link, words, control, orient); 11/12 on gemma4:12b.
  Thinking off (spent the budget and returned nothing); `--no-compile` skips
  the call.
- `language.py` decides the answer's language in the host, not the model:
  the session's language starts as the system's (`--lang` overrides) and
  moves to a question's requested or detected language; `/lang NAME` sets the
  language, `/lang auto` returns to mirroring each question. Stdin/stdout
  re-coded (cp1252 split multi-byte UTF-8).
- `replies.py`: catches a retyped channel table, a markdown table, tool calls
  written as text, marker noise, a tool named instead of called.
- `context.py`: prompt <= 0.7 of `num_ctx` (floor 512 tokens), old tool
  results stubbed to 80 chars. `coaxial_mcp/detail.py`: terse under 30 B
  parameters, `COAXIAL_DETAIL` or `--detail` overriding.

## Runner and MCP

- `runner.py` drives `coaxial_ollama/plans/bringup.yaml`: tasks with limits
  judged in Python; a `report` tool called once, last, after a board
  tool.
- MCP (`python -m coaxial_mcp --port COMx`, stdio; `--simulated` a stand-in
  board, `--auto` the stand-in only where the port is silent, `--detail` full
  by default): board_info, analog_read, docs, self_test, imu, angle,
  orientation, afe_power, devices, digital_read, gpio_pin, gpio_port,
  test_gate, thermal, program, link. `coaxial_ollama.tools` adds run_python,
  run_command, build_firmware, run_tests, link_diagnose, report. `docs` =
  index / a document's outline / section (clip 4000, 1200 terse) / find (12
  hits, 6 terse, each with the chapter) over README, CLAUDE, ARCHITECTURE,
  PROTOCOL, HARDWARE, FINDINGS and MODELS.
- `run_tests.py --smart` asks `pick_tests.py` what the model adds to the
  path map's suites (`--model`, auto by default), held inside the tier; the
  map settles cheap changes without the model. In place of the map's, the
  model's pick ran 36 suites for a change of the robot's law and none of the
  46 the change reaches: its catalogue holds 19, none of them the robot's.

## What the models did

- Wrote "Mid-scale ... 25.00 C" from the warning text when refusing was
  tried.
- Invented a coaxial cable twice; guessed `ch=['phA']`, BUS_VOLT, A0; sent
  the left knee (asked in Swedish) as `right knee`.
- gemma4:12b answered a measurement with HARDWARE.md's table; denied being
  able to flash with the tool listed.
- qwen2.5:14b switched the AFE on four times in one turn; answered in
  Chinese, Japanese and Thai.
- A search hit without the chapter was reported as the explanation when the
  hit sat under Ruled Out: `find` reports the chapter.
