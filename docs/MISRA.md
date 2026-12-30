# MISRA C for the Tree's Own C

The tree's own C - the firmware, the cores built for the host, the native and
fake boards, the world, their test harnesses - is held to MISRA C:2012 with
its Amendments 1 to 4 (the content of MISRA C:2023), as cppcheck's MISRA addon
checks it. What the vendor ships is not held: ST's HAL and CMSIS under
`drivers/`, the core STM32CubeMX generates under `core/`.

```powershell
python -X utf8 host/tools/dev/misra.py                 # findings by rule and folder
python -X utf8 host/tools/dev/misra.py --show 12.1     # each line of a rule
python -X utf8 host/tools/dev/misra.py --show 12.1 --path board/src/board_io.c
python -X utf8 host/tools/dev/misra.py --check         # 1 where a file is past its row
python -X utf8 host/tools/dev/misra.py --write         # lay host/tools/dev/misra_rows.py
```

## How the Tree Is Read

Every source is read as each build that compiles it compiles it
(`misra_builds.builds()`):

| Build | Compiler | Sources | Folders and defines |
| --- | --- | --- | --- |
| `app` | arm-none-eabi-gcc | `CMakeLists.txt`'s own | its own, then CubeMX's |
| `boot` | arm-none-eabi-gcc | `boot/CMakeLists.txt`'s own | its own, `BOOT_BOARD=1` |
| `native` | host gcc | `tools/cores/native.py` | that module's |
| `fake` | host gcc | `tools/cores/fakeboard.py` | that module's |
| `cores` | host gcc | every other own source | `leak_audit.C_INCLUDES` |
| `se3-single` | host gcc | `tools/cores/se3.py` | `SE3_SINGLE` |
| `libm-far` | host gcc | `wbc/src/wbc_libm.c` | `WBC_LIBM_FAR_ONLY` |

Each host build is read on five platforms (`misra_builds.platforms()`), as
`<build>@<platform>`:

- This desk's own, under `build.FAST` (its processor's sets).
- `avx`: this desk's gcc at AVX alone, no FMA, so the scalar fallbacks are read.
- `linux-avx512`, `linux-sve2`, `linux-sme2`: CI's Linux and arm64 at their
  targets (`build.TARGETS`). Their compilers live in the runner images.
  `misra_builds.py --predefine` lays their macros in
  `host/tools/dev/misra_predefined.py`, so no container runs at a commit.
- Own C branches on `_WIN32`, `__linux__`, `__aarch64__`, `__FMA__` and
  `__ARM_FEATURE_SME2`. Read on one platform alone, the other branches went
  unread.
- A source that reaches Python's or numpy's headers is read on this desk's
  platform alone. Their configuration headers are this platform's, and Linux's
  macros over Windows' `pyconfig.h` is no build.

- The firmware's flags are the toolchain file's (`TARGET_FLAGS`), the C
  standard CMakeLists sets, and Release's; the host's are `build.FAST`, the
  header it includes first too. Python's, numpy's and MuJoCo's headers are
  read: their types are what the essential-type rules weigh.
- cppcheck knows no compiler. The macros each compiler predefines under its
  flags (`gcc -dM -E`) are laid in a header cppcheck reads first, with gcc's
  own feature tests (`__has_attribute`, `__has_builtin`) and ACLE's SME
  keywords (`__arm_locally_streaming`), which `-dM` never lists. Without them
  numpy's `npy_cpu.h` meets its `#error` and every glue source reads empty,
  MuJoCo's `mjplugin.h` does the same, and se3's streaming sums read short.
- Each source is dumped in its own process and the addon run on the dump:
  `cppcheck --addon=misra` ran nothing, silently, on this desk's cppcheck.
- A line's count of a rule is the most any one read told: a header is read
  once by each source that includes it.
- Each read is kept in `.cache/misra/` under what it was read of: this tool,
  the build's digest, the source and every file its includes can reach. Only
  what changed is read again: a whole tree in 23 s warm, against 171 s cold.
- A source cppcheck could not read whole (an `#error` met, a syntax it does not
  parse, an unknown macro, a quoted include not found) is a fault, never a clean
  file: `--write` refuses it, and the hook stops on it. A header git does not
  hold yet read a source near empty.
- The include order is the builds' own. `comms/inc/board` holds headers named
  like the cores' (`drive.h`, `ctrl.h`, `daq.h`, `thermal.h`) for the board's
  API, included as `"board/<x>.h"`. Read before the cores' folders, a source's
  `"drive.h"` was the board's, and every core it called read undeclared.

## The Rows

`host/tools/dev/misra_rows.py` holds each own file's count of each rule. The
table's `VERSION` names cppcheck and a digest of each build: predefines,
defines, folders. A table another reader laid is not held.

- A commit whose staged C holds more of a rule than its file's row stops
  (`tools/dev/pre_commit.py`). A staged header reads every source that includes
  it; a renamed or removed file takes its row along.
- A commit whose code lowered a row lays that row anew and stages the table.
- A table staged with a row above HEAD's, laid by the same reader, stops: a row
  is lowered by the code, never raised by laying the table again.
- A new source is held to zero.

## Power of 10

NASA's Power of 10 rules are held where MISRA C does not hold them already:

| Rule | Held by |
| --- | --- |
| 1 simple control flow | MISRA 15.1 (goto), 17.2 (recursion), 21.4 (setjmp); `tools/dev/power10.py`: a function's paths past 20 (its cyclomatic complexity, JSF AV rule 3; a switch one path whatever its cases, that rule's exception) are rule `p10.cc` in the rows |
| 2 bounded loops | `tools/dev/hang_static.py`: a loop with no exit stops the commit |
| 3 no heap after start | MISRA 21.3, deviated in test harnesses alone |
| 4 a function on a page | `tools/dev/power10.py`: a function's lines past 60 are rule `p10.4` in the rows |
| 6 smallest scope | MISRA 8.9 |
| 7 results and parameters checked | MISRA 17.7; the glue refuses malformed input at its boundary |
| 8 the preprocessor kept simple | MISRA 20.x |
| 10 every warning, every day | `-Wall -Wextra -Wconversion -Wshadow`, 0 warnings; cppcheck on every commit |

- Rule 5, two assertions a function, is not taken. The 1 kHz pass and the
  drive's sample carry no check that costs. Inputs are validated where they
  enter, at the glue and the wire, and the invariants are held by the parity and
  regression suites.
- Rule 9 forbids function pointers. The step tables (ctrl's filters,
  estimators, regulators) are `static const`, read through a checked index, as
  MISRA permits.
- Rule 4 gives way where a split costs time. A step taken out is timed against
  the function whole, pinned to one core, its output's bits compared; a split
  that runs slower is not taken. `vs_grid_join_near` stays 11 lines past the
  page: every split of its loop nest tried (its inner join, its border join,
  its row, its two kinds apart) ran 2 to 5 % slower, the compiler's own
  unswitching the fastest. A lane loop that selects its row is kept whole too:
  split from its trigonometry it vectorised into gathers and `id_hem_anchor`
  ran a quarter slower.
- Rule 1's path bound gives way the same way, in two functions.
  `vs_grid_join_near` keeps 4 paths past 20 with the lines above, one loop
  nest. `wbc_patch_caps` keeps 2: every step taken out of the caps' loop grew
  the firmware's code, 9 to 190 % by the step, and none ran faster.

## Stack

`tools/dev/stacked.py` compiles every source of each firmware image, the
vendor's drivers too, with the compiler's frame sizes and call graph
(`-fstack-usage`, `-fcallgraph-info`), and lays each image's bound in
`stacked_rows.py`:

- A function's depth is its frame and its deepest callee's. A call cycle or a
  frame the compiler cannot bound is a fault.
- An image's bound is `main`'s depth and, beside it, the depth of every handler
  its vector table names, each on the 108 bytes the processor pushes entering
  it. The image cannot run past that whatever priorities its interrupts take.
- A call through a pointer goes wherever the table or the field its caller reads
  can send it (`REACHES`). A caller of our own with no row there is a fault, as
  is a row no image has; the vendor's empty callbacks and a callee with no
  source here (the C library's, the compiler's) are counted and told.
- The bound is held to the linker script's `_Min_Stack_Size` and to its row. A
  commit that touches the firmware measures it again; a bound past either stops
  the commit.

The application can go 14 604 bytes deep: a Modbus frame down to the body's
solver (`wbc_level_solve`, 7112 bytes in one frame) and every handler over it.
With no pointer followed the bound read 3920. The script asked 1024 once and
asks 16 384 now; nothing but a DTCM half empty kept the stack off the data.

## Coverage

`tools/dev/cover.py` runs the offline suites once over the firmware's C built
for gcov and tells the lines run (docs/RESULTS.md). Where the compiler counts a
decision's conditions (`-fcondition-coverage`, gcc 14 on) the same run tells the
modified condition/decision coverage: of each condition's two outcomes, those
the suites showed to decide their decision alone. An outcome shown in any
library that compiles the source is shown.

## Function Measures

`host/tools/dev/measured.py` holds every function of own C and Python, tests
aside, to limits the aerospace rules state. The pre-commit stops a commit that
takes one further past a limit; a pull's are told.

| Rule | The most | From |
| --- | --- | --- |
| `FN_PATHS` | 15 paths, Python's: cyclomatic complexity, the decisions and one (C's are `p10.cc`) | NASA NPR 7150.2D, SWE-220 |
| `FN_DEPTH` | 4 control statements inside one another | HIS source code metrics, `LEVEL` |
| `FN_NESTED` | 0 `if`s in a branch of another, whatever loops stand between; an `else if` or an `elif` is on its `if`'s own level | the tree's own: a branch in one line of sight, a machine's moves reckoned in one place |
| `FN_MOVES` | 1 move of a state kept from call to call, or from turn to turn of a loop, laid by a constant in a branch of a function that asks it | the tree's own: a state machine is written down, never spelt by flags (`tools/dev/moves.py`) |
| `FN_PARAMS` | 7 parameters given by their place | JSF AV C++, rule 110 |
| `FN_LINES` | 60 lines, Python's (C's are `p10.4`) | Power of 10, rule 4 |
| `FN_LOOP` | 0 branches in a kernel's innermost loop | the cores' own: a branch keeps a loop scalar and its time uneven |
| `FN_AOS` | 0 members of an indexed element read in a kernel's loop, a constant's table aside | data-oriented design: a structure of arrays fills the lanes and the cache lines |

- A Lisp text's defining form (`defmodifier`, `defstunt`, ...) is held to
  `FN_PATHS` and `FN_DEPTH` alike: its `if`, `when`, `unless`, `and`, `or`,
  loops, and each clause of a `cond` or a `case`. A form's lines are not
  counted: a text is a table as often as a law.
- The way out of an `if` inside an `if`: return or `continue` at once, join the
  two conditions, pick the value (`?:`, a mask), or lay the states and their
  moves in a machine (a `switch`, a table). A `switch`'s cases hold an `if` each
  as they like: a machine's state asks once.
- The way out of a machine hidden in branches: reckon the next state in one
  place (`leased = begins || runs`), tell it as a machine (a `switch`, a
  `match`, a table of its moves), or keep no state where what is there says it.
  One move in a branch is a latch; to let go of what a condition found held is
  none, nor is a count.
- The tree stands at none past the first six (`measured.py`). What a file
  holds past a limit in all is compared with `HEAD`'s, so a function split or
  moved is no growth.
- No rule costs the cores speed. A kernel's parameters are not counted: its
  arrays come a `restrict` pointer each, as the loop vectorises; nor are those
  of a Python function traced to C, called by place as the C is. A split that
  costs time is not made: the line the body opens on, or the one above, says
  `measured(FN_PATHS): <what was timed>`, as `same_code.py --diff` weighs the
  functions.
- Of 1 442 innermost loops in the kernels 333 held a branch when counted.
  gcc 16 lays 28 of those branch-free itself; the others leave early, sift a
  heap or pack what passed, where the branch-free form has other bits or runs
  slower. They stand; `FN_LOOP` tells one added.
- `FN_AOS` stands at none. The thermal network's nodes and the controller's
  rows are flat arrays a field (the thermal step 303 ns either way, bit for
  bit). A link's frame stays one value (R, p): as a structure of arrays its
  centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1; those
  loops say so at their line, as do MuJoCo's contact rows and the pools'
  workers, a cache line each.

## Deviations

A rule the tree deviates from, where, and why (`misra_register.DEVIATED`).
Each finding is still counted and shown apart.

| Rule | Where | Why |
| --- | --- | --- |
| 8.14 `restrict` | everywhere | The cores' loops vectorise on it, and `test_vectorized` holds each loop's lanes per target. |
| 21.3 heap | `*/test/*` | A test harness's heap, built for the host, laid once a test, never in a pass. |
| 11.1, 11.3 to 11.6 casts | the CPython glue (`quick*`, `libm_quick.c`), `gmo_probe.c` | A cast at CPython's, numpy's or ctypes' interface: the object model's structs, numpy's untyped data, an address handed in as an int, an instrumented function's address. |
| 11.3, 11.5, 11.6 casts | `vision*`, `prefetch.c` | The same interface in the cores ctypes calls: numpy's untyped rows, a task's context, an address handed in as an int for the processor's prefetch. |
| 21.15 bit reads | `aero/src/aero*`, `se3_bits.h`, `world_libm.h` | A float's bits read by `memcpy`, C11's one portable bit cast: the branch-free cores' masks. A union is 19.2, a pointer cast 11.3, `signbit` a flag-setting compare. |
| 19.2 union | `world/src/world_sto.c` | A float's bits read through a union in the STO chain's `exp` and `log`. |
| 1.2 language extension | the glue's guards (`quick_step`, `quick_loop`, `quick_tty`) | `__builtin_expect`, gcc's branch weight where one exit leaves the early return's prediction: `quick_step` came out below its base with it, 163 instructions above without. The addon does not read 1.2. |
| 10.1 Boolean operand | branch-free kernels | A Boolean `&` or `\|` of comparisons: the form the vectoriser takes. `&&` branches, and `way.c`'s costs lost every vector instruction (6185 to 3174) with it. |

A single line may deviate where the rule costs speed: its comment, or the
line above, says `misra-deviation(<rule>): <why>`. The finding is counted as
`dev:<rule>` in the rows, apart from the rule it deviates from. Example:
quick.c keeps one early exit in `owned`, because with one exit gcc leaves the
conversion loops scalar (5 vectorised loops became 1).

## Held Elsewhere

Rules the addon cannot judge here, held by another means
(`misra_register.HELD`); their findings are not counted.

| Rule | Lines | Held by |
| --- | --- | --- |
| 17.3 implicit declaration | all | Every build refuses one: `-Werror=implicit-function-declaration` in `build.FLAGS` and `CMakeLists.txt`. cppcheck reads no system header and knows no compiler builtin (`__atomic_*`, the Windows API, CPython's). |
| 1.4 emergent features | `_Alignas` | MISRA C:2023 admits `_Alignas` under Rules 8.15 to 8.17. The addon reads Amendment 2's list. The cores' 64-byte alignments are the cache line and the vector width. |
| 10.1, 10.4, 10.8, 11.3, 11.5, 14.4, 15.5 | a CPython or numpy macro | The macro's own expansion, the vendor's code read at our line: `Py_XDECREF`'s cast, `Py_TPFLAGS_DEFAULT`'s sign, the `return` inside `import_array` and `Py_VISIT`. |
| 10.4 operand types | a Boolean `&` or `\|` of comparisons | The addon weighs a comparison's left operand for the comparison itself; the deviation from 10.1 is above. |
| 9.3 partial initialisation | a line with no brace | `T at = *p;` initialises the whole object from one of its own type; the addon reads a brace list. |
| 10.8 composite cast | a constant macro's cast | MISRA counts no constant expression composite: `(double)INT32_MIN`. |
| 10.6, 10.7 | a conditional of constants; a shift's count | No composite operand in the first; a shift applies the integer promotions alone, never the usual arithmetic conversions. |
| 8.2 unnamed parameters | a named function pointer parameter | The pointer's own parameters are named too (`(*name)(...)`, `(*const *name)(...)`); the addon reads the declaration as unnamed. |
| 8.9 block scope | a file-scope `static` taken in an initialiser | A file-scope initialiser cannot take a block-scope object's address (`&native_adc1` in `hadc1`), while the addon counts function scopes alone. |
| 11.8 cast removing const | a line with no cast | The addon reads an element of a const struct's pointer array as pointing to const. |
| 11.4 integer to pointer | a CMSIS, HAL or LL peripheral's macro | The address cast lives in the vendor's device header (`VREFBUF`, `DMAMUX1_Channel*`, `__HAL_RCC_*`, `TEMPSENSOR_CAL*`, and local `#define` aliases expanding to them). |
| 21.1 reserved name | `#define _GNU_SOURCE` | A feature-test macro the C library names as its interface. |
| 7.3 lowercase `l` suffix | no literal with one | The addon's pattern lets hex letters open a literal without `0x`, so a name like `accel` or `fall` reads as one. A line holding no numeric literal with a lowercase `l` holds no finding. |

## How a Finding Is Fixed

As `ctrl/src` was (the first module held whole):

- **One exit (15.5):** a result held at the failure or rest value, the success
  value set as the last statement of its path. A `const bool` computed before
  the work held a register across the calls on the firmware.
- **The hot path first:** `if (expected) { hot } else { rare }`. gcc lays an
  early return out as unlikely, so a rare branch written first sends the hot
  path through a taken branch.
- **Precedence (12.1):** parentheses that follow the expression's own
  associativity exactly. A float's grouping is its bits; never regroup.
- **Ignored results (17.7):** `(void)memset(...)`.
- **One declarator a declaration (12.3).**
- **An essentially Boolean control (14.4):** `isnan(x) != 0`.
- **A file-scope static read by one function (8.9)** moves into that function:
  the same storage, the same code.
- **A parameter is never written (17.8):** a local holds the changed value.
- **A chained assignment (13.4)** is split, right to left.
- **No side effect in `&&`'s or `||`'s right operand (13.5).**
- **A finding the addon misreads** is shown with evidence and taken apart in
  `misra_register.HELD`, never worked around in the code.

## Performance

A change made for a rule keeps the code the compilers emit, or makes it
faster: `host/tools/dev/same_code.py --diff --path SOURCE` builds the source as
each build does, at the base and now, and weighs each function that moved by
its instructions. A firmware function may not grow on its hot path; one that
moved is reshaped (the hot path first) or its cost is stated. The robot's blind
runs keep their hashes (`host/tools/sim/pace.py stand walk --blind`).
