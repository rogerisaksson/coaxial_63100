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

- The firmware's flags are the toolchain file's (`TARGET_FLAGS`), the C
  standard CMakeLists sets, and Release's; the host's are `build.FAST`, the
  header it includes first too. Python's, numpy's and MuJoCo's headers are
  read: their types are what the essential-type rules weigh.
- cppcheck knows no compiler. The macros each compiler predefines under its
  flags (`gcc -dM -E`) are laid in a header cppcheck reads first, with gcc's
  own feature tests (`__has_attribute`, `__has_builtin`), which `-dM` never
  lists. Without them numpy's `npy_cpu.h` meets its `#error` and every glue
  source reads empty, and MuJoCo's `mjplugin.h` does the same.
- Each source is dumped in its own process and the addon run on the dump:
  `cppcheck --addon=misra` ran nothing, silently, on this desk's cppcheck.
- A line's count of a rule is the most any one read told: a header is read
  once by each source that includes it.
- A source cppcheck could not read whole (an `#error` met, a syntax it does not
  parse, an unknown macro) is a fault, never a clean file: `--write` refuses
  it, and the hook stops on it.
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

## Deviations

A rule the tree deviates from, where, and why (`misra.DEVIATED`). Each finding
is still counted and shown apart.

| Rule | Where | Why |
| --- | --- | --- |
| 8.14 `restrict` | everywhere | The cores' loops vectorise on it, and `test_vectorized` holds each loop's lanes per target. |
| 21.3 heap | `*/test/*` | A test harness's heap, built for the host, laid once a test, never in a pass. |

## Held Elsewhere

Rules the addon cannot judge here, held by another means (`misra.HELD`); their
findings are not counted.

| Rule | Lines | Held by |
| --- | --- | --- |
| 17.3 implicit declaration | all | Every build refuses one: `-Werror=implicit-function-declaration` in `build.FLAGS` and `CMakeLists.txt`. cppcheck reads no system header and knows no compiler builtin (`__atomic_*`, the Windows API, CPython's). |
| 1.4 emergent features | `_Alignas` | MISRA C:2023 admits `_Alignas` under Rules 8.15 to 8.17. The addon reads Amendment 2's list. The cores' 64-byte alignments are the cache line and the vector width. |
| 7.3 lowercase `l` suffix | no literal with one | The addon's pattern lets hex letters open a literal without `0x`, so a name like `accel` or `fall` reads as one. A line holding no numeric literal with a lowercase `l` holds no finding. |

## Performance

A change made for a rule keeps the code the compilers emit, or makes it
faster. The firmware images and each core's library are built before and after
and compared; a change whose code differs is timed against the one before.
