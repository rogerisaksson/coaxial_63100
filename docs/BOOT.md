# Bootloader

The bootloader is the only firmware a node keeps for good. The application
runs from RAM and comes from the master over Modbus RTU: every node of a
type, by broadcast, at power-up. Flash keeps a sealed copy for a power-up
with no master. An image is named by size and CRC; the versions an image
states say what a host may ask of it (docs/PROTOCOL_VERSIONS.md). On the
bench board over the ST-Link's port; 10 Mbit and a power cycle are open.

## Principle: the checksum is the gate

- An image is named by size and CRC-32, never by a version. `erase` offers
  one. A node whose RAM or store already holds the image keeps the copy:
  verified at once, nothing streamed.
- The store is flash, written only when `seal` asks to persist and the store
  holds another image; the seal word is programmed last, so a store
  interrupted anywhere holds nothing.
- Nothing runs unverified. At reset the bootloader recomputes the CRC over
  RAM (a warm reset) or over the store before copying the image, then jumps.
- The record is compared word by word with the record's sector; the sector
  is erased and programmed only when a word differs.

## Memory map (`boot.h`)

| Address | Size | What |
| --- | --- | --- |
| 0x08000000 | 128 K | bootloader (bank 1 sector 0), code runs from ITCM |
| 0x08020000 | 1792 K | store: seal word (`boot_seal_t`: 'SEAL', size, crc, type), then the image |
| 0x081E0000 | 128 K | calibration record (bank 2 sector 7) |
| 0x30000000 | 288 K | RUN: D2 SRAM1..3, where the application is linked and runs |

- The application fits: 229 K Debug, 214 K Release. The app uses no D2 SRAM
  otherwise. The bootloader enables the SRAM's clocks and leaves them on
  through the jump.
- Image: `boot_header_t` at +0x400 ('CXAP', size = linker `_app_size`,
  version, type). Valid = SP in DTCM, thumb reset vector inside RUN, magic
  and type match, size in range.
- The image's first word (8 vectors) is written last, on `seal`.
- Host side: `coaxial.devices.boot.image_of(elf)` cuts the image from the ELF's
  load segments. `store_of(image)` puts the seal word in front of the image.

## What a node knows

- Type: compiled in (`BOOT_BOARD`, a pin table a type): `coaxial_63100`
  and `coaxial_63020`, the same pins.
- Unique id: 96 bits at `UID_BASE`.
- Handed to the app in the **handover slot** (`boot_hand_t`, top 32 B of
  DTCM, NOLOAD in both linker scripts): unit, position, flags, the
  bootloader's own version (`BOOT_VERSION`, told in `state` too, MINOR 37)
  behind a word that says a bootloader wrote it (`BOOT_TOLD_MAGIC`: an older
  one wrote neither, and the byte is what RAM held), and the size and crc of
  the image verified. `Board_BootInit` applies unit id and
  termination. No magic (a debugger started the app) = unit 1, image unknown.
- The slot's identity (`boot_hand_over`): this run's assign; else what a warm
  slot holds; else unit 0, and the application's own unit 1 holds. Unit 247
  is a blank node in the bootloader, never an application.
- Unit id = position down the limb. The last node closes the 120 ohm
  termination (PE14).

## Reset

1. The supply, in the startup before RAM is written: PWR_CR3 as the
   application's (LDO), then ACTVOSRDY.
2. Pins, on HSI: six gate inputs, PA10, PB2, PE14 driven low (nothing
   floats, a dead crystal included).
3. Clocks: VOS1, HSE 25 MHz / 5 x 64 / 2 = 160 MHz, APB1 80 -> BRR 16 =
   exactly 10 Mbit. Registers only, no HAL. D2 SRAM clocks on.
4. USART2 + UART5 at 10 Mbit, USART3 (the ST-Link's port) at 115 200. All
   three serve Modbus; no text lines, since they would land inside frames.
5. The gate (`boot_ready`): RAM holding the image the slot names, or the
   store's sealed copy verified and copied. Ready and not asked to stay:
   listen 300 ms for `hold`, then jump. Otherwise wait for the master.
6. The jump, 20 ms after a `go` or at the window's end: the slot written,
   the USARTs reset, the clock tree back to HSI and VOS3, VTOR = RUN, then
   MSP and the reset vector off the image.

A blank node answers unit 247. Broadcasts are never answered; a user
function returns `MB_NO_REPLY` for a request not addressed to this uid. A
0x6E reply carries the fields alone, as the application's (`boot_pdu`).
Another device under 0x6E, or another user function code, answers 01 from a
node that holds a unit of its own; a blank node sends no exception
(`boot_sends`, `BOOT_VERSION` 1): every blank node on a segment hears
another's answer as a request, and an exception answered with an exception
never ends.

## Master sequence (`coaxial.devices.master.Master`)

```text
hold      broadcast once; a node in the 300 ms window stays
who       prefix search on uid; a collision (CRC or frame error) splits the
          prefix one bit deeper, 96 at most
assign    uid -> unit, position, terminate; unknown uid is named, not assigned
erase     one broadcast per type; RAM or store holding it: kept or copied
chunk     224 B each into RAM, 2 ms after the frame's last bit (t3.5)
missing   per node; re-send, three rounds (bitmap <= 165 B, one reply)
verify    per node
record    per node, 224 B pages
seal      per node, [persist]: the record's sector where a word differs, the
          first word, the store unless the store holds the image
go        broadcast
```

What a node is stands in one value, its state (`enter`, `BOOT_VERSION` 3), and
every op may come in every state: `verify` that says no takes a sealed node
back to erased, one that says yes takes nothing back; a `record` told after the
seal is owed one more; a `go` stands only while the node stays sealed, its 20 ms
included. `tests/walked_boot_kit.py` tells every op in every state a node comes
to, 2 570 states and 30 840 ops, and tells the stand-in's bootloader the same.

The bootloader works inside the receive path, so the master waits
(`coaxial.devices.boot`: ERASE_S, CHUNK_S, VERIFY_S, SEAL_S, PERSIST_S).
A chunk's frame is 232 B: 20.1 ms on the wire at 115 200, which the host
waits out. Measured on the ST-Link's port: 201 544 B, 900
chunks, 20.6 s; verify 0.28 s; seal with persist 2.6 s; `go` to the
application's answer 0.13 s. Estimate: ~2 s at 10 Mbit. The same image again
costs round trips only.

## The host's own build

`Coaxial63100.open()` on a real board compares `state`'s image with this
checkout's build: `$COAXIAL_IMAGE`, else `build/Release/coaxial_63100.elf`
(`baselines.PRESET`, the one rule for which preset an open means; Debug is the
emulator's, and stands in only where Release was never built). The build is the
latest only when the build's tree has nothing left to build: ninja's dry run,
0.05 s, is asked on every open of a real board, and a tree behind its sources
is refused with the command that builds it (`tools/target/current.py`; the
terminal runs it before a board's page).

Each node an open meets is told in its colour (`coaxial.devices.versions`) -
the verdict (docs/PROTOCOL_VERSIONS.md), no threshold of its own: green, the
very image this checkout builds; yellow, another image this host speaks to,
older, newer or another build; red, a protocol below `baselines.OLDEST` or of
another MAJOR. Every band shows this host, `HOST 1.7.0 2.37`, then each node,
`U1 1.7.0 2.37 B2` (bootloader 2), tinted; the readout lists them a row each.
Where a node is not green, no stage is armed (MOE read off the gates) and no
other session shares a board, one question asks for the whole chain - a page's
one board, or every node `coaxial.node.discover` found:

| Answer | Key | What it does |
| --- | --- | --- |
| yes | U, Enter's pick | loads this checkout's build onto each node behind, node by node, each read back, verified and sealed; stopped at the first that fails, the rest left as they were and said |
| later | L | the boards as they are, run by the host that matches them: this one where it speaks to every node, else the newest commit on HEAD's first-parent line that builds their image - the commit that built it where that line holds none - laid from git (`tools/target/hosts.py`) and run in this terminal's place, its build proven the board's image first |
| no | Q, Esc | leaves, the boards untouched |

A node's commit is found in the loads' record, the baselines' table, or by its
stamp - every build is stamped at its firmware's newest commit - over every
ref (`coaxial.devices.lineage`), each held to the versions that commit's own
files state. A chain no one host speaks to names the nodes that block it, and
later loads those first. A node whose commit is not known offers the update
alone, and says why. The hosts laid from git share one folder a machine beside
the loads' record: a worktree a commit, the python its lock asks - this one
where nothing it pins is off -, its image's size and CRC; the line names the
room they take, and `hosts.py --drop` gives it back. Run so, a host says
`HOST 1.6.0 2.36 FROM GIT af8f691d2` in yellow and asks nothing; one from
before that word is named in the window's title and in a line either side.

The baselines (`coaxial.devices.baselines.BASELINES`,
`tools/target/baselines.py` lists them):

| Baseline | Commit | Size, CRC | Why |
| --- | --- | --- | --- |
| 2.24 | 32b6288ea | 142408 B, e5ca6822 | the oldest: the last commit of the MINOR at which the bootloader went onto the bench board (f741fc6b9) |
| 2.36 | a92bf689c | 219176 B, d0156459 | the newest: the firmware as committed when the bench board's image was built |
| as-found | none | 219192 B, 23d34967 | the image the bench board held: 16 B longer than 2.36 builds, off a tree no commit holds |

A row with a commit is built on demand, its size and CRC pinned and built
twice alike. `as-found` is an identity only: kept where a board holds it,
never loadable. An answer may name its baseline, `baseline:2.24`: that one is
run against, loaded where the board holds another - which is how any released
image is put back. A baseline is an image proven to run behind this tree's
bootloader (`test_baselines.py`). The host speaks the protocol down to 2.19 by
the kept maps; no image older than 2.24 is offered, since no application
before f741fc6b9 ran behind the bench board's bootloader.

- The terminal asks on the boot capsule (`terminal.ui.asked`), setup's UPDATE
  box's family: Up and Down move the pick, Enter takes it, U, L, Q state theirs.
- Nobody at a terminal, a stage armed, a board shared: nothing asked, a line a
  node - its firmware, API, bootloader, colour, and how to update - and green
  and yellow opened as they stand, red refused. The answer may be stated:
  `COAXIAL_IMAGE_ANSWER=yes|later|no|baseline[:NAME]`,
  `Coaxial63100(own_image='yes')`, the terminal's `--image`; `--host COMMIT`
  runs that commit's host. Nothing is loaded while a stage is armed.
- An emulated node is the host's own: yes where nothing was stated.
- A port asked where nothing answers is said, never shown as a board: `nothing
  answered on COM4 - native:// stands in, an emulated board: its versions are
  its own, no board's`; its node is told at its own port, none at the port asked.

A load: `coaxial.devices.boot.load` sends `stay`, moves an RS485 port to the
bootloader's 10 Mbit, runs the master's sequence on the one node at unit 247
with the node's unit, position and flags given back, sends `go`, returns the
port to the application's rate, hands the ST-Link's port from the console the
port wakes as, and waits until the application names the new image's size and
CRC. An open's load (`owning._load`) makes two such passes, the store written
last: the first into RAM alone; then the board's version record is read back
and held to the firmware the image's header states and the protocol expected;
only then the second, which persists and streams nothing, the node saying it
lacks no chunk. Each load is recorded once the store holds it
(`coaxial.devices.loads`: when, port, unit, answer, route, the image replaced,
the image loaded), one file a machine, so any checkout can say what was on the
board before. The ST-Link's port costs ~22 s.

## What protects a load

There is one store and no second slot; until a load persists, the store is the
image before, and that is the way back.

| Where a load stops | What the node holds | What runs next |
| --- | --- | --- |
| while chunks stream | RAM torn, the store the image before | the next open finds the node waiting at the node's unit and puts the image before back out of the store, nothing streamed (`boot.resumed`), then asks as on any board; a reset does the same: the bootloader's CRC over RAM fails and the store's image is copied and run |
| after `stay`, before the master gave a unit | blank at 247, RAM the image before, the store too | the next open gives the unit, at position = unit with the termination open, and runs RAM's image again, nothing streamed (`boot.revived`), then asks as on any board |
| the new application answers other versions than its image states | RAM the new image, the store the image before | `boot.restore`: `stay`, the image before offered by size and CRC, copied out of the store, verified, `go` - nothing streamed, the open refused in words |
| the new application never answers | the same | a warm reset runs RAM's image again, whose CRC holds; a power cycle runs the store's. Said in the refusal; nothing here cycles the power |
| while the second pass persists | RAM the new image, verified and answered for; the store erased, its seal word programmed last | a node left sealed and never sent `go` is sent it by the next open; a warm reset runs RAM's image; a power cycle finds no seal and waits blank at unit 247 for a master |

The bootloader (sector 0) is written by no load, and jumps to nothing whose CRC
it has not recomputed: over RAM at a warm reset, over the store before the copy.
What the bootloader checks of an image is the stack pointer, reset vector,
magic, type and size, never a version. Held by `test_boot_core.py` (a torn
store, a power-up, the master dying), `test_board_image.py` (a wrong answer
undone out of the store, the store written once and last),
`test_boot_client.py` (a node a stopped load left at its unit: put back out of
its store, sent `go` where sealed, loaded where neither holds an image; one a
`stay` left blank run again; a bootloader told from silence before a
fallback) and
`test_baselines.py` on Renode (a load cut at half its chunks, a reset on it
running the store's image, the next open putting the image before back, the
next load taken whole).

## Routes

Each ends with the image asked for on the board, verified by size and CRC and
reporting the expected versions - or says what the route cannot do.

| Route | How | Cannot |
| --- | --- | --- |
| the ST-Link's virtual COM port, through the bootloader | an open's answer; `boot.load` at 115 200 | - |
| RS485, Modbus RTU, through the bootloader | the same on the bus's port at 10 Mbit: `stay` goes to one unit, which alone answers at 247; the bus's other units keep running at the application's rate and hear nothing they can frame | load two units at once on a running bus: one at a time |
| a bus of blank nodes | `tools/target/flash_nodes.py`, the master's sequence: told apart by uid at once, one stream a type | behind a bootloader that tells no version (sector 0 flashed before `BOOT_VERSION` 1), tell two blank nodes apart at once: each answered another's answer at 247 with an exception, and the exceptions never ended - on Renode a prefix search over two isolated neither. One blank node on a segment at a time there, or the bootloader flashed over SWD first |
| SWD, the ST-Link | `cflash`, `tools/target/build_and_flash.py`: the store's seal read, the sealed store programmed behind this build's bootloader, read back by the programmer, the handover slot cleared, started; recorded with the image the seal named before | read the versions the board reports - the next open holds them. Rolls back by flashing a baseline's ELF (`--elf .cache/baselines/<commit>/coaxial_63100.elf`), recorded as that baseline |
| USB, a device of the board's own | none: the firmware starts the OTG_FS core and carries no device class, so the board enumerates nothing | everything |

Exceptions to the question:

- No build at hand: nothing is compared.
- Image (0, 0), meaning a debugger started the app: left alone.
- The board shared with other sessions: a load is refused in words, their
  number said, never reset; `baseline` on a board holding one and `no` need no
  reset and are not refused.
- `own_image=False` turns the step off.
- No application at the unit: the port is asked for a bootloader before any
  fallback (a port named alone; none named, `ports.in_bootloader`: this
  desk's, then the debug probes'; `BootloaderError` names the port). A board
  that answers there is one to recover, never an absent one: a node a stopped
  load left at the unit, or a `stay` left blank at 247 with an image still
  named, runs that image again and is asked about as any board; a blank node
  that names none is loaded as the unit, at position = unit (the emulator's
  `emulator://?nodes=1&boot=1`). Silence alone falls back.

## Application side

- `stay` (dev 11 op 12): reply, wait 50 ms, write STAY, reset.
  `state` (op 10) answers sealed/valid, the handed-over identity and the
  image's size and crc (MINOR 19). The other ops are refused in words
  (`cmd_boot.c`).
- `Board_Early()` (main.c `USER CODE BEGIN 1`) sets VTOR to 0x30000000 and
  copies ITCM.

## Store and tools

```text
store/nodes.json                  {uid: {bus, position, type}}
store/images/<type>.bin
store/records/<bus>/<position>.record
```

- `tools/target/flash_nodes.py --store DIR --port COMx --bus LL [--persist]`
  runs the master; `--persist` has each store keep the image.
  `--place UID BUS POS TYPE` writes a row; `--simulated` uses four stand-in
  nodes.
- `build_and_flash.py` programs the app's sealed store over SWD (`.store.bin`
  at 0x08020000) and zeroes the handover slot's magic, so the start is a
  power-up's and the store runs; refused unless sector 0 holds this build's
  bootloader, every byte, read back over SWD with no reset and compared
  whole. `--boot` flashes the bootloader first.
- `tools/target/baselines.py --build NAME` builds a baseline's image from the
  baseline's commit in a scratch worktree (24 s), the compiler's clock at the
  newest commit of the firmware's sources there, as every build's, and keeps
  the ELF under `.cache/baselines/<commit>/`: what a `baseline` answer loads.
  No argument: the table, and which are built here; `--loads`: the record of
  every load, a line each.
- `tools/target/current.py` asks each tree's ninja whether the images are
  behind the sources and builds Debug, then Release, where behind; git's
  post-merge, post-rewrite and post-checkout hooks run the check, so the
  build `open()` loads matches the sources.

## Tests

- `test_boot_core.py`: the C core on byte-array flash and RAM via gcc and
  ctypes: the store, a warm reset, a power cycle, a torn store, the slot's
  identity.
- `test_boot_client.py`: the host's own `Boot` client byte for byte through
  `boot_pdu`, a running node reloaded through `load`, the front door's step.
- `test_board_image.py`: the image question on the same core: its cases, each
  answer's effect, the default, the refusals, the record, the terminal's keys.
- `test_baselines.py`: the current host against each baseline's image on
  Renode, a group a baseline: loaded onto a blank node, the read-only core and
  the pages' opens in the baseline's terms, the current build on a yes, the
  baseline put back; a load cut at half its chunks, the node put back by the
  next open, and the next load taken whole; two nodes on one bus powered up one
  at a time, one reloaded by the question's yes, the other undisturbed; two
  blank nodes at once told apart by their uids and loaded in one stream; a
  sealed store laid as a programmer lays one over SWD - this build's, a
  baseline's, an image no table knows - and the part started.
- `test_boot.py`: the master against `SimulatedBoot` / `SimulatedSegment`,
  persist, the image cut from an ELF, `current.py`'s dry run and the hooks
  that run the check.
- `test_protocol_doc.py` holds PROTOCOL.md's device 11 table to both servers,
  `cmd_boot.c` and `boot_core.c`.

## Open (bench)

10 Mbit on the bench adapter; a power cycle (PWR_CR3 on a fresh supply, the
store alone, unit 1); D2 SRAM execution speed against flash; what a real
collision looks like. Measured on the bench board: a store write erases a
128 KB sector in 1.0 s and programs 3.2 us a byte (two sectors and 142424 B
in 2.463 s), the bound each flash operation waits at most (`FLASH_OP_MS`)
set between that sector's characterized maximum and the host's persist. The
bench board's sector 0 holds a `BOOT_VERSION` 1 bootloader until this one is
flashed over SWD: `state` then tells `boot` 3.

The routes on the bench board, when the board is free:

```text
.\system_terminal.ps1 imu                                  the question: U, L, Q, Enter the pick
.\system_terminal.ps1 imu --image baseline:2.36 --frames 1  stated: the newest baseline, loaded or kept
.\system_terminal.ps1 imu --image yes --frames 1            stated: this checkout's build
python -X utf8 host/tools/target/baselines.py --loads      what each load replaced
cflash                                                     SWD: this checkout's build, the store's seal read first
python -X utf8 host/tools/target/build_and_flash.py --flash-only --elf .cache/baselines/a92bf689c/coaxial_63100.elf
```
