# Findings: emulation

Renode, native:// and CI: the emulated image, its peripherals, its speed. The
board's findings: [FINDINGS](../FINDINGS.md).

## Renode's speed

- Under the drive: 3.8-4.5 wall s a board s; 110 M guest instructions a board
  s at ~33 ns each; Debug and Release alike. The CPU thread's RIP sampled:
  translated code 41 %, coreclr's crossings 17 %, the FPU's lazy state saved
  at each interrupt 9 %, dispatch 7.5 %, softfloat 5 %, the plant 3 %; the
  models' pacing a fifth at most. The M7 runs translate-arm-experimental,
  1.17.0 the latest release: the tty defaults to native://, Renode stays the
  proof.
- The image's MPU: tlib keeps no TLB entry for a page inside an enabled region
  whose subregion is disabled and walks the MPU on every access there; CubeMX's
  4 GB region (SRD 0x87) spans ITCM, DTCM and D2 SRAM. The region's enable
  masked on the bus: idle 8.2 -> 1.4 wall s a virtual s at 100 MIPS, 23 -> 5.2
  at 475; the drive 43-62 -> 18-22; 8 idle boards in one Renode 37-49 -> 390 M
  instructions a wall second. On in the suites only.
  + Under the drive half is the A1335 loop (20 -> 10.7 held): 128 k packets a
    virtual second, ~45 register accesses each, its 1 us settles spinning on
    CYCCNT; the quantum no factor there.
  + Renode on this laptop: 1 200 M ALU instructions a wall second; a GPIO
    read 0.66 us; a BSRR write 1.4 us; a DWT read 1.3 us (board/emu's 0.56).
  + Renode's TIM1 raised an event every update, 3.5 wall s a virtual s at 100
    MIPS; board/emu's counts lazily (9.4 -> 5.9) at the tree's 237.5 MHz
    where Renode's ran 250. The core runs 100 MIPS until an ADC waits on
    TRGO2, then the part's 475.
- MPU on, under the drive: 43-62 wall s a virtual s at 475 MIPS, the plant's
  step 4.5 us of it; TIM1's compares written every period rescheduled its
  timer (64-76 before). A page reading in its draw waited a round trip a
  frame: on a Feed the attitude page draws 10 fps (5.6), the rotor observer
  7.7 (0.3), capture 120 frames in 35 s (536).
- The A1335 by DMA, its read stepped from main() without a spin: the drive 20
  -> 17 wall s a virtual s (the angle loop 9 -> 6). main() in WFI with AFE_ON
  low and MOE clear: idle at 475 MIPS 5.2 -> 1.0, real time. Renode takes
  `WfiAsNop` only after `ClearTranslationCache` and restarts
  `ExecutedInstructions` on a reset; FastDWT anchors on the CPU's TimeHandle
  at the first read after a wake. Asleep, Renode's load reads 1: the host waits
  by the awake scale, and a socket:// rig without it gave up on replies.
- The drive at 50 kHz costs a period 3 interrupts (Renode: 3.7 us an entry and
  exit, 4.8 with FPU state), ~30 register accesses (0.9 us each on board/emu's
  models) and ~2 950 instructions at -O0:
  + Floor with the handlers whole: ~2 wall s a virtual s.
  + main() skipped to 0.5 us short of each timer event: 16.5 -> 6.
  + Board_PwmReady and ARR kept once read, ADC3's injected end without HAL's
    walk: 6 -> 2.5, 50 000 updates a virtual second, no overrun.
  + Changing MIPS inside a Renode round lost a third of the periods; SkipTime
    keeps its accounting. CYCCNT and TIM1's count run on one virtual clock:
    instructions, sleeps and skips.
  + The Release image ran 7: its main() polls more registers a slice.
- The drive's triples straight into the compares (RCR 1 while it owns them,
  unskewed): no TIM1 update interrupt, 1 interrupt and ~18 register accesses a
  period. A/B alternating on one quiet laptop: 4.8-5.7 -> 3.0-3.5 wall s a
  virtual s; the same image read 2.5 hours earlier, so only alternated runs
  compare.
- The cost is register accesses and interrupts, not models: 1.24
  M accesses a virtual second idle at 0.9 us each, 17 a period under the drive
  at Renode's floor.
  + Cut a pass: HAL_RCC_GetSysClockFreq's 7 RCC reads (the IMU's poll),
    AFE_ON's 3 IDR reads (a shadow); the idle core at 50 MIPS, the quantum 0.5
    ms. Idle with the AFE on 2.8 -> 1.0 wall s a virtual s, real time.
  + The STO chain: a step an edge cost 3.4 us, 50 000 a virtual second; now
    batched at 1 kHz with the edges' instants. The drive's ISR counted as the
    chain's time put the keepalive 46 us apart and the observer's slice 850 us
    (the part: 9 and 190), so the chain's clock is main()'s instructions
    stretched by the interrupts' share. The slice broke the hold's regime every
    100 ms and the chain never held, so a longer gap in a held regime runs from
    the held state and the hold resumes: 195 -> 40 ms a virtual s, the drive
    3.1 -> 2.65.
  + Nothing from SyncPCEveryInstructionDisabled or -O2 on the sample path's
    board files.
- The ISR called newlib's cosf and sinf ten times and atan2f four times a
  period (the observer: the PLL's angle twice over, the lead, the blend's two
  angles) and lrintf seven. drive_sincos, an atan2 polynomial (1.7e-6 rad) and
  an add-and-truncate: the ISR 1 876 -> 1 445 cycles a period, 123 -> 99 M
  instructions a virtual s. The wall barely moved, 3.0 -> 2.95: a period's 57
  us are its 17 register accesses (~1.3 us each on Renode's IO path), the
  exception (4.5), the plant's step and the conversions (3.5) and the
  instructions (~10); the skip 0.6; no translation flushes (~1 000 blocks a
  virtual s). Real time under the drive is out of the emulator's reach as the
  firmware stands: every access is the ISR's own.
- A script killed by `timeout` left its Renode spinning 4 h, skewing every
  measure since; each Renode now sits in a job that dies with its Python.

## Peripheral models

| Renode as shipped | Effect | board/emu's model |
| --- | --- | --- |
| STM32H7_ADC: 19 inputs (a conversion on 19, Vgate, throws inside Renode); ADC2's registers dropped at +0x100 | - | its own ADCs; conformance 110/110, 420 MB, 47 s |
| the terminal hands a TCP chunk over at once | a 257 B ADU overran the 256 B ring | the console paced at its baud |
| H7 RCC assumes an 8 MHz HSE (the board's 25) | SysTick at 0.32 of the clock set | - |
| DWT counted a fixed 475 MHz | the bootloader's (160 MHz) t1.5 253 us; a chunk split across a 0.5 ms quantum lost, 47 % of the stream | the DWT counts the core's clock; the adapter keeps t3.5 + 0.25 ms between host frames: none lost |
| ADC keeps no JEXTSEL or JEXTEN in JSQR | HAL's InjectedStart refused; seven papers stopped at "an injected group would not start" | the injected group converted on TRGO2 (MMS2 1000, OC5REF): 6 032 triples in 2 s, no overrun |
| USARTs on a fixed 125 MHz | USART3's BRR 1031 at 121 241 baud against the part's 115 179 (PCLK1 118.75 MHz, coaxial_63100.ioc); an OVER8 BRR read raw: the bootloader's 0x10 at 14.8 Mbit against 10 (its PCLK1 80 MHz) | the rate from the RCC and BRR (UART_Rate.cs) |
| monitor tokenizer takes no exponent | `2e-05` in a world's line and Renode exited | - |
| `%APPDATA%\renode\history` rewritten after every monitor command | a body's five processes, each asked its load every 0.5 s, collided; a limb exited on an IOException | each process has its own `--config` and history; the humanoid idle, 20 boards: 2.4-2.6 wall s a virtual s |
| a peripheral's C# compile error printed on its console only | the emulator "did not answer", the rig fell back to the stand-in | - |

- Wall s a virtual s at 475 MIPS: app 28, bootloader 10. At Renode's 100 MIPS
  the drive's ISR outran its period; the emulator runs the part's 475.
- Conformance on `emulator://` on a Threadripper 1950X: 110/110 at 100 MIPS,
  109 at 200, 107 at 475. The three after the 257 B ADU go unanswered: the
  master's waits are wall seconds, unscaled by the port's `time_scale`.
- The emulated A1335s answered bare twelve bits and Clevel/Cinj read 0: now
  the part's register identifiers (ANG 5, TSEN F, FIELD E, the stand-in's from
  the bench) and the unmodified board's 0.06 / 0.77 V.

## Link and CI

- emulator:// loads build/Debug: a Debug image older than the host's last
  firmware commit answered with checksum failures. Rebuild after pulling.
- CI's FC05 after the 257-byte ADU: the console's line queued the host's next
  frame behind the ADU's tail. After the burst Renode ran at 0.1 of real time
  (0.18 s wall, 18 ms virtual, the ADU 21 ms on the wire) and FC05 joined it:
  counters +2 messages, 1 error, no exception. The line starts a host frame
  t3.5 and 0.25 ms after the last byte, as the limb's adapter did (HostLine):
  answered 1.4 ms virtual behind the ADU.
- The 10 Mbit bus echo ran the app's port at its record's 115 200 (the
  firmware refuses a `link_baud` past 921 600) behind a 10 Mbit adapter, and
  Renode passed every byte. The transceivers decode by rate now, 2.6 % at
  OVER8: that pairing opens nothing and logs `garbles`; the test runs the
  record's rate.
- CI's lost echo, 1 of 50 with two framing errors past the open's, at either
  rate and never here: a write reached Renode in pieces 1.0 and 1.5 ms apart,
  two and three quanta, and the adapter began the second as a frame. No
  request comes that soon (each waits on its predecessor's reply), but the
  boot's broadcast chunks come 2 ms apart: no threshold between. The sockets
  take a write as a frame, its length ahead of it (`frames://`), put on the
  line whole once all of it has come.
- CI's runner ran the emulated board slower than the scale the host slept by:
  the STO test's 0.05 board s settle ended before the chain had let go, BIF
  stayed latched through the clear, and the Release image's board group ran
  past 240 s. An emulated board's sleep reads its virtual clock as it goes; a
  group has 480 s.
- CI's firmware job exited on `DllNotFoundException` for `world_emu_<pid>.so`:
  Linux does not lock loaded libraries, so another group's sweep unlinked it
  before Renode loaded it. `tools.emu.world.sweep` now removes only ended PIDs.
- With `proven_dispatch` the host skipped t3.5 after any proven request: the
  addressed board closes a frame on its CRC, the rest of a limb on the
  silence, so a frame for another unit ran into the last and went unanswered.
  The gap is skipped for the same unit only. Rigs on one URL bus share one
  Transport until the last closes, keeping t3.5 and the bus lock across
  the bus's rigs.
- The thermal observer's borrow of AFE_ON (0.5 s every 30 s) took test_wire's
  AFE-off scan once the idle board kept real time: the test holds sampling off.
- The A1335 and the BNO085 paused for that borrow with the host holding AFE_ON
  beside it: the host's angle and IMU dropped 0.5 s every 30 s
  (test_emulator's angle read, None). They pause when the observer holds the
  rail alone, `Board_PowerAlone`.
- A UART character set the core to 475 MIPS for 100 us and stopped the skip:
  every emulator ran 475 from its first byte, Renode's 100 too, and FC05
  behind the 257-byte ADU answered 0.59 s wall where 0.15 - conformance
  107-108 of 110 under load. The pace is the plant's alone again (0.16 s): the
  RX ISR stamps a character in tens of instructions, 4 300 at 50 MIPS.
- Renode's UARTHub stamps a character with the time of the thread sending it,
  and a limb's timers run on whichever node's CPU thread completes the quantum
  (node1's on node2's, 249 of 252): the adapter's characters, stamped on two
  clocks, reached node1 as `07 08 0D 0E 09 0A 0B 0C`, and a limb of two
  answered 13 echoes of 40. `RS485_Bus` is one medium, its characters heard in
  the order put: two nodes 40 of 40 in 62 s, three 51 of 51 in 81 s. A
  character time on the bus (10 bits at the UART's rate) ran on the other
  node's thread and lost every reply. Heard at sync points, a reply spanning
  two quanta reached discovery with a quantum's wall time inside it and
  failed its CRC: the adapter hands the host a frame once the line has been
  quiet t3.5 on its clock (`TimeSourceBase.SyncHook`).
- From another node's thread a CPU's sync and skip are refused - 24 000 lines
  a node in a paper, the plant's skip lost: there, at the quantum's barrier,
  the handle stands synced and the skip waits for its own thread. Renode's
  SPI and DMA warn of their unmodelled flag clears at every A1335 and BNO085
  transfer: a limb's log 2.2-3.2 GB in one paper, 20 MB at error level.
- A `frames://` socket waits on its emulator's clock
  (`protocol_frames.CLOCKS`), as `emulator://` does.
- An unworlded emulator left `NtcCelsius` at 25.0 C (the 10k/10k divider's
  exact Vref/2 blind spot) while `afe_mid` divided by 65535 (rounding to 32769).
  With AFE-on WFI at real time, `Board_ThermalPoll` drew one RNG step between
  conformance reads, stepping seed 63100 across four straight 32769 codes.
  `afe_mid` now uses 0.5 * Vref (exact 32768) and an unworlded board sits at
  passive idle (`world.IDLE_NTC_C` from `world.toml` and `BOARD_CAL_RISE_K`).
- All 12 non-`machines` papers pass `--compare` (0 errors): `drive.c` scales
  BEMF PLL by `w` and clamps `omega_hat` (`2*vmax/lambda`); `board_thermal.c`
  reads `Board_DriveModelMeanSquare` on model source; `commission.py` keeps
  `gain_ppm` span and backs off `flux()`; `enable()` always claims host AFE and
  `settled()` waits for `READING`.

## Pages

- The attitude page stood 5 s at a time: the front page's link watcher, alive
  in the same process, opened a session on native:// every 30 s mid-request.
  Asked once now.
- The attitude page froze on native://, 3 reads in 80 frames: a ctypes call a
  board millisecond, each waiting on the drawing for the interpreter, held the
  board to 21 %; one call a burst (native_lockstep): 100 %, 72.
- Entering `coaxial` through `coaxial.comm.session`, `rig` took
  `EMULATOR_URL` off a half-built session: six pages threw on the emulator,
  the suite green. `sessionmod.EMULATOR_URL` at call time.
- A view drawing faster than the board answers repeats a reading: 24 of 60
  frames on the emulator, the freshness note flickering live/stale every other
  frame. Staleness is elapsed stillness now, not one repeated frame.
- The attitude's tumble turned 140 and 280 deg/s on the emulator and native
  (2.56 s); the stand-in stepped it a read, a turn in 1.28 s at 200 reads/s.
  25.6 s on the clock: 31 deg/s.
- The attitude page on Renode: a read 16.4 ms at the median (native 14.4),
  the Feed's 20 a second met; the board awake with AFE_ON up - `Board_StoIdle`
  WFIs only with it low and MOE clear - runs 1.9-2.8 wall s a virtual s (1.45
  idle), so the part's 10 ms reports and its tumble come at 0.4 of real time,
  52 rotation vectors a second where native gives 100; the IMU loop held
  changes nothing (2.1-2.4), the angle loop held 1.34: the A1335 read back
  to back (FINDINGS, A1335). Paced to 1 kHz with the drive off: 1.48, 78
  vectors a second, a read 12 ms. The floor is main() spinning for the
  keepalive, 200 kHz of BSRR writes at 1.4 us each (HARDWARE.md: AFE_ON keeps
  it pumping for the interlock's read). The REPORT box says the clock's pace.
  + A 66.7 kHz TIM7 ISR with WFI ran 4.46-6.02 wall s/virtual s on Renode. A
    finite non-circular TIM7 -> DMAMUX1 -> DMA1_Stream2 -> GPIOA->BSRR burst
    (1024 words at 200 kHz, 5.12 ms lease renewed at 768 left for both AFE_ON
    and MOE) with lazy `Coaxial63100_TIM7.cs` and `Board_StoIdle()` WFI brings
    AFE-on idle and orient to 1.000 wall s/virtual s (100.0 vectors/s; mpu=True
    4.54 -> 1.000 idle, 5.88 -> 1.42 orient), holding Clevel 2.86 V, Cinj 3.30
    V, +15V7 14.9 V, worst_gap 5.0 us, across `Board_ImuDrain()` delays.
  + Real-time Renode hit 35-200 ms Windows loopback TCP splits on
    `ServerSocketTerminal` (1-byte Nagle writes). `HostSocket` (`UART_Line.cs`,
    batched + `TCP_NODELAY`) and `protocol_frames.py` `TCP_NODELAY` remove them.
- native:// had no console: after 0x48 gave the line back a board went silent
  for every later session in the process, the tty's next page on the
  stand-in. The fake board takes 'm' again.

## native://

- board_pwm.c, board_sync.c, board_adc.c and board_drive.c built for this host
  over board/native's TIM1, ADCs and AFE: the drive 1 virtual s in
  0.048 wall s flat out; paced, 1.000, 50 000 updates a wall second, no
  overrun; conformance 96/96 over it. The pacer at Windows' 15.6 ms timer and
  5 ms a wake ran a third of real time: timeBeginPeriod(1), caught up whole
  each wake. The host's `-Wconversion` found three narrowings in board_pwm.c
  and board_sync.c the target's flags pass.
- The whole board layer (power, STO, A1335 by DMA, BNO085 over SHTP, the
  drive): 1 virtual s in 0.055 wall s a board. The humanoid, 20 boards on 5
  buses, every drive holding: each limb 1.0000 virtual s a wall s, 50 000
  triples a virtual s a board, no overrun, 2.05-2.28 of 16 cores.
- test_native looked at the world's thermometers twice after the board's
  sample: its die rising 0.5-1.5 K a board second (ten thermal), a read fell
  0.046 K inside its 0.2 K in 20 runs here and 0.014 outside on CI's runner.
  The looks round the sample, two thermal seconds apart: 0.139 K inside.
- Where nothing answers on a serial port and a host C compiler is on PATH,
  `open_session` falls back to `native://` (`fallback_url()`), and rigs opened
  on the same URL bus share one refcounted `Transport` until the last rig
  disconnects.
- CI's 3.12 runner heard silence from the dyno's board in test_native_heat
  (calibration's read, 63 s in), once in 40 runs: a reply's 0.5 s was the
  wall's. A limb's load (wall s a board s, `Limb.load`) is now the
  transport's time scale, as Renode's is: 2.02-2.18 with its steps slowed to
  half real time, 1.00 keeping up.
- The load is read between transactions: a board falling behind mid-wait went
  unheard (CI's 3.14 runner, test_native_heat's world mounted anew). A reply's
  start waits its budget on the wall and on the board's own clock
  (`host_clock`), the wall's no more than 30 times it (`Transport.STALL_X`):
  held 1.5 s behind the wall after a request a native board was heard at 1.51 s
  where silence at 0.51. On the board's clock alone Renode's, carried ahead
  between reads, ended waits early and test_emulator read a late reply into the
  next.
- SET_CLOCK at the dyno board's open (`Coaxial63100._in_its_world`) went
  unanswered on CI's 3.12 in 2 gates of 4, both with an ortho shard hung in
  `Apart.close` in the same gate; in none of the 8 gates after that close was
  fixed, of 30 opens alone (2-5 ms to a reply's first byte) or of 3 suite runs.
- A frame heard cost an idle board 12 ms of the STO chain's 1 us substeps:
  main() out of WFI for the frame (the addressed board 0.5 ms, the rest t3.5
  longer), PA10 pumped at the pass's 20 us, and the chain took the pump for a
  regime of its own, two 5 ms windows settled in it and two more out of it.
  A transaction 18, 41 and 77-85 ms of the wall on 1, 2 and 4 boards (the
  wire's 10), the pacer holding the lock through the substeps. The pump off a
  held regime's either way is a disturbance run from the state (world_sto.c,
  HOLD_AWAY): held again 3 ms after the frame; 9, 13 and 32 ms. Returning early
  from `Board_StoKeepalive` while `AFE_ON` is low and `MOE` is clear keeps PA10
  quiet on idle bystanders and holds 1, 2 and 4 boards flat at 8.9-9.1 ms wire
  time (test_native_body).
- The robot's body wired to `native://` (`tools.cores.native_body`,
  `World.wire_native`, `worker.session(tier='native')`, `modes.TIERS`): 21
  independent STM32H753 `native_board` libraries across the five extremity
  buses (`edge.LIMBS`) with parallel ankle mixing, pelvis IMU piping into the
  axis board's BNO085, 50 kHz TIM1 SVPWM + ADC1-3 FOC current regulation,
  20-node thermal truth and 10 Mbit/s CRC-16 Modbus RTU `0x6E` setpoint frames
  per 1 ms pass (`native_body_limb_tick`). Over 12 s of walking gait: 2.83 m
  forward, 2.38 deg tilt, 0 falls, 252 000 CRC-16 frames, 0 comm errors, 0
  overruns, 0 faults (0.55x RT); cutting the master STO pilot trips all 21
  hardware breaks without bypass (test_native_body).

## Heat

- The emulated heat was one lumped node, the MCU die 8 K over it; the
  observer's model puts 0.666 W through 22.5 + 40.5 K/W, 42 K. Both dies read
  colder than modelled and the NTC's inversion (x12 at 30 s, x27 at 2 s) threw
  the V patch to 5 C. The plant runs thermal.c's network as truth
  (world_heat.c): the NTC within 0.25 K under the demo's 30 A, driver U 26-100
  C. The rotor page on native: STABLE at 311 s; TH OBS 95 % is
  the laminate's capacity, sigma 0.125 of its 0.10.
- One heat clock for every world but the bench:
  `coaxial.model.thermal.HASTE` 10 on the stand-in, the plant and the emulated
  observer (thermal op 13), a step 0.1 thermal s at any clock. On a 100 ms wall
  poll the clamp lagged a leg's 1.4 s and the derate cycled 0.12-0.9. A plant
  hasted from power-on ran the MCU's node a kelvin ahead of an observer set at
  the open, and the dies' anchor dragged the legs 1-6 K: the rig sets both at
  once. THERMAL OBSERVER's load is the demo motor's 30 A rms on both, 12 s on,
  24 off; the MCU's die reads in the off phase. `tools/dev/ab.py`, the page's
  reads over the same board seconds: 67 faults against the stand-in to 3 on
  native.
- The airspeed is one input: `thermal_load_t` carries it and the
  core folds it once into the wash (`thermal_air_rpm` on the cfg's), for the
  board's observer and the world's truth alike; native's and Renode's plants
  fly in the host's, the world's heat step taking the whole load.

## Papers on the stand-in against the emulator

`make_notebooks.py --compare`:

- A software-clocked task gave no record while a drive held the converters:
  the meter reads the latched triple's phases, as it did the link and the NTC.
- A record's codes were trimmed on the board and again on the host (a phase at
  rest read -8.8 A): once now, at the source; the TIM1 clock's too.
- The host's tare wrote a trimmed burst's mean as the whole offset, a second
  tare undoing the first (-51 A after one on the stand-in's offsets): folded
  into the offset now.
- The host dropped MINOR 7's sensor rows from the layout.
- Commissioning, the ring test and the machine's arming waited on the wall's
  clock: the emulated flux spin never reached 300 rad/s (lambda 0.00069
  against 0.00546 V.s).
- The stand-in's link gave t1.5/t3.5 as 1750/4083, not the part's cycles, and
  the console's frames on all three ports.
- `motion` and `applications` lay J, damping and the load through
  `drive.model` on the emulated plant (`emu_world_model`, `emu_plant_reset`):
  the rotor bare or as asked, not the demo flywheel. The applications paper's
  servo and velocity cells trip the emulator at overcurrent, a cell further or
  nearer run to run (2 of 2, the night's tree as now); the motion paper's stop
  ramp through the sensorless crossover trips the stand-in, 2 runs of 4 before
  the night and 4 of 4 now.
- The machines paper's humanoid and crafts over the emulated body's boards
  meet its world's links under gravity: the waist on its stop unringing at 2
  A, the pelvis spun as a quad's rotor at overcurrent. On the stand-in, done in
  4.2, 8.7 and 2.3 s.
- One request's bit flipped on a limb of three (`Serial.burst`, 24 echoes): that
  echo alone unanswered (NoReplyError), the next answered; the nodes counted
  +7 +5 +3 and +3 +5 +1 comm errors for one, +7 +3 +9 and +9 +3 +5 for three
  in a row, against +0 +0 +0 in a clean run.
- Root cause in `comms/src/link.c`: `link_poll()` called `pump()` even when
  `take()` drained zero bytes, so `modbus_rtu_tick()` saw quiet gaps after a
  corrupt frame as fresh framing resets on every idle bystander. Returning a
  `bool` from `take()` and calling `pump()` only when bytes arrive holds the
  3-node Renode limb at +1 +1 +1 per corrupt frame (`test_buses.py`).
- Bus errors in `terminal.boards` and `terminal.views.humanoid_column` split
  CRC refusals (`crc_err`), timed-out or refused writes (`write_lost`), and
  refused arms (`arm_refused`) across `modbus` and `refused` rows so none
  reads as a drive overcurrent or knock trip.
- Since: 5 runs of 5 the applications paper trips the emulator - the lane's
  stop once, the two joints' poses four times.
