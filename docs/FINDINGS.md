# Findings

Measured on the bench and settled, one entry each. The record before
430b91f: `git show 430b91f:docs/FINDINGS.md`. Subjects off the board: the
table under [Subjects](#subjects).

## AFE and ADC

- AFE_ON (PB2) powers the ADC reference, the BNO085 and the A1335. Off: every
  channel reads exact mid-scale, the NTC exactly 25.00 C.
- PE15 follows AFE_ON inverted; reads as a fault with the AFE on. Cause open.
- Converters calibrated at boot with AFE_ON low, without their reference:
  CALFACT 0, no linearity words. Every single-ended code ~1000 high (a dead
  Vgate 1049; NTC +1.9 K at 35 C; MCU die +20 K; the DC link's -32 418 ppm
  the same offset), a wide code 70 below every 512. Fix: the rail up 100 ms
  first (the link within noise 25 ms after the rail): CALFACT 989-1068,
  one count boot to boot, no wide code. Phase zeros moved 448-539 codes, 3 A:
  every board re-zeroed.
- Self test's image CRC over 0x08000000-`_etext`: bus fault at 0x08200000 since
  the image runs from D2 SRAM; taken from the vector table now. The self test's
  PCSEL count included the injected group's rank 2; the group arms on a cleared
  PCSEL and the self test counts the group's three.
- HAL only ORs PCSEL: ADC3 PCSEL read 0xC03, four channels live. Every read
  path clears PCSEL.
- Phase noise floor, AFE on: 0.35-0.41 A rms per phase.
- A suite borrowing the AFE rail flips another suite's AFE row, ~1 run in 3.
- MCU die through `__LL_ADC_CALC_TEMPERATURE`: whole degrees, under an
  identification with a 0.1 K floor. Factory points in float: 0.01 K.

## Link

- IMU cargo (276 B at 1.48 MHz = 1.5 ms) blocking the poll lost 0.45 % of
  USART3 frames (7 of 1393). Fix: no polling mid-frame.
- Serving a 229-byte DAQ reply (19.9 ms) cut acquisition 477 -> 133 rec/s.
- CubeMX left USART2/UART5 at 9 216 000 baud; baud in the record since
  CAL_VERSION 9.
- Write-class transaction 46.6 ms: t3.5 1.75 ms, `serial.timeout` assignment
  3.25 ms each (x3), QUIET_TIME 20 ms. Now ~13 ms; sized ACK replies stop on
  the last byte.
- A compare write lands in ~15 ms (~800 PWM periods); a link-timed 100 ms
  hold is 93-108 ms. Counted hold (MINOR 8): 500 periods = 10.000 ms.
- Stopping a reply on a valid CRC: a 20-byte prefix passes 1 in 4096.
  Rejected.
- Windows refuses a second open of a held port; every probe then reads
  silent. Ask the session holding the port.
- `close()` disarmed a running stage when a second session asked a question:
  the broker exists for a second session (open 0.05 s vs 5.85 s).
- RS485 was pumped only with the console in binary mode: main() polled the
  link only then (the emulated limb).
- A byte a microsecond on emulated RS485 (a 10 Mbit adapter onto the app's
  115 200, once passed by Renode) lost one byte a pass. The link
  drains up to LINK_TAKE_MAX a pass, closes a frame on silence, reads the
  clock once a pass: 200 echoes of 240 B, none lost.

## CPU and memory

- SPI4's kernel is APB2, 118.75 MHz (docs said 100): A1335 at /64 = 1.86 MHz.
- CubeMX enabled neither cache. I-cache off: a drive step 7 400 cycles; at
  -O0 the ISR 10 040 cycles = 21 us > the 20 us period. I-cache on, -O2: 6
  756; with the polynomial sin/cos: 2 922 on target.
- D-cache off: the record is read back through a pointer; .data/.bss in DTCM.
  Sample path from ITCM (33 K Debug, 32 K Release).
- An edited linker script did not relink until `LINK_DEPENDS` was set.
- ADC3's interrupt (`tools/target/hot.py`, Release): 93
  functions, 4 504 instructions, 436 conditional branches, 69 divides.
  + Outside ITCM, each behind a veneer: the handler, `Board_AdcPhaseSlot`,
    `Board_AdcDifferential`, `Board_AfeOn`, `Board_CalApply` with a 64-bit
    divide (`__udivmoddi4`, 40 branches), `Board_AngleState`, `lrintf`,
    `memset`/`memcpy`, the virtual plant's `tanhf`, libm's errno path. The
    UARTs interrupt a byte.
  + Cut: the functions into ITCM; calibration a laid Q28 scale (SMULL and a
    shift); rounding by `vrintr`; `drive_tanh` a clamped rational. Result: 74
    functions, 358 branches, 53 divides; on Renode the virtual plant's ISR 1
    728 -> 1 682 instructions and advance 320 -> 274.
  + newlib-nano's `memset`/`memcpy` a byte a turn; the board's own a word a
    turn in ITCM (`board_mem.c`).
  + Second pass: `TIM1_UP_IRQn` enabled once in `Board_PwmInit` with `UIE`
    clear on `TIM1->DIER` so `update_irq` toggles `DIER` alone; `ADC3_IRQHandler`
    returns on `Board_SyncIrq` without `HAL_ADC_IRQHandler` and the 8 callbacks;
    `Board_DaqOnInjected` reads `&s.daq` directly; `drive_sincos` and
    `drive_wrap` fold on `vrintm`/`vminnm`/`vmaxnm`/`vabs` (0 branches, 0
    divides); `step_flux` multiplies by `1 + j wc / speed` without `sqrtf`,
    `drive_atan2` or `drive_sincos`; `Board_DriveOnSample` caches `s.arr` and
    rounds on `vrintr`. Result: `ADC3_IRQHandler` 76 -> 60 functions, 4 204 ->
    3 655 instructions, 396 -> 305 branches, 54 -> 47 divides, outside ITCM 0;
    `TIM1_UP_IRQHandler` 8 -> 4 functions, 201 -> 171 instructions, 23 -> 21
    branches, 0 divides, outside ITCM 0.
  + Ranked remaining in `ADC3_IRQHandler` (unavoidable): `drive_step` (884 ins,
    61 br, 9 div: mode dispatch, trip checks, `drive_atan2` octant folds, SVM
    overmodulation scale), `push_record`/`daq_feed` (249/95 ins, 33/16 br, 8/0
    div: ring/ladder watermarks and pin duty division at window close),
    `Board_DriveOnSample` (163 ins, 13 br, 0 div: source select, trip vs commit,
    log guard), `drive_observer_step` (209 ins, 10 br, 6 div: flux norms and
    `drive_atan2`), `current_loop` (107 ins, 10 br, 1 div: `vsqrt` circle room
    and anti-windup).

## IMU (BNO085)

Six firmware defects, no hardware fault:

| Symptom | Cause |
| --- | --- |
| CS never moved | configured before `HAL_SPI_DeInit`, whose MSP reset the pin |
| every read `FF FF FF FF` | CS released between header and cargo |
| reads refused after reset | advertisement 276 B, buffer 64 |
| 60 ms interval never reported | interval sent little-endian, wire big-endian |
| write works twice, fails 3rd | gated on an INTN an awake part never asserts |

- Reset then Set Feature: 0 rotation vectors; feature alone 49/s.
  `Board_ImuWrite` drains queued announcements first.
- Wake answers in < 1 ms, 2 in 10 not at all; re-asserting WAKE recovers.
- After an AFE cycle the loop ran with no reports for 15 s; the feature set
  0.5 s later always worked (not a settle time).
- A zero byte after the last report is padding (46 "frame errors" in 30 s).

## A1335

- R/W bit: read is 0 (datasheet silent). Two frames per read; one returns
  the previous register.
- A read on demand returned the register asked by the read before, CRC good,
  at any gap from a few instructions to 200 us. Effect: the observer's AFE
  die read ANG's twelve bits as -241.77 C, the AFE node -196 C, the legs
  80-250 C; the envelope throttled at rest. Cause: a reply is two packets
  behind the request (the manual: one). Fix: a read asks four times; the poll
  drops two replies behind another register's; a die's reply carries TSEN's
  identifier. Result: 10 of 10 replies their own; die 34.59 C beside an NTC
  of 34.41. The emulated parts answer two packets on; the old driver reads
  -273.15 C from them.
- TSEN is the die, reset whenever AFE_ON breaks; 0.125 K steps. FIELD ~2 G
  with no magnet.
- The poll read the part back to back whenever AFE_ON was up: 8 346 reads a
  second on native, 3 575 on Renode, where the board then ran at 2.2-3.5 wall
  s a virtual s (1.34 with the loop held) and the attitude page's tumble at
  0.4 of real time. With the drive and the DAQ off a read every 1 ms
  (`ANGLE_IDLE_HZ`; the part refreshes every 32 us), back to back under
  either: Renode 1.48, the page's reads 16 -> 12 ms and vectors 52 -> 78 a
  second; native 993 reads a second, hold and resume as before.
- Asleep in WFI between SysTicks the idle poll read every other wake: 498.4
  reads a second on the bench, 503.3 on Renode, 566-575 under a link's wakes.
  Cause: `read_due` laid the beat at each read's own instant, a period from a
  wake a period apart. Fix: the beat keeps its phase, one period owed. Result:
  995.5 on the bench, 983.7 on Renode; `tests/.bench.json` recorded there
  (16 704 was the poll back to back).
- Open: a frame holds the poll. main() skips the polls while `link_busy()`,
  a 141 B thermal state 12 ms on the wire at 115 200: 212 reads a second
  under 64 such states a second, 500 under 149 of the angle's, 988 under 87
  short ones. A fix needs the read's steps off main()'s pass (SPI4's DMA end
  stepping the read, or the polls run mid-frame where a handler is not in
  one) and the stale-reply count kept; unmeasured with the drive or the DAQ
  on, where the read runs back to back.
- FIELD 3 G on the bench board: no magnet, no rotor behind the part.

## DAQ and clocks

- Reader thread: 84.4-134.6 rec/s with 4 ms of work a block.
- A 16 K ring overflowed in 6 s of a stalled terminal; the ring is in the AXI
  SRAM (HARDWARE.md).
- A record's stamp is 32 bits of cycles, round every 9.04 s at 475 MHz: a
  recording across the wrap failed the time-order check on CI;
  order is the modular difference.
- `interval_us` 0 with `records` 0 took the link down: refused.
- A block read after a CYCCNT wrap came back 9.02 s in the past: stamps are
  unwrapped across blocks. CYCCNT wraps every 9.04 s at 475 MHz.
- A Windows clock "in sync" can sit most of a second out; not a reference.
- CYCCNT runs through main()'s WFI: the board -10.89 ppm against UTC over
  600 s idle (floor 1.67 ppm), SYSCLK 474.995 MHz.

## Calibration

- DC link spanned against a DMM: 31.04 read, 30.05 true, -32 418
  ppm ch 5.
- Phase gain from the schematic, not spanned.
- LTspice's AFE (amplifiers.asc 6bc736b, nominal, 33 samples to 106 A): 10.24
  mV/A, zero 8.7 mV at the ADC's differential input. The record's shunt x
  THS4551 gain is 15.9 mV/A, the schematic's own note 9.2 mV/A and 110 mV:
  unspanned, a phase reads 0.64 of the true current.
- Unspanned, an emulated drive put 1.55 times the command through the plant:
  the world's legs 170-300 C under an observer's 100; unzeroed, the 8.7 mV
  zero is 0.85 A. An emulated MCU is spanned on the repl's 10.238 mV/A and
  zeroed at open: the world carries the regulated current within 0.2 %.
- An id added without moving `BOARD_CAL_PARAM_COUNT` is held but never
  reported.
- Replies past 253 B page (ADC table, pins, parts).
- `BOARD_CAL_PARAM_COUNT` stayed 46 after the winding's ids 46-48
  (CAL_VERSION 12): settable, never reported by cal op 8. Now 49.

## Bootloader

- On the board, the ST-Link's port: Debug 201 544 B, 900 chunks
  20.6 s, verify 0.28 s, seal with persist 2.6 s (2 sectors, 6 300 words),
  `go` to the application's answer 0.13 s; `open()` on another image 19.7 s.
  From D2 SRAM: conformance 110/110, 17 719 angle updates/s, 106 % of
  flash's.
- The bench's suite looked for a board, left the look's broker lingering with
  no session on it, and was refused the load as a shared board's: the board
  kept another build's image and the suite crashed. A broker's sessions are
  counted past the rig's own; Debug and Release each loaded from the suite.
- Flashed over SWD, a warm board ran the old image in RAM, named by the slot.
  `build_and_flash.py` clears the slot.
- The host streamed chunks 2 ms after each write; the probe's port shifts a
  232 B frame out in 20.1 ms: frames ran together, 0 of 634 held. A
  broadcast's settle counts from the frame's last bit (`Transport.on_wire`);
  Renode's adapter did the spacing.
- After `go` the application wakes as a console on the ST-Link's port:
  `from_bootloader` polled binary for 5 s and now hands the console over
  first.
- Unassigned, the bootloader handed over unit 247, the blank nodes': the
  application answered as a blank node and `open()` took the answer for a
  bootloader's; a warm reset renamed an assigned node. `boot_hand_over`: this
  run's assign, a warm slot's own, else unit 0 and the application's own.
- VOS1 was set with PWR_CR3 unwritten (RM0433 6.8.4: once after power-on,
  before VOS or the clock). Written now, the LDO; unproven - the bench read
  0x42, locked since power-on.
- On a bus the host looked for a blank node, and polled the application
  after `go`, at one rate: the bootloader listens at 10 Mbit, the
  application at the record's `link_baud`. Renode's rate-blind lines and a
  limb adapter apart from the host's port hid the mismatch. The port moves
  to 10 Mbit for the bootloader and back for the application; the emulated
  adapter follows the port.

## Subjects

| Subject | File |
| --- | --- |
| A woman's walk as the metric: the band, walks off the band, the take | [findings/normal.md](findings/normal.md) |
| Feet: passive toes, the sole's give, the push-off | [findings/feet.md](findings/feet.md) |
| The robot's eyes: the stereo, the map kept, ways round things | [findings/sight.md](findings/sight.md) |
| Kinematics: the figure's recipes, dual quaternions, the seams | [findings/kinematics.md](findings/kinematics.md) |
| The whole-body stack: the solver, standing, shoves, the loop in C | [findings/wbc.md](findings/wbc.md) |
| Leap on the stack: which soles stand from one pass, a hop stood | [findings/leap.md](findings/leap.md) |
| Orthokinematics, the one way the robot moves: text, a latent loop, the stride, the walk | [findings/orthokinematics.md](findings/orthokinematics.md) |
| The walk's step: what bends the landing knee, the edge the walk stood on, where a sole that rolls lands, the beat | [findings/stride.md](findings/stride.md) |
| The whole body's step without an active set: 21 unknowns, four solves | [findings/wrench.md](findings/wrench.md) |
| What the robot's law senses: edge, estimate, insoles | [findings/sensing.md](findings/sensing.md) |
| The robot's body identified | [findings/identification.md](findings/identification.md) |
| The robot's scenarios as a player commands them | [findings/scenarios.md](findings/scenarios.md) |
| The robot's errands: the way to a chair, a bed, the door, the dock, the stunt | [findings/errands.md](findings/errands.md) |
| The robot's errands from every spot of the lodge's floor, four headings | [findings/spots.md](findings/spots.md) |
| The robot's lie on the floor: the legs' refusal, the fall window let go, the rise | [findings/lie.md](findings/lie.md) |
| Up off the floor however it lies, over its front | [findings/floor_rise.md](findings/floor_rise.md) |
| How a move goes on: the phase that takes the robot as it is, a table proved before it is played | [findings/onward.md](findings/onward.md) |
| State kept in more than one place: the robot's, its errands' and its boards' state machines, what each did wrong and what holds it | [findings/states.md](findings/states.md) |
| The stride's states: where each sole is in its step, one value for two flags, the same to the bit; what was taken for a fault, what was tried | [findings/stride_states.md](findings/stride_states.md) |
| The terminal's views kept in flags: the rotor's demo, the front page's stand's warming, the robot's page's keys - what each did wrong, the one value each is now, their walks | [findings/view_states.md](findings/view_states.md) |
| The firmware's flags read one by one: the two sets that hid a machine, a Modbus receiver's and a joint's setpoint, and why the rest are none | [findings/firmware_states.md](findings/firmware_states.md) |
| A step placed from rest: one value for where it stands, a flight climbed so by sight, a stop on it closed, what each fault was | [findings/step_up.md](findings/step_up.md) |
| What an agent is told in words, what a check holds instead, and what the words were measured to be worth | [findings/agent_text.md](findings/agent_text.md) |
| The arms carried as a person's in a walk and a run, the head into a turn, the turn on the spot | [findings/arms.md](findings/arms.md) |
| Down onto the floor, folded, its head last | [findings/floor_entry.md](findings/floor_entry.md) |
| What is said midway, kept till it can be done | [findings/kept.md](findings/kept.md) |
| The robot's lie on the bed: the closed chains' step, the release, the plan through the robot's dynamics, the take's pull | [findings/lie_bed.md](findings/lie_bed.md) |
| The robot's way into a bed and out of it: landed on its hands, up it in a wave, out between hands and heels | [findings/wriggle.md](findings/wriggle.md) |
| The robot's loop's latent, impedance and wrench served live to a debugger or the local model | [findings/introspect.md](findings/introspect.md) |
| The stairs told the robot: footholds, the height over the incline, the climb | [findings/stairs.md](findings/stairs.md) |
| The flight down: a human's stair gait, the standing leg's lowering, what the descent waits on | [findings/stairs_down.md](findings/stairs_down.md) |
| The robot's place: the glazed mountain lodge, the scene, the drawing | [findings/lodge.md](findings/lodge.md) |
| The mocap takes as the robot's scenarios, each judged against the take | [findings/stunts.md](findings/stunts.md) |
| A take made a move of the robot's own: the G-code, the puppet, a stage of the robot's text | [findings/puppet.md](findings/puppet.md) |
| The takes as a sequencer's score: beats, voices, a gait's pattern | [findings/sequencer.md](findings/sequencer.md) |
| The autotuner on the robot's texts, offline and at runtime: reach, step, the loop linked | [findings/autotuner.md](findings/autotuner.md) |
| Support, whatever bears the robot: a seat, a bed, a knee on the floor | [findings/support.md](findings/support.md) |
| The board's thermal: the network, the camera, the observer, the envelope | [findings/thermal.md](findings/thermal.md) |
| The board's gate stage: its release, its dead time, its heat dry, the STO chain | [findings/gate_stage.md](findings/gate_stage.md) |
| The grip of the robot's floor: felt as a sole slides, told, the law bounded by the grip | [findings/grip.md](findings/grip.md) |
| The robot's situation read from the sensors | [findings/situation.md](findings/situation.md) |
| The robot's jerk through transitions against the steady walk, and the jerk's sources | [findings/jerk.md](findings/jerk.md) |
| The anti-spasm insert, the robot's master bus: each stage on the bus | [findings/insert.md](findings/insert.md) |
| Build, buses, falls, drawing, clothes | [findings/body.md](findings/body.md) |
| The robot as drawn: a figure's likeness, the clothes, the mechanism in livery, the guards, held to pictures | [findings/likeness.md](findings/likeness.md) |
| The stance: a hollow back standing still, what a lean costs the walk, the frame that goes with it, a floor told from the ankles, the arms, the chest, the guards, a T-pose | [findings/stance.md](findings/stance.md) |
| The robot's clothes: cloth in MuJoCo, cut and sewn as a tailor does | [findings/clothes.md](findings/clothes.md) |
| What lies down the robot's back: plates that lap, shoulder blades, a neck that bends | [findings/back.md](findings/back.md) |
| The chest that bears the shoulders: the lift's drives turned back to front on one carbon plate | [findings/chest.md](findings/chest.md) |
| A hose over a joint: two lies and one, slack, what rays found | [findings/hoses.md](findings/hoses.md) |
| The robot's pace against real time: MuJoCo's step, the law in C, the page's tiers | [findings/pace.md](findings/pace.md) |
| Drives: motors, gearboxes, inverters, sizing | [findings/drives.md](findings/drives.md) |
| Each drive's demand on the robot's loop, the chair's stunts against each drive | [findings/demand.md](findings/demand.md) |
| One stack for every drive: demand, candidates, stacks as built | [findings/stacks.md](findings/stacks.md) |
| The drive and the observers: stand-in, emulator, native://, rotor pages | [findings/drive.md](findings/drive.md) |
| QUAD: frame, law, routine, course, tuner | [findings/quad.md](findings/quad.md) |
| The quad's flights as one line: what the rotors have, what a shortest line is worth in the air, less pull than it was laid for | [findings/lines.md](findings/lines.md) |
| The crafts' shows: past their place, rocking, near the spectator, into the floor | [findings/routines.md](findings/routines.md) |
| The air every craft flies: kinds, gusts, eddies | [findings/air.md](findings/air.md) |
| What is heard of the crafts and of the robot: motors, propellers, wings, steps, a room, held to benches' measurements | [findings/sound.md](findings/sound.md) |
| ... a flight out of doors: beating wings, uneven air, what is loose, wind, trees | [findings/sound_crafts.md](findings/sound_crafts.md) |
| The helicopter, the ornithopter, the aerobat: one core, governed, geared | [findings/aircraft.md](findings/aircraft.md) |
| A 700 class helicopter of our own: its CAD solids, what they weigh and carry, its prints | [findings/heli700.md](findings/heli700.md) |
| The aerobat: the wing, the propeller, the routine, the field | [findings/aerobat.md](findings/aerobat.md) |
| ... down on its wheels: its legs, its roll-out, half its wing gone | [findings/aerobat_lands.md](findings/aerobat_lands.md) |
| The envelope in flight: a climb, a hover, what a board may carry | [findings/envelope.md](findings/envelope.md) |
| Flown from compiled streams: the core, the rotors' reach, upsets, the power loop | [findings/streams.md](findings/streams.md) |
| Renode, native:// and CI: the emulated image, peripherals | [findings/emulation.md](findings/emulation.md) |
| Renode's speed: the pace under the image, a Renode's start and memory | [findings/emulation_speed.md](findings/emulation_speed.md) |
| Host pages, tooling, suites, the local model's runner | [findings/host.md](findings/host.md) |
| The terminal's pages and what they draw | [findings/pages.md](findings/pages.md) |
| What the host compiles, and compiled for nothing | [findings/builds.md](findings/builds.md) |
| The robot's law compiled from numpy: numpy's orders, the parts, their time and memory | [findings/compiler.md](findings/compiler.md) |
| The dual-domain kernel: the momentum observer, the steps, the tests in the lodge | [findings/kernel.md](findings/kernel.md) |
| The robot's loops' phase margin: the tool that reads it, the monitor on the robot, the text's rollback | [findings/margin.md](findings/margin.md) |
| The robot's seat: where a sit lands the robot, the Coulomb slide as the step's ask, a seat as two points | [findings/seat.md](findings/seat.md) |
| The robot on the floor: sat down onto it, scooted there, lain on it | [findings/floor.md](findings/floor.md) |
| The robot's arms at a doorway: caught round a post and freed, how it keeps its line through | [findings/doorway.md](findings/doorway.md) |
| The robot's rise from the seat: the lean onto the soles, the pelvis on the seat, the hands hitched from the edge | [findings/seat_rise.md](findings/seat_rise.md) |
| A hand that grips, as CAD solids: five digits of stock gears, micro servos behind slip clutches, a swinging thumb, a glove, what it bears and holds | [findings/hand.md](findings/hand.md) |
| The hitch on the robot's hands: from the chair's edge onto the seat, what moved the robot's hips 0 | [findings/hitch.md](findings/hitch.md) |

## Ruled Out

Settled; not to be investigated again.

### PCSEL accumulation explains the Phase V offset

No. PCSEL accumulation is real (0xC03) and cleared on every path, but not
the Phase V offset.

### The NTC channel is anomalous

No, the channel is quiet. The 15 nF node capacitor supplies the sample-and-hold
charge; 1.5-cycle sampling is ruled out on the quiet channels. Not ruled out
for Cinj/Clevel.

### The rest

- Hot gate stages: pin speed, not hardware.
- JTAG `Unable to get core ID`: probe firmware; cabling proven.
- BNO085 needing longer after power-up: no; the feature set by hand works.
- BNO085 hardware hypotheses: all four failed; six firmware causes.
- MISO held on the IMU bus: the check's own CS floating low.
- Board halted with two sessions: the port was opened twice.
- H_INTN never asserting: the pin asserts; 15 ms round trips missed the
  assertion.
