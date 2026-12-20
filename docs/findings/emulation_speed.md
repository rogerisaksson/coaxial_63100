# Findings: Renode's speed

Renode's pace under the image, a Renode's start and what one holds. The
emulated image, peripherals and CI: [emulation](emulation.md).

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
    virtual second, ~45 register accesses each, 1 us settles spinning on CYCCNT;
    the quantum no factor there.
  + Renode on this laptop: 1 200 M ALU instructions a wall second; a GPIO
    read 0.66 us; a BSRR write 1.4 us; a DWT read 1.3 us (board/emu's 0.56).
  + Renode's TIM1 raised an event every update, 3.5 wall s a virtual s at 100
    MIPS; board/emu's counts lazily (9.4 -> 5.9) at the tree's 237.5 MHz
    where Renode's ran 250. The core runs 100 MIPS until an ADC waits on
    TRGO2, then the part's 475.
- MPU on, under the drive: 43-62 wall s a virtual s at 475 MIPS, the plant's
  step 4.5 us a period; TIM1's compares written every period rescheduled the
  timer (64-76 before). A page reading in the draw waited a round trip a frame:
  on a Feed the attitude page draws 10 fps (5.6), the rotor observer 7.7 (0.3),
  capture 120 frames in 35 s (536).
- The A1335 by DMA, the read stepped from main() without a spin: the drive 20 ->
  17 wall s a virtual s (the angle loop 9 -> 6). main() in WFI with AFE_ON low
  and MOE clear: idle at 475 MIPS 5.2 -> 1.0, real time. Renode takes `WfiAsNop`
  only after `ClearTranslationCache` and restarts `ExecutedInstructions` on a
  reset; FastDWT anchors on the CPU's TimeHandle at the first read after a wake.
  Asleep, Renode's load reads 1: the host waits by the awake scale, and a
  socket:// rig without the scale gave up on replies.
- The drive at 50 kHz costs a period 3 interrupts (Renode: 3.7 us an entry and
  exit, 4.8 with FPU state), ~30 register accesses (0.9 us each on board/emu's
  models) and ~2 950 instructions at -O0:
  + Floor with the handlers whole: ~2 wall s a virtual s.
  + main() skipped to 0.5 us short of each timer event: 16.5 -> 6.
  + Board_PwmReady and ARR kept once read, ADC3's injected end without HAL's
    walk: 6 -> 2.5, 50 000 updates a virtual second, no overrun.
  + Changing MIPS inside a Renode round lost a third of the periods; SkipTime
    keeps the accounting. CYCCNT and TIM1's count run on one virtual clock:
    instructions, sleeps and skips.
  + The Release image ran 7, polling more registers a slice in main().
- The drive's triples straight into the compares (RCR 1 while owning them,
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
- The ISR called newlib's cosf and sinf ten times and atan2f four times a period
  (the observer: the PLL's angle twice over, the lead, the blend's two angles)
  and lrintf seven. drive_sincos, an atan2 polynomial (1.7e-6 rad) and an
  add-and-truncate: the ISR 1 876 -> 1 445 cycles a period, 123 -> 99 M
  instructions a virtual s. The wall barely moved, 3.0 -> 2.95: a period's 57 us
  are the 17 register accesses (~1.3 us each on Renode's IO path), the exception
  (4.5), the plant's step and the conversions (3.5) and the instructions (~10);
  the skip 0.6; no translation flushes (~1 000 blocks a virtual s). Real time
  under the drive is out of the emulator's reach as the firmware stands: every
  access is the ISR's own.
- A script killed by `timeout` left a Renode spinning 4 h, skewing every measure
  since; each Renode now sits in a job dying with the Python.
- Renode compiled each included model an assembly of its own, against all
  loaded: the board's 15 took 5.9 s of a Renode's 15.4 to its machine and left
  517-1 166 MB private, 1 472 at the peak. One source of the 15, composed as a
  Renode is laid (`models.one_source`): 6.8 s, 355 MB, 480. A CPU's
  translation cache from 8 MB (`min-tb-size`): 286 MB a board, a limb of four
  838-1 218 -> 477. Two boards holding their drives, a Renode each, alternated
  on a loaded host: up 19-24 -> 14.5 s, 512-757 -> 300-411 MB each, 5.4-5.8
  against 5.3-5.9 wall s a virtual s.
  + Nothing from Renode's `compiler-cache-enabled` (a cached model is looked up
    by the assembly name of a run gone, and Renode exits), the collector's
    switches (concurrent off, conserve, gen0's size), the five 256 MB regions
    unregistered (mapped on touch) or the log's level.
  + A held drive makes 25 register accesses a period, 8.65 of them CYCCNT's,
    and Renode's bus allocates ~1 kB an access, 1 550 MB a virtual second, 36
    collections a wall second: its own path, the same on a counter with no
    clock behind and with the models' hooks off. The DWT's rate kept between
    RCC writes left the counter exact and the pace where it was.
- The models' assembly as a Renode compiled it, kept beside their source and
  read in by the next (`TypeManager.ScanFile`, `models.loading`): no
  compiler loaded, a board laid in 4.6-5.0 s against 7.8, 266-302 MB against
  413, 338-369 at the peak against 522; an assembly Renode will not read falls
  back on the source. A Renode up ahead of its machine (`tools.emu.warm`, the
  terminal's while its tier is EMU): 3.7-4.2 s to its monitor, the models and
  a first node's board built in reset there, 270-300 MB while none takes it;
  the emulator that takes one runs its script's rest, a limb of one laid in
  0.2 s against 5.4, a limb of three in 1.0, a board alone or a bootloader's
  on a spare cleared of its node in 0.7-2.0. Three boards up and armed: 15.6
  s with the assembly kept, 4.9-5.0 on spares.
  + `Save` of a laid machine stops on the models' pointers and sockets
    ("Pointer or ThreadLocal or SpinLock encountered during serialization"):
    no machine copied from another's image. `include` reads no assembly.
  + A host killed left its Renodes where no job ties them and its work in
    every case; each Renode names its owner in its environment, and the next
    process to start one ends those whose owner is gone and sweeps their work
    (`warm.reaped`).
- A start asked Renode how far it had come by connecting: a connect to a port
  nothing listens on yet is refused at its timeout here, 2.0 s a try. The
  start reads Renode's log for its monitor, then asks every 0.05 s. The pace
  awake, 2.5 s of every start, read 1.00 for the app over 1.0, 0.5, 0.25 and
  0.1 s alike: a glance first, the whole measure a slow core's (the
  bootloader's first reads 22-58 on either, 21 once it runs). A start's
  `answered` 3.0 -> 1.1 s.
- A board's close waited 1.0 s of its 1.5 on a broker's port: none serves a
  URL's board, and the rig asks none there. The boards of one Renode close in
  turn, the Renodes side by side: three boards 4.6 -> 0.8 s.
- The host read the board's time over the monitor, whose answer Renode writes
  a character at a time: 7-11 ms a read at the median, 23 at the mean, one in
  ten past 35-44, a read or two in every request. The emulation's time on a
  port of its own (`emu_monitor.clocked`), a byte asked and eight told: 0.09-
  0.12 ms a read, the same seconds as the monitor's; a request 13 ms at the
  median on either, 22-28 -> 12.5-13.6 at the mean, one in ten past 35-88 ->
  14-16.
- Renode's bus runs three steps an access whatever the peripheral, each
  allocating: the locked ranges searched twice, a thread's context made and
  undone, a tag searched for (SystemBus, the CPU's bus calls not virtual). In
  compiled code there: 550-680 ns and 624 B an access, the register's own 4 ns
  on an ADC, ~100 on TIM1's count. Timed in the models under a held drive, a
  period 117-120 us of wall on a loaded host: the models 11 us of them (the
  plant's two steps 4.6, eight CYCCNT reads 3.4, main()'s skip 1.15, TIM1 and
  the ADCs 1.9), the bus's own 15, the rest the core's.
  + The DWT asked its clock's rate every read, most of a read's 413-439 ns:
    kept between RCC writes and resets, the counter and TIM1's count the same
    at 60 instants from reset, image and bootloader.
  + Renode 1.17.1: no faster (awake 4.30 against 3.95-4.01 wall s a virtual s,
    the MPU on 39.0 against 37.7-40.8), 409-459 MB against 266, and the link's
    frames fail their CRC; the bus's three steps stand in its source since.
- **A port was given to two emulators.** A start failed once in a relay, its
  Renode alive, no machine named in 120 s and no error in its log. A claim of
  a dead owner was removed and written anew by each process that read it: the
  later removed the earlier's fresh claim. 16 processes asking for 300 dead
  ports at once got 3 ports twice and 6 asks raised over three rounds, and 476
  of the ledger's 490 claims were dead owners'; Renode binds a port another
  listens on without a word, and one emulator spoke to the other's. A claim
  is now read, removed and written under one lock of the ports' own, which
  the system lets go with its process (`probes`, `bookings.Locked`): none
  twice and none raised, no marker to be left by a process that died, and
  the dead owners' claims let go once a process, 513 to 53.
  + Not the models' compiling: 28 first starts at once took 18-31 s with no
    assembly kept and 16-27 with; Renode's own start 44 % of them, the world
    library's build check 27 %, the monitor 18 %, `platform.uname` 9 %.
  + A script's error is said on the monitor alone, not in the log: a spare
    that hears one ends the start with it.
  + The world core's library was compiled by every process, 2.4 s of each
    one's first emulator: built once for its sources' bytes and copied to the
    process's own name, 0.01 s.
- **The bus's path stays Renode's.** A build of Renode's own would take it
  back, at most the bus's 13 % of a held drive's period, for a .NET SDK, the
  whole source with tlib, a package setup and CI fetch, and each release
  carried over: not done.
