# Architecture: Electronics

The board's hardware layer and the boards that stand in for the layer on
this host: neutral, the chip in C, the image on Renode; the world they read;
the stand-in. The schematic, BOM and placement: `electronics/`; the board as
measured: [HARDWARE](../HARDWARE.md); the layers above:
[firmware](firmware.md). Findings: [emulation](../findings/emulation.md).

## The board layer

`board/src/`, a file a part (a part split in two files shares one header),
each part's API a header under `comms/inc/board/` (board_sto.c's in
power.h, board_console.c's in io.h); board_joint.c's in
`board/inc/board_joint.h`, for the Modbus map.

| File | Is |
| --- | --- |
| board_adc.c, board_adc_burst.c | the ADC channel table and the reads; zero and span trims, noise, paced bursts |
| board_sync.c | phase currents sampled mid-period: TIM1 triggers, three ADCs |
| board_pwm.c, board_pwm_dt.c | TIM1 gate drivers: duty in, gates out, interlocks; the dead time, the skew, the gate-short probe |
| board_sto.c | what the board can see of the Safe Torque Off chain; the keepalive on PA10, TIM7 pacing DMA1_Stream2 through 1024 edges at 200 kHz while AFE_ON or MOE is up, the main loop re-arming the burst |
| board_power.c | reference-counted rails |
| board_io.c | discrete I/O: AFE_ON and PE15, the termination, the console-mode request; the pins and parts `0x6D` answers from |
| board_console.c | the ASCII console's bytes out on USART3 |
| board_angle.c | the A1335 on SPI4 |
| board_imu.c, board_imu_record.c | the BNO08X on SPI2: bytes only, no meaning; what its reports said, kept |
| board_drive.c | the control law on this hardware, once a PWM period |
| board_ctrl.c | the board's loop: ctrl_loop's, the angle the A1335's, the guard the IRQ's |
| board_joint.c | the board as the joint's servo on the holding-register banks: the A1335's angle through the gearbox, the joint law's torque as the drive's q current |
| board_thermal.c, board_thermal_cal.c | the thermal observer and the envelope on this hardware; the network and the limits out of the record |
| board_daq.c, board_log.c | one acquisition task; one measurement ring, drained over the wire in bursts |
| board_cal.c, board_flash.c | the calibration record, portable; the record's sector, bank 2, sector 7 |
| board_clock.c | identity, clock-tree queries, the cycle-counter timebase |
| board_boot.c | the image header, the DTCM handover slot, the way back to boot |
| board_selftest.c | what a self-test can prove of the board |
| board_mem.c | memcpy and memset a word a turn, from ITCM |

## The board layer's stand-ins

```text
board/fake/     the API on the host, neutral, under comms/, board_cal.c,
                board_thermal.c, board_daq.c and board_joint.c for the offline
                suites (tools/cores/fakeboard.py, tests/test_wire.py, the
                conformance suite through the fake board)
board/native/   the chip in C - TIM1, ADC1-3, GPIO, SPI2/4 and DMA1, the AFE,
                the A1335, the BNO085 - under board/src's stage, triple, meter,
                power, STO, angle, IMU, drive, loop and log, over board/fake;
                a body's plant (native_body.c): native:// in
                real time, for SIL/HIL; validation is board/emu's
                (tools/cores/native.py, tests/test_native.py)
board/emu/      the board on Renode's STM32H753, running the image as built -
                TIM1 and TIM7 (the keepalive's DMA pacer) counted lazily, the
                ADCs (injected on TIM1's TRGO2), the AFE from the electronics
                and LTspice, the A1335, the BNO085, the plant, the STO chain
                (world/src/world_sto.c on PA10's edges, the master's pilot,
                PE15 and TIM1's break), the cycle counter off the virtual
                clock, the RS485 echo, a limb's bus and the host's adapter,
                the console's wire, each UART at the rate the UART's kernel
                clock and BRR give (tools/emu, tests/test_emulator.py)
world/          what the boards' parts read, in C, built on the host only: the
                loads and body a machine's motors turn (world.c), the front end
                and A1335 (world_parts.c), the BNO085 (world_bno085.c), the STO
                chain at 1 us (world_sto.c), a board's heat as the truth
                (world_heat.c), a stand-in board's drive and heat
                (world_drive.c, world_stand.c), model servos as bought, a bank
                stepped as columns (world_servo.c), one world and a plant a
                board for the emulator's bridge (world_emu.c)
tools/emu/      emulator: Renode running the image, the console as frames://
                (each write a frame, the frame's length ahead) (Renode: RENODE,
                PATH, or the portable build unpacked under
                %LOCALAPPDATA%/renode); afe_spice: the AFE's transfer from
                LTspice (electronic_simulations, a submodule)
tools/cores/    fakeboard: comms/, the record, the observer, the acquisition
                and the joint over board/fake as fakeboard://; native: the same
                with the board layer on board/native, a library copy a board,
                a limb's boards on one world and one bus, a thread a limb, as
                native://; stand: the stand-in's slots (world_stand.c,
                world_drive.c)
coaxial/simulated/  the stand-in, same reply shapes as the board; acquire/
                drive/ thermal/: the board's law and observer in C, a slot of
                world/src's each, these their edges
```

- Stand-in: five buses (AX, LL, RL, LA, RA), four nodes each; reports proto 2.24
  (the board 2.36), firmware "simulated". `test_parity.py` holds the stand-in
  to the board.
- The stand-in is the emulated world's reference: `tools/dev/ab.py` runs a
  page on both, a process a page, and marks a read missing, a range apart
  over the board seconds both cover, or a number the physics rules out;
  `test_native` holds the board's thermometers, current and legs to the
  world's; `test_native_sysid` a drive read off the board.
- `machine.rig.modes`: where a machine's boards run - the hardware, a stand-in,
  the boards' images emulated, or none (virtual actuators, or drives on a body
  under gravity).
