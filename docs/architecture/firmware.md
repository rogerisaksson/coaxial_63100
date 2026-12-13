# Architecture: Firmware

The target's layers, wire handlers and portable cores. The board
layer's parts and what stands in for them: [electronics](electronics.md).
The wire: [PROTOCOL](../PROTOCOL.md); the bootloader: [BOOT](../BOOT.md).

```text
core/     CubeMX. main.c: CubeMX code + calls in USER CODE blocks only
board/    this hardware; API in comms/inc/board.h -> comms/inc/board/<x>.h
          (a header a part; board_boot.c -> board/handover.h,
          board_sto.c -> board/power.h, board_console.c -> board/io.h)
          board/inc/board_hw.h: CubeMX handles, SPI helpers; board layer only
          board/inc/board_joint.h: the joint's registers, for modbus_map.c
          board_flash.c: the record's sector, under the portable board_cal.c
          board/fake/, board/native/, board/emu/: electronics.md
world/    what the boards' parts read, in C, host only: electronics.md
comms/    cmd.c tables -> cmd_<device>.c handlers (rd_t in, wr_t out, wire.c)
          link.c: which port, console or Modbus; dev_uart.c: the only USART code
          cmd_length.c: request- and answer-length oracles for modbus_rtu.c
          modbus_map.c: the board's register map
          console.c, say.c: the three-key ASCII console, no stdio
modbus/   crc, slave, rtu               portable C11, host-tested
daq/      acquisition engine (ring, window, ladder, tone, live)
shtp/     CEVA SHTP framing and SH-2 report decoding for the BNO08X
boot/     bootloader: boot_core.c (portable) + boot_main.c (registers),
          own .ld, startup, CMakeLists; second image at sector 0
drivers/  the MCU's CMSIS and HAL
```

## The portable cores

C11, built with host gcc and driven through ctypes (`host/tools/cores/`,
`test_<core>_core.py`). Device: the `0x6E` device the core answers behind
on the image.

| Core | Is | Device | Subject |
| --- | --- | --- | --- |
| `drive/` | control law + motor model, back-EMF observers, a 3-node Cauer junction observer with the WEP envelope | 10 | [drivetrain](drivetrain.md) |
| `daq/` | acquisition engine: ring, window, ladder, tone, live sums | 6 | |
| `filter/` | anti-alias biquad chain | | [drivetrain](drivetrain.md) |
| `ctrl/` | machine.rig.parts and a feedback in C, rows played | 12 | [drivetrain](drivetrain.md) |
| `thermal/` | 20-node observer, envelope, online identification | 8 | [thermals](thermals.md) |
| `wbc/` | the robot's chain on the static model, the loop over the chain, the step without an active set; the folder's other files host only: the robot's law, senses and world in C, numpy's arithmetic operation for operation | 13 | [kinematics](kinematics.md), [solvers](solvers.md) |
| `aero/` | a frame flown from a compiled intent | 14 | [quad](quad.md) |
| `mppi/` | a plane's rollouts for sampled predictive control: the forces, the floor, the cost; host only | | [aerodynamics](aerodynamics.md) |
| `se3/` | a pose fitted to weighted points: a Gauss-Newton step about their centroid, no branch; host only | | [solvers](solvers.md) |

## Boot and the loop

- main(): `Board_Early` (VTOR, ITCM copy), MPU, HAL, I-cache, clocks, MX
  inits, `Board_PwmInit` (gates idle first), `Board_CalInit`,
  `Board_BootInit`, dead time + RS485 baud from the record, the ADCs'
  linearity and offset calibration with AFE_ON up, timebase, `link_init`,
  the console's banner, thermal (AFE_ON off after), drive.
- Loop: `Board_StoKeepalive`, `Board_PowerPoll`, `Board_BootPoll` always;
  IMU/angle/DAQ/thermal polls only when the link is not mid-frame; then
  `link_poll` every pass, `Board_StoIdle` (WFI) while nothing is
  mid-frame, `Console_Poll` while Modbus does not own USART3.
- The drive's sample, in ADC3's interrupt once the triple is latched: the
  board's loop (`Board_CtrlTick`), the joint's (`Board_JointTick`), then the
  control law's step.
- Adding hardware: a row in `board_io.c` (`s_digital`, `s_parts`) + a probe
  case; `0x6D` answers from the row.
- New sources go in the root `CMakeLists.txt`, never
  `cmake/stm32cubemx/` (regenerated).

## Tools

```text
host/tools/target/  build_and_flash, current, find_board, flash_nodes, hot,
                    session
host/tools/bench/   one question to the board per script: pulse, switch, ..
```
