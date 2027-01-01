# Hardware

What a reading means. Authorities: `electronics/` (schematic, BOM,
pick-place) for what is fitted; `board/src/board_io.c` (pins, parts),
`board_adc.c` (channels), `board_cal.c` (scaling) for what the firmware
believes. Pins, channels and parts are answered by the bus (`0x6D`), not
tabled here. Nothing is measured against an instrument unless stated.

## MCU, clocks, memory

- STM32H753VIT6, 25 MHz crystal, PLL1 M2 N76 P2: SYSCLK 475, HCLK 237.5,
  TIM1 237.5 MHz. ADC kernel 37.5 MHz (0x45 reports). SPI2 kernel 190 MHz
  (PLL1Q), SPI4 118.75 MHz (APB2); both report their bitrate (IMU op 3,
  angle op 6). CYCCNT wraps every 9.04 s.
- I-cache on; D-cache off (record read back through a pointer; sample path
  data in DTCM).

| Region | Use |
| --- | --- |
| ITCM 64 K | sample-path code (`.itcm`, copied by `Board_Early`), ~34 K |
| DTCM 128 K | .data, .bss, 16 K stack, log ring; top 32 B = handover slot |
| AXI SRAM 512 K | `.buffers` (NOLOAD): 480 K DAQ ring, lent to the loop's state while idle (`Board_DaqLend`); the A1335's and the STO keepalive's DMA buffers |
| D2 SRAM 0x30000000, 288 K | application, linked to run here; header +0x400 |
| Flash 0x08000000, 128 K | bootloader |
| Flash 0x08020000, 1792 K | store: the application's sealed copy (BOOT.md) |
| Flash 0x081E0000, 128 K | calibration record, magic 'CX63', CAL_VERSION 16 |

## Conversions

- Phase: 2x 7 mOhm shunts = 3.5 mOhm, THS4551 gain 4.5455 -> 15.909 mV/A;
  100 A = 48 % of span. Schematic arithmetic, not spanned.
  Noise floor 0.35-0.41 A rms. Group delay 60 ns (simulation).
- DC link: 49.9 k / 2.2 k = 78.15 V FS, headroom on purpose. Not spanned: the
  -32 418 ppm was the converter's offset; 33.84 V at a supply's 34.
- NTC: NCU18XH103D60RB, R25 10 k, B 3380 K, vs 10 k 0.1 %. 30 mK
  resolution. Beside the V gate driver: 0.56 of the V patch's rise over the
  centre, as fast as the laminate.
- +5V sense 10 k / 10 k; Vgate 57 k / 10 k (ratio 6.70), traced.
- Differential channels are offset binary, 32768 = 0 V.

## Reference and AFE_ON

VREFBUF off; U2 REF2033 makes `+3V3_ref` and `+1V65_bias` (they track). PB2
AFE_ON powers AFE, reference, NTC divider, A1335, BNO085 and +5, the STO chain's
pilot detector (U16): off, the chain is down. On the unmodified bench board (R93
on +5, not 3V3D) AFE_ON removes the gate drivers' supply and PE15 follows AFE_ON
inversely. Off: mid-scale everywhere, NTC 25.00 C. The rail is reference
counted (`board_power.c`): host claim dropped after 10 s silence, others hold
3 s leases. main() raises the rail 100 ms at boot: each converter's linearity
and both offsets calibrate on the reference (CALFACT ~1000), and the thermal
observer starts on the thermistor.

## Gate stage

- TIM1 centre-aligned, 50 kHz, RCR 0 (update at both ends). CH5/TRGO2
  triggers injected ADC, lead 15 ticks. The drive, unskewed, runs RCR 1: the
  update at the overflow alone, the update interrupt off, the triples written
  from ADC3's interrupt 15 ticks past the overflow. BKIN = PE15 active low, AOE
  off, OSSI/OSSR on. Gate pins VERY_HIGH speed.
- Dead time: record `deadtime_ns` 60 -> DTG 15 = 63.2 ns (floor 20 ns, DTG
  max 127 = 535 ns). `.ioc` DTG 19 holds until the record loads. DTG 8's
  33.7 ns shot through dry, 42 ns did not; the simulation's
  worst corner is 65.4 ns.
- Op 1 alone sets MOE, at zero duty. Op 2 [+ period count], op 8 Q16.16
  dither, op 10 alternate, op 6 break bypass (reset restores). The thermal
  envelope drops MOE by the break's path.

## STO chain

The master (the host's end of A1/B1, UART5's pair) drives a common-mode
pilot, 1.5 V at 5 kHz from an amplifier (`sto.asc`'s PAM8406). U16C squares
the pilot at the zero cross (49.5 mV) and pumps Cinj through C101; U16B
dumps Cinj past TP67's 543 mV. U4 (TPS3840, VIT- 3.0 / VIT+ 3.1 V) on Cinj
lets RESET go 216 us after VIT+. PA10 KEEPALIVE toggles at 200 kHz (a 100 kHz
square wave) -> R72 330 / C71 100 nF -> charge pump into Clevel, clamped by
D10 at RESET's 0.8 Cinj; Q10A on Clevel releases U11 (FAULTOUT = PGD) at
1.55 V, trips at 1.52 V; FAULTOUT is PE15 (BKIN) and U9's enable for +15V7.
main() sleeps in WFI while MOE, DAQ and the A1335 transfer are idle and no UART
byte waits (`Board_StoIdle`). With AFE_ON low and MOE clear PA10 stays quiet;
with AFE_ON up or MOE set a non-circular TIM7 -> DMAMUX1 -> DMA1_Stream2 burst
(1024 edges in AXI SRAM at 200 kHz, 5.12 ms) drives GPIOA->BSRR without
touching TIM1_CH3, re-armed by main() on each pass once fewer than 768 edges
(3.84 ms) remain, so a stalled main() stops PA10 within 5.12 ms and drops
Clevel in ~130 us.
Cinj (PC1) = recovered pilot, Clevel (PB1) = integrator, both straight to the
pin: Cinj's 3.70 V is over VDDA and reads full scale.
The model (`world/src/world_sto.c`): released 1.54 ms after the
pilot, Cinj 3.70 V, Clevel 2.86 V (keepalive every 5 us; 2.49 V every 50 us),
+15V7 14.9 V; the pilot lost trips the chain in 0.8 ms, +5 in 0.1, the
keepalive in 0.13, PGD at once. `Coaxial63100.pilot(volts, hz)` sets an
emulated or simulated master's. `GateStage.interlock()` wants Cinj >= 3.0 V,
Clevel >= 2.0 V; the unmodified board reads 0.77 / 0.06 V, so the board's
sessions arm with `ignore_interlock=True`; the break stays in circuit once
the latch a low PE15 left with the AFE on is cleared (`GateStage.clear()`, the
AFE off).
`tools/bench/sto_probe.py` reads the chain.

## SPI sensors

- BNO085 (SPI2, mode 3, 2.97 MHz, CS PB12 held across header and cargo).
  Advertisement 276 B (`IMU_BUF` 320). NRSTN/BOOTN active low. H_INTN read
  before every transfer; WAKE (PS0) required for writes. Reports: 0x01 accel
  Q8, 0x02 gyro Q9, 0x03 mag Q4, 0x05 rotation vector Q14.
- A1335 (SPI4, /64 = 1.86 MHz, CS PE4; DMA1 streams 0/1, buffers in AXI SRAM).
  20-bit packet, stepped from main(). A reply answers the register asked up
  to three packets before (the bench; the manual says one): the poll asks ANG
  over and over and drops the first two replies after another register's; a
  read on demand asks four times. ANG 12 bits x 360/4096; TSEN 1/8 K,
  identifier 0xF; FIELD gauss. Register map from a reference implementation.

## Serial

USART3 PB10/PB11 -> ST-Link VCP, 115 200 (the recovery path). USART2, UART5
-> THVD1450 at the record's `link_baud`; RE tied low (each hears an echo);
UART5 termination on PE14.

## Calibration record

`board_cal.c` holds the ids, units and schematic defaults; `0x6E` dev 3
reads and writes the values. Ids 15-44 (motor, drive gains, dead-time table) are
placeholders until `tools/bench/commission.py` writes them. A stored record of
another version is refused, except the three before the firmware's (prefix
layouts), taken up with later fields at defaults.

## Thermal

`thermal/src/thermal.c`: 20 nodes, 30 edges, fitted to one camera campaign
(20 C room, 25 min per state; board is a dead patch of soldermask):

| State | board C | MCU | regulators | bridge | AFE |
| --- | --- | --- | --- | --- | --- |
| passive | 30.0 | +15.0 | +8.0 | +1.0 | +1.0 |
| AFE on | 31.1 | +14.2 | +8.1 | - | +5.9 |
| traffic | 31.4 | +13.6 | +7.6 | - | +5.9 |
| switching | 40.0 | +17.3 | +20.0 | +10.1 | 0.0 |

- **Network (`thermal_defaults`)**: 7 copper-laminate patches (`board`,
  `patch_u/v/w`, `patch_left/bottom/right`) share the measured bulk `8.33 K/W`
  (at `10 K` rise, `35 %` radiation, laminar quarter-power convection) and
  `49 J/K` (`tau 6.8 min`) by face area, joined by 12 in-plane sheet edges
  (`10..21`, `32-263 K/W`: one sheet conductance over the boundaries a
  quarter-millimetre raster of the disc measured). Ten component nodes
  (`driver_u/v/w`, `phase_u/v/w`, `mcu`, `regulators`, `afe`, `hotswap`)
  feed their patches through edges `0..9` (`12 K/W` per driver leg, `8 K/W`
  per shunt pair, `22.5` MCU, `15.0` regulators, `41.5` AFE, `12.0` hotswap).
  Three motor nodes (`winding`, `stator`, `rotor`) sit on edges `22..23`
  (`thermal_run_winding` splits winding `K/W` into `25 %` copper-to-iron on
  edge `22` and `75 %` stator-to-air; `2.0 K/W` stator-to-rotor on edge
  `23`), coupled to the rim patches by 6 mounting edges (`24..29`) and face
  radiation (`rad_board_stator`), both open on a bench.
- **Die ceilings & SOA (`thermal_budget`)**: nodes with `rth_die > 0` are
  judged on the die (`t + watt * rth_die`): `0.69 K/W` per `IAUCN10S7N021`
  FET (half a leg's watts each) against `175 C` (the record's
  `soa_limit_centi`, `inverter.T_J_MAX`), `3.8 K/W` AFE against `125 C`,
  `0.0 K/W` MCU (`125 C`); the shunts, regulators and hot swap `125 C`, the
  laminate `105 C`, the winding `120 C` (stator and rotor estimated at the
  winding's). Derating ramps linearly from `1.0` at `throttle_at` (`0.90` of
  the span, the record's `soa_throttle_ppm`, or `2 s` of hold left,
  `soa_lookahead_ms`) to `0.0` at the trimmed ceiling; a hard trip at the
  untrimmed `trip_c` drops the gates and pulls the cap to `0.70`
  (`THERMAL_TRIP_MARGIN`, `30 min` recovery). Housekeeping nodes (`undriven`:
  MCU, regulators, AFE) trip but do not throttle.
- **Loss model (`thermal_losses`, `thermal_power_estimate`)**: conduction uses
  DMA mean-square phase currents (`phase_sq`, `Board_SyncMeanSquare`) through
  `3.5 mOhm` (`WSHM2818` pair) on `phase_u/v/w` and `1.8 mOhm` (`25 C` typ) on
  `driver_u/v/w` with 2nd-order junction tempco
  `1 + 5.55e-3 (Tj - 25) + 1.78e-5 (Tj - 25)^2` (x2.24 at `175 C`); the hot
  swap carries the link current through `3.6 mOhm` (two FETs in series), the
  winding the phase currents through the record's phase resistance.
  Switching (`50 kHz`) scales the calibrated no-load `1.20 W` at `24.6 V` to
  the link by the closed-form nonlinear `C_oss` energy (`thermal_coss_energy`,
  `C_jo = 15.6 nF`, `V_j = 0.7 V`, `m = 0.45`) and adds `14 ns` V-I overlap,
  body-diode conduction over both dead times (`V_sd = 0.85 V`) and gate charge
  (`267 nC` at `15 V`, `85 %` buck). Static: MCU `0.666 W` (`0.49 W` asleep,
  AFE_ON low and the stage off), LDOs `0.534 W`, AFE `0.13 W` while on.
- **Online identification (`thermal_ident.c`)**: recursive least squares on
  the 3 thermometers (`NTC1` beside `patch_v` with `ntc_sees = 0.56`,
  `tau = 0.5 s`, sampled every `30 s`, plus the AFE and MCU dies; anchor
  `0.05 Hz`) fits 4 scales on the derived defaults (`air`, `capacity`,
  `spread`, `ntc`; `0.25`-`4x`) and the `ambient` (`C`), stepping `UNCERTAIN`
  -> `CONVERGING` -> `STABLE` by each scale's sigma and scaling `margin`
  (`0.80`..`1.00`) by `doubt`.
- **Executive, `hold_amps`, WEP & mounting (`thermal_run.c`, `thermal_app.c`,
  `machine/body/heat.py`)**: the `100 ms` slice (`board_thermal.c`, sub-stepped
  to `<= 0.25 s`) binary-searches (`10` halvings) the balanced 3-phase current
  `hold_amps` that keeps `THERMAL_HOLD_S = 0.5 s` to throttle, applies WEP
  override (op `14`) and airspeed (op `16`), and configures mounting boundaries
  (`thermal_application`: `still`, `airstream`, `enclosure`, `fan_sink`,
  `cold_plate`, `immersion_pao`, `immersion_oil`, `joint`, `air_sink`,
  `still_sink`: a bench's board with its heatsink on, H on the THERMAL OBSERVER). The
  board's own heatsink is on it in every craft (`THERMAL_APP_AIR_SINK`) and on
  the robot's joints (`THERMAL_APP_JOINT`): a 25 g finned aluminium plate over
  the power stage (`tools/render/board_sink.py`: from the middle hole to the
  rim, `7.9 mm` tall, `8.78 cm^3`, `127 cm^2` of skin, cut out `3 mm` round
  every screw terminal, `0.5 mm` clear of the capacitors on a small aluminium
  block a half bridge, one a shunt and one on each of the hot swap's two
  switches, glued with an epoxy that conducts heat and no current). A leg's
  switches go into it at `9 K/W` off their tops, its two shunts at `7.2` at the
  most (the middle leg's, whose blocks its terminal halves; `4.8` an outer's: `3.8`
  beside the `8` down the laminate), the hot swap's pair at `11`; it adds
  `22 J/K`, bridges `patch_u/v/w` at `8.6 K/W`, and cuts their air
  resistance to `0.31x` in rotor wash and flight airspeed and `0.40x` in still
  air, a joint's and a bench's. In
  `THERMAL_APP_JOINT` and `machine/body/heat.py`, the inverter disc mounts
  coaxially on the aluminium stator housing (`~250 J/K` body sink, `2.0 K/W` leg
  gap pads, `20 K/W` rim standoffs, `4.0 K/W` leg vias beside the plate's blocks - `2.8` a leg,
  `heat.into_joint` the three's -, forced gains per
  `sqrt(krpm)` `0.3` on the laminate and `0.5` on the body), while local
  clothing insulation (`thermals.CLOTH_AIR`, the build's `[cloth]`: denim on
  the legs, a cotton tee on the trunk and arms, ventilated by limb speed)
  scales the ambient air path seen by the thermal/WEP observer.
  `test_thermal_core` and `test_thermal_app` hold the Python mirrors to the C.
- **The drive's own junctions (`drive_thermal.c`)**: beside that observer the
  current loop has its own, three nodes from a leg's worst switch to what the
  NTC reads, and folds its clamp at `125 C`. `board_thermal.c` tells it, a poll,
  the NTC and a leg's way out as the board is mounted (`thermal_leg_path`:
  `12 K/W` in still air, `5.1` under the heatsink on a craft, `2.8` on a joint):
  the silicon's `0.5 K/W` stands, the rest of the chain goes by that. Told the
  laminate alone, every craft's drive stood at `55 A` while its board said `90`.
  `test_drive_core` holds the chain, `test_walked` the board and its stand-in
  alike.

## Other

- `host/coaxial/model/inverter.py` reads the board's entry of
  `host/machine/library/inverters.toml` (PWM, the dead time the modulator
  blanks, Rds(on), shunt, `rth_jc`, `tj_max_c`, the ceilings, the input
  stage) and carries the bench's power-stage numbers beside the entry, traced
  from the LTspice submodule `electronic_simulations`: the dead time
  (`63.2 ns`; the simulation's worst `65.4 ns`), the `C_oss` law, the AFE's
  `15.909 mV/A` and `60 ns`, the noise floor (`Q_RING` assumed 1.0).
- `host/tools/bench/` on the board: `commission.py` (characterise, budget,
  gains, decide, verify; `--arm` lets a step set MOE), `sto_probe.py` (the
  STO chain, a row a second), `deadtime_trim.py` (the dead time walked down
  until the supply says stop), `dry_heat.py` (the NTC's rise switching dry),
  `gate_supply_check.py` (the gate supply with AFE_ON low), `power_check.py`
  (the rail's reference counting), `pulse.py` (one pulse between two phases),
  `switch.py` (the gate drivers switched), `link_bench.py` (the link's
  throughput against the bitrate), `clock_drift.py` (the counter against
  UTC), `daq_adapt.py`, `daq_allchannels.py` and `daq_integrity.py` (the
  acquisition path), `analyze_phase_log.py` (a phase log scaled),
  `sysid_drives.py` (each drive on a bus identified).
- `render/models/coaxial_63100.stl`: 100 mm disc, 10 mm bore.
- `electronic_simulations/3d_models/Coaxial 63100.glb` (Draco,
  2 630 parts, read by their bounds): the laminate 100 mm round, 1.59 mm;
  parts 10.8 mm above (one of 10.4 x 13.7 mm at r 27 mm, a header 9.3)
  and 2.3 under, 14.7 mm in all. Five 11.5 mm terminals through the laminate
  at r 40-43 mm, 7.1 mm up: the phases' three side by side, the supply's two
  a quarter turn on; two 4.6 x 6.8 mm parts beside each phase's, r 34-45 mm.
  The power on the rim, the MCU inside 70 mm; the parts' boxes 4 338 mm^2
  on top, 860 under - a 70 mm disc is 3 848 a side.
- `electronic_simulations/3d_models/U8IILite 85KV.glb` (mm, 16 parts): the U8 II
  Lite: the can 87.1 x 26.95 mm, the stator 80.5 x 9.6 mm, the windings 11.1 mm
  tall.
