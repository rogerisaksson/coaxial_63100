# Bench

The bench board: the ST-Link's port and SWD, a 23.9 V supply, no magnet
behind the A1335 (FIELD 3 G), no scope, meter, camera or RS485 segment; what
that bench measured is in [FINDINGS](../FINDINGS.md). Each item says what the
rest needs.

- **25 kHz under a 63 V drive**: a hover's heat is the dry switching of the
  board's legs, 6.45 W of 9.4 (envelope.md); the bench's dry rise halves at
  25 kHz. DOD: TIM1's period and the law's ts from the record; the ripple on
  a 33 uH winding measured; a hover's legs at that rate. Needs: the record's
  field in the firmware, a 63 V supply, a winding and a scope.
- **Bootloader**. Loads over the ST-Link's port seal the store and the
  application names each image. DOD: a power cycle runs the store at unit 1
  on the bench; the prefix search's real collision seen; 10 Mbit on the
  bench adapter. Needs: a hand on the supply, two nodes on a bus, an RS485
  adapter.
- **From D2 SRAM**. DOD: the ITCM sample path under the drive; LOOP and
  `__sbrk_heap_end` stable an hour. Needs: the drive armed on a winding.
- **Drive**: a current loop closed through a winding,
  `tools/bench/commission.py` past the dry run. `--step afe` reads 0.344 A
  rms a phase with the gates off, the interrupt 5.8 us. DOD: record ids
  15..44 measured. Needs: a motor on the phases, the stage armed.
- **SOA path**. Dry `budget()` reads over the wire (thermal.md). DOD: a gate
  proof with a lowered ceiling and a load run on target;
  `Board_SyncMeanSquare`'s ISR cost measured. Needs: the stage armed, a load.
- **Thermal observer at short periods**: the NTC anchor inverts a standing
  miss x1.8. DOD: `tools/bench/power_check.py` at 1-5 s keeps the observer's
  patches. Needs: the stage armed with the STO bypass, the operator's to
  start.
- **STO chain** (`tools/bench/sto_probe.py`): R93 to 3V3D, a master's pilot
  on RS485, one arm with neither bypass. The TIM7 + DMA1_Stream2 burst on
  target reads as Renode's. DOD: on the bench as on the emulator; one
  transient of `sto.asc` at 0.7 and 2.2 V within the model's windows. Needs:
  R93 moved, a master on RS485, a scope.
- **DMA and WFI**. The A1335 by DMA reads 995.5 a second idle; CYCCNT runs
  through WFI, the board -10.89 ppm against UTC. DOD: the gate supply back
  after an idle's paused keepalive; ADC3's injected end off HAL's handler;
  RCR 1 on the scope. Needs: the stage armed (Vgate reads with AFE_ON up
  alone, which takes the supply away), a scope. The poll held through a
  frame (FINDINGS, A1335) is open beside these.
- **Scope**: counted hold, dead-time skew, `Q_RING`. DOD: each on the scope.
- **Thermal**: a camera under load, a thermocouple on a winding, the
  supply's amps dry. DOD: the ceilings measured; the room found on the
  laminate's two nodes; `thermal_app.c`'s tables fitted in each.
- **Spans**: phase gain, the DC link. DOD: by a DMM.
- **`CMD_LINK_SHARE_PCT`** 75. DOD: measured on a populated RS485 segment.
- **The test line's limits** (`testline/plans/coaxial_63100_fct.yaml`).
  DOD: measured. Needs: a repeatability study on the line's own instruments.
- **Drive identification on COM4** (identification.md): a bench drive on
  COM4 swung by `tools/bench/sysid_drives.py` and `coaxial.control.identify`.
  DOD: J, b and gravity measured on a bench drive on COM4. Needs: a geared
  motor with its magnet behind the A1335; the torque constant against the
  wear estimate's comes from the same swing.
