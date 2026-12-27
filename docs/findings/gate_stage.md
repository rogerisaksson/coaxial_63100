# Findings: the gate stage

The board's gate stage, measured on the bench: how it lets the bridge go, its
dead time, its heat with nothing on it, and the STO chain that arms it. The
board's other findings: [FINDINGS](../FINDINGS.md).

- Release on a zero triple with MOE up turned the three low sides on: a
  short across the windings. On native 865 rpm stopped in 1 s at 31 A rms;
  from 1 979 rpm the short's first peak tripped the drive; the core's model
  606 -> 60 rpm in 0.5 s at 43 A. Fix: release with CCER's six enables
  clear, OSSR holding each output inactive (bridge open); closed on the first
  triple: 607 -> 589 rpm on the drag's 589, 0 A. The model summed omega in
  float, 2.6 ulp a sub-step at the flywheel's drag, 4.2 % more off a coast;
  compensated.
- Armed again after a break, the stage drove what it drove before it: a
  fraction of 30, 20 and 10 % (713, 475 and 238 ticks) and an alternate came
  back with nothing asked, by op 1 and by the host's own arming alike, and a
  counted hold counted on. The break clears MOE in hardware, and no code took
  the pattern the update interrupt writes. Arming lets the stage go whole
  first (`Board_PwmEnable`): zero from each of four ways of driving, on the
  board's own C (`walked_board_kit`) and the stand-in (`walked_twins_kit`).
- A lease ran on past the stage it was for: 5 s after the host switched that off
  the lease lapsed, put back the break the host had bypassed since, and told a
  lapse no stage had. An armed stage's alone now (`Board_PwmLeasePoll`).
- 30 ns dead time truncated to 29.5 ns (7 DTG) tripped the supply's OCP.
  Rounding is up: 8 counts = 33.7 ns.
- Two gate stages 15 C hotter than the third: gate pins at CubeMX LOW speed;
  VERY_HIGH since. Found by a 600-sample pin count and a register dump.
- Gate short probe: the neighbour follows within 76 ns; pull-down ~40 k.
- Alternate (op 10) proven: 12 mid-run reads, both triples,
  scope. A zero triple every other period is not half frequency: the pulse
  sits on the underflow, two quarter pulses a period, the same edges.
- Dry, three legs at 50 %, 63 ns dead time, rested, 60 s: NTC rise, K, at 50
  / 25 kHz below; armed without an edge 0.6 K. A 25-50 kHz staircase at 33.8
  V, 60 s a step: 55.7 C, no knee. At 33.7 ns 11.5 K at 24.2 V for 63 ns's
  8.2: 0.66 W through both FETs; 42 ns as 63 ns at 24 and 34 V
  (`tools/bench/dry_heat.py`).

| Link V | 50 kHz | 25 kHz |
| --- | --- | --- |
| 24.2 | 8.2 | 5.1 |
| 33.8 | 9.9 | 5.4-5.9 |
| 43.8 | 13.0 | 6.3 |
| 53.8 | 14.6 | 8.2 |
| 60.8 | 17.7 | 9.2 |

- In the rig's free air at 23.9 V (`dry_heat.py --cool`): 7.35 K at 50 kHz and
  3.84 at 25, 60 s each; 301 s at 50 kHz 36.65 to 50.97 C, the model's still air
  12.7 K from idle for a measured 14.3. The board's cooldown 7.04 K over 55 s
  and 9.20 over 250 (rms 0.06 K), half the way back in 71 s where the model's
  still air has 140: 5.1 K/W on the board's 49 J/K against 8.33.

- The unmodified board arms with the break in circuit: AFE_ON low, PE15 high
  at once, the latch's low cleared (op 5), MOE. 300 s and twenty 60 s runs,
  no trip; `switch.py` does so.
- STO interlock: Cinj 0.77 V, Clevel 0.06 V against 3 V. The
  keepalive latch holds a few hundred microseconds.
- STO chain modelled from `sto.asc` (`world_sto.c`):
  + Nominal pilot: Clevel settles at 2.86 V, under the interlock's 3.0 V; D10
    clamps the pump at RESET's 0.8 Cinj. The interlock needs 2.0 V now, Q10A
    releasing at 1.55 V. Cinj's 3.70 V exceeds VDDA on PC1 and reads full scale.
  + Clean bus: releases from ~0.9 V at 5 kHz (`sto.asc`'s note: 0.7); TP67
    tops at 0.52 V against U16B's 0.543: no high cutoff (the note: off from
    2.2 V). With the 1.8 V CMNOISE TP67 reaches 0.547 V at 2.2 V for ~1 us,
    under the TLV3492's slew.
- Keepalive starved whenever main() blocked > ~120 us: an ADC burst 1.4-6.9
  ms, the gate probe's settles 348 us, a thermal slice at -O0 236 us. Pumped
  now at each conversion, settle and thermal step; the thermal core at -O2
  as the drive. The identification's shadow step still holds main() 130 us
  every few hundred ms: a FAULTOUT glitch the break latches when armed with
  neither bypass.
- Renode's pacing (idle core at 100 MIPS, main() skipped under the drive)
  stretched the keepalive's gaps in virtual time. The emulated chain runs on
  the part's time: 475 MIPS, sleeps whole.
- TIM7 + DMA1_Stream2's burst on the board, AFE_ON up, main() asleep between
  SysTicks (`sto_probe.py`, 60 s): 200 057-200 108 pulses a second, the worst
  gap 2 375 cycles (5.0 us), Renode's figures. The unmodified board's chain:
  Cinj 1.003 V, Clevel 1.515-1.523 V, at Q10A's trip; AFE_ON low 8 s, no
  charge on Vgate 28 ms after (`gate_supply_check.py`).
