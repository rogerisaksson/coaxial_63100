# Findings: the discrete phase margin

How near each of the robot's loops is to swinging by itself, on the bench and
on the robot ([kernel](kernel.md), [insert](insert.md)).

## The discrete phase margin

`machine.law.margin`, `tools/sim/margin.py`: the text's lock-in at 15, 22, 30
and 38 Hz on the robot's loop broken at a drive's torque, standing, 0.5 N m. The
four at once beat 7-8 Hz apart through the lock-in's 250 ms leak, 9 % of each in
the others': each frequency in turn, 1.5 s. A known loop (a PD on an inertia,
the torque 3 ms late) read within 0.11 dB and 1.7 deg.

| loop | 15 Hz | 22 Hz | 30 Hz | 38 Hz |
| --- | --- | --- | --- | --- |
| ankle | -7.9 dB, 1 deg | -0.6, 164 | -5.0, -177 | -7.8, -174 |
| knee | -17.0, 149 | -22.5, 25 | -23.7, 25 | -25.2, 25 |
| hip | -21.4, 65 | -26.0, 52 | -26.0, 22 | -26.9, 14 |
| shoulder | -26.3, 92 | -30.1, 87 | -36.0, 73 | -40.5, 70 |
| spine | -15.5, 122 | -21.5, 50 | -25.5, 35 | -29.2, 27 |
| hip walking, gearboxes in | +9.2, -114 | +3.2, -101 | -4.1, -171 | -9.9, -163 |
| ankle walking, gearboxes in | -21.5, -57 | -17.5, -137 | -25.0, -178 | -14.8, -178 |
| knee walking, gearboxes in | -17.2, -44 | -9.7, -130 | -11.2, -142 | -14.3, -169 |
| shoulder walking, gearboxes in | -0.0, -111 | -5.6, -153 | -14.0, -171 | -21.1, -173 |
| spine walking, gearboxes in | -8.0, -38 | -2.7, -103 | -8.7, -144 | -8.1, -173 |

- Rigid, every loop past -3 dB keeps the margin; the phase of the robot's ankle
  turns through 180 deg between 15 and 22 Hz, the gain margin there 7.9 dB.
- The robot's gearboxes in (`physics.BOXED`): the hip's loop at 22 Hz +3.9 dB
  with 24.8 deg - the text's rollback, K_d and gamma to 0.65. At 1 N m the same
  hip +0.2 dB, 88.8 deg: the gearboxes' play, the loop's gain rising as the
  probe sinks into the play.
- With the probe off u = c and the lock-in reads L = -1, 0 dB at 180 deg at
  every frequency, whatever the robot's torque. Walking, the gait's own torque
  at 30 Hz swamped a 1 N m probe: every leg loop read 0 dB near 180 deg there,
  alike at 0.25-1 N m - that attractor, not a crossover. The tool locks in on
  the probe's own response, each pass less the same pass with the probe off (the
  robot's session deterministic); standing the tool reads as before.
- Walking so (`--walk`), gearboxes in: no loop past -3 dB under 38 deg - the
  robot's hip +9.2 dB at 15 Hz with 66 deg and +3.2 at 22 with 79, read within
  0.5 dB and 9 deg at 0.5 and 1 N m; the shoulder at crossover at 15 Hz with 69
  deg; the rest under -8 dB. The text's rollback is not live as the robot walks,
  K_d and gamma 1.00; standing with the gearboxes in, the rollback is live,
  0.65.
- The insert's D low-pass (`filter-derivative-channel`, a second-order
  Butterworth at 42 Hz) lags 45.6 deg at 22 Hz and 30.1 at 15: the walking
  margins of the robot's hip, 79 and 66 deg, go to 33 and 36, under the text's
  38, and the hip's standing 24.7 with the gearboxes in goes under 0 - the
  turning walk the low-pass felled alone (scenarios item 10). The cutoff that
  keeps 38 deg at both walking is 46 Hz; standing with the gearboxes in no
  cutoff does.
- On the loop (`margin.monitor`, laid by `sprung.laid` with the gearboxes
  in): the probe rides the 1 kHz C pass (`wbc_beat_drive`, `probe_at`), one
  board's feed and no frame more; rigid, laid by default, the probe moved the
  low chair's errand off course (test_errands) and no loop needs it. Taking
  `c_law` out cancelled `world.motor` (`u`, dead probe -6000 dB) and tore out
  333 Hz law feedback at 22 Hz (+162 deg flip). Locking in on `u` and `u - d`
  over two ~0.60 s whole-cycle Hann half-turns with bipolar reversal at the
  1 kHz stride lag (`LAG_CAP = 1500`) and play-clearing amplitude (3.24 N m
  hip/knee/spine, 4.62 ankle, 1.54 shoulder) catches a dead probe at 0 dB /
  0 deg (0.35 / 0.50), matches `tools/sim/margin.py` within 0.2 dB / 0.4 deg
  standing and across steady walk (`(1.00, 1.00)` on all five, tilt 3.01 deg
  at 31.5 s), and scales `g['wo']` with `K_d` and `gamma` (`wo = 250` boxed
  hip: +1.5 dB / -167.1 deg -> 0.35 / 0.50 -> -8.8 dB / +98.9 deg at 22 Hz,
  -10.8 dB / +64.4 deg at 30 Hz).
- Walking, the tool read worse than what it was to judge. From one start of the
  sweep to the next the hip at 22 Hz lay 1.9 dB and 12 deg off itself, the
  monitor 1.2 dB and 4 deg, so the two met their limits (2.5 dB, 10 deg) about
  every other time. The tool's lock-in forgets in 0.25 s, so the tool heard the
  stance or the swing a tone ended in. A tone is heard over one whole stride
  now, fed three times as strong: 0.5 dB and 3 deg, the two readings within
  1.3 dB and 8 deg of each other at 14 starts of 14. Five times as strong the
  sine parts the fed walk from the unfed one, and the tool reads worse again.
- On the robot, five joints in turn on its own sine, the monitor read the
  walking hip at 22 Hz 76, 58, 65 and 51 deg over four rounds, and from the
  third rolled K_d and gamma back to 0.86 on a loop the tool reads whole. Three
  times the sine rolled them to 0.60 in the first: 14 N m at the ankle is felt
  in the walk. Open: of a stride its two half-turns hear one part twice.
