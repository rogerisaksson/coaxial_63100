/** world_sto_parts.h - The STO chain's parts as sto.asc draws them: values, thresholds, models. */
#ifndef WORLD_STO_PARTS_H
#define WORLD_STO_PARTS_H

/* kT/q at LTspice's 27 C. */
#define VT          0.025865

/* The master (sto.asc): its amplifier's bias and rails, the coupling caps C4 and C5 in series,
   the loop through R8, R9, its split termination R4 || R5, the far end's R10 || R11 and the
   caps' ESR, closed through the far end's disturbance (sto.asc's CMNOISE, 100 kHz); the pair's
   common mode is that disturbance and the loop's current in R10 || R11. */
#define PILOT_BIAS  1.65
#define PILOT_TOP   5.0
#define LOOP_C      20e-6
#define LOOP_R      68.19
#define FAR_R       30.0
#define NOISE_HZ    100e3

/* The pickup: R36 || R37 and R53 about C75 into TP67, R40 and R89 (from +5), C103 there, the
   clamp D3 and D4; the band-pass C70, R41, R44 || C98, R45 || C99; U16C at R88/R86 of +5, R123
   its hysteresis. */
#define PICK_R      7.2e3
#define C75         33e-9
#define R40         10e3
#define R89         1e6
#define C103        150e-12
#define C70         10e-9
#define R41         3.3e3
#define R44         15e3
#define C98         1.2e-9
#define R45         33e3
#define C99         1.2e-9
#define R123        3.01e6
#define ZERO_CROSS  (1e3 / 101e3)
/* U16B's threshold: R73 from +5, R87 to ground, R122 from its output - 543 or 171 mV. */
#define R73         39e3
#define R87         1.5e3
#define R122        18e3
/* U16, TLV3492 as its macro-model: an input pair's 1 uA tail into 25k, full at 39 mV, 0.2 mA/V
   onto 9 pF and 3.5 Mohm, clamped 2.5 V either side; the output follows that node's sign. */
#define CMP_SLEW    (1e-6 * 25e3 * 0.2e-3 / 9e-12)
#define CMP_FULL    0.039
#define CMP_LEAK    (1.0 / (3.5e6 * 9e-12))
#define CMP_RAIL    2.5
/* The charge path R54, C101, D12 from ground, D11 into Cinj; the discharge path D13, R55. */
#define R54         2.2e3
#define C101        47e-9
#define R55         220.0
/* Cinj, leaky integrator #1: C102, R96, R43 from +3V3D, U4's own 350 nA. */
#define C102        100e-9
#define R96         33e3
#define R43         220e3
#define U4_A        350e-9
/* U4, TPS3840PL30: VIT- 3.0 V, VIT+ 3.1 V, 1.5 V to act at all; CT (its 129 pF and C105's
   220) charged at 1.99 uA to 1.23 V, 216 us; a fall under VIT- acted on 30 us late; RESET at
   0.8 VDD through 1 ohm, or ground through 50. */
#define VIT_LO      3.0
#define VIT_HI      3.1
#define VDD_MIN     1.5
#define CT_SLOPE    (1.98727e-6 / (129.25e-12 + 220e-12))
#define CT_TRIP     1.23
#define FALL_S      30e-6
#define RESET_HIGH  0.8
#define R_UP        1.0
#define R_DOWN      50.0
/* The keepalive's pump: R72, C71, D15 from ground, D14 and R95 into Clevel, D10 onto RESET;
   Clevel, leaky integrator #2: C106 and Q10A's gate, R98. */
#define R72         330.0
#define C71         100e-9
#define R95         27.0
#define C106        10.26e-9
#define R98         18e3
/* Q10 (SSM6N815R: Vto 1.8, Kp 4.5, ksubthres 0.1, Rd + Rs 55 mohm), R93 from +3V3D, R92 on
   +15V7. */
#define VTO         1.8
#define KP          4.5
#define KSUB        0.1
#define R_DS        0.055
#define R93         15e3
#define R92         3.9
/* U11, NL7SZ97: Y = C ? A : B, A grounded, Schmitt inputs at 0.64 and 0.36 VCC, 16 ohm into
   R34's 1.5k. */
#define VCC         3.3
#define SCHMITT_HI  (0.64 * VCC)
#define SCHMITT_LO  (0.36 * VCC)
#define FAULT_HIGH  (VCC * 1.5e3 / (1.5e3 + 16.0))
/* U9 as sto.asc's S1 and V5: 15.5 V through 2 ohm, on over 1.1 V at EN and off under 0.4; C9
   and R28 the rail's capacitance and the drivers' draw. */
#define RAIL15      15.5
#define DCDC_R      2.0
#define EN_ON       1.1
#define EN_OFF      0.4
#define C9          30e-6
#define R28         50.0
/* PGD: the LM5069's UVLO and OVLO pins at 2.5 V on R20, R19, R21 (82k, 8.2k, 3.3k), its 21 uA
   of hysteresis through the divider's top. */
#define UV_ON       20.3
#define UV_OFF      18.6
#define OV_OFF      70.8
#define OV_ON       68.9

#endif /* WORLD_STO_PARTS_H */
