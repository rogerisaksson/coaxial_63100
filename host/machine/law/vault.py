"""The robot's hip over a standing leg: the arc about its ankle, or held where its heel rises for.

    risen = vault.vaults(legs, v, shod, along, propped, pressed, axial_m, hips_by, low, high, reach, duck, heeled, striding, asked, kp, kd,
                         full, dt, hold)
    vault = vault.vaulted(xi, c, flat, stood, om, asked)   # s: till its centre is a reach past a standing sole

Arrays in, arrays out and no branch (tests/test_ortho.py); `machine.law.impedance` renders with it, the
robot's heel's rise and the height it reaches for from `machine.law.rocker.heels`.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body.compile import G_M_S2 as G
from machine.law.poise import BIG, TINY, clip
from machine.law.stride import ALONG, EDGE_RAD, REACH_M, UP


def vaults(legs, v, shod, along, propped, pressed, axial_m, *, hips_by, low, high, reach, duck, heeled, striding, asked, kp, kd,
           full, dt, hold):
    """Each standing leg's hip's acceleration up, m/s^2 (2,). Over a flat sole, as the leg's length (`legs`:
    hip from ankle, length, rate) follows `pressed` (the axial spring's, units of `axial_m` m a unit of the
    robot's centre's, `hips_by` of its hips') while its hip arcs over the ankle: what the
    robot's going over it (`v`, the robot's own; `shod`, the sole's) and it `along` ask give taken off,
    by how far over the ankle the hip is (`low` m at least). A leg's heel asked up (`heeled`, in full from
    EDGE_RAD) in a stride's lone stance (`striding`, 0 to 1: the other sole swinging - not the double support,
    where this leg unloads and its knee folds for its swing: held through it, the robot's knee left the floor
    at 18 deg and its hip swung it at 170 N m; nor a leap's toe landing, nor a throw's), as holds the
    hip at the height the heel rises for (`heels`' `reach` over the floor, `duck` m down and its rate; `high`
    the hip over the floor) on that spring (`kp`, `kd`): vaulting about a still ankle while the heel rose, the
    loop asked the robot's centre down 2.4 m/s^2 as the ankle came up 4, its trailing knee folded 21
    -> 30 deg before each landing and its hip came 3.6 cm low to it; held at a leap's toe landing, its
    damper threw the robot's falling centre back up 19 m/s^2 and it bounced onto one sole (8 of
    test_leap's 23). And only while the robot's drive is asked (`asked`, its amplitude as the text has it,
    `latent.ASKED`): none asked, the leg rolls over on the arc - stopping from the robot's march, the robot's
    stance leg vaulted its 0.82 -> 1.24 m/s (knee 44 -> 5 deg, heel 43) into a landing at 3.48 of the
    robot's weight. Gated on the robot's speed over the pace `stride.cruises` reckons instead, its
    march, 15 % faster than that reckoning, lost 15 % of its hold and the 143 N m/rad leaf's squatted to 52-89
    deg; on the ask over the sway running, rhythm.modulated's re-asking of the drive every pass of a turn cut
    the hold through the turn and its stop fell (143 leaf's turns 9/9 -> 8/9). A leg's length stretched no faster,
    near its `full` length - its knee straight -, than gravity stops it there in a pass (`dt`), where the rows
    hold the robot's polygon (`hold`, `latent.HELD`, whole from 1; a throw lets it go): pushed on past it, the
    robot's walk on a world 15 % off its figure misfit its trunk's model by 2.3 N m; held through a throw, the walk's
    leap cleared 36.8 mm under its soles."""
    push = 1.0 - (np.abs(asked) <= TINY)
    la = blas.mm(legs[0][:, :2], along)
    free = -axial_m * hips_by * pressed
    stretch = free + clip(hold, 0.0, 1.0) * (np.minimum(free, (np.sqrt(2.0 * G * np.maximum(full - legs[1], 0.0)) - legs[2]) / dt) - free)
    arc = ((legs[2] * legs[2] - (libm.sq(v - shod)).sum(axis=1) - np.maximum(la, (1.0 - propped) * la)
            + legs[1] * stretch) / np.maximum(legs[0][:, UP], low))
    held = kp * (reach + duck[0] * hips_by - high) + kd * (duck[1] * hips_by - hips_by * v[UP])
    return arc + striding * push * clip(heeled / EDGE_RAD, 0.0, 1.0) * (held - arc)


def vaulted(xi, c, flat, stood, om, asked):
    """How long till the robot's centre `c` is a leg's reach (REACH_M) past a sole that stands (`stood`),
    along its way (2-d `flat`, the soles' places), s: its inverted pendulum's from where it is and where its
    capture point `xi` is, told to stop - its rows asking no drive (`asked`), as its landings' cruise has it;
    BIG while they ask one (its walk's own steps), with no sole standing or its capture point not past one.
    A swing landed after that lands no further ahead of the robot than its reach while the sole it stood on
    is further behind, its centre lower and its knee bent: told to stop as its walk sped up, as a swing
    began over a sole set short (0.04 m ahead), the robot vaulted that sole 0.454 m behind in the swing's
    0.42 s, landed 3.6 cm low on a knee bent 38 deg (8 a stop out of its walk's pace), stopped in 0.16 s
    and fell back - 10 of 36 phases."""
    way = np.copysign(1.0, xi[ALONG] - c[ALONG])
    past, lead = way * (c[ALONG] - flat[:, ALONG]), way * (xi[ALONG] - flat[:, ALONG])
    root = np.sqrt(np.maximum(REACH_M * REACH_M + (lead - past) * (lead - past) - past * past, 0.0))
    due = libm.log(np.maximum((REACH_M + root) / np.maximum(lead, TINY), 1.0)) / om + BIG * (1.0 - stood)
    return np.minimum(due[0], due[1]) + BIG * (np.abs(asked) > TINY)
