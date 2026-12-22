"""control's weighing between its parts: the robot's seat sat upright, its arms' hold, its weights.

    seat, hold, w_neck, w_base, w_hb, w_hb2, pelvic = upright.weighs(g, s, told, ask, sw, w_hop)

`machine.law.motion.control` calls it as `g['upright']`, in C bit for bit (`tools.cores.upright`, wbc_upright.c).
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body import gait
from machine.law import impedance, latent, modal, stride
from machine.moves import emancipation, leap
from machine.senses import observer
from machine.stack import wbc
from machine.texts import ortho

#: The robot's arms' modes, its hold's (`ask['hold']`), and the gait gain ceiling for rest weighing.
ARMED = np.array([modal.ARMS, modal.REACH, modal.ELBOWS])
GAIN_MAX = gait.table('impedance')['upright_gain_max']


def weighs(g, s, told, ask, sw, w_hop):
    """control's weighing between its parts on the robot's session `g`, its state `s`, what it is `told` and its
    `ask`: its seat sat upright, its arms' hold, its neck's, its base's and its hop's weights, and whether its
    pelvis bears."""
    st, out, pelvis = g['st'], g['out'], g['body'].pelvis
    bears = np.array(g['loads']) >= leap.TOUCH_N
    isch, pal = emancipation.SEAT_ROWS[0], latent.MANIFOLD.start + ortho.PALMAR
    pelvis_up = sum(float(c['f'][1]) * float(int(c.get('body', -1)) == pelvis) for c in s.get('contacts', ()))
    isch_w = min(1.0, float(told[isch]) / max(0.5 * float(told.sum()), observer.TINY))
    borne_w = min(1.0, pelvis_up / max(impedance.PROP_ON * float(g['fr'][modal.WEIGHT]), observer.TINY))
    pal_due = max(float(told[ortho.PALMAR]), float(st[latent.TO][pal]), float(g['tab'][:, pal].max(initial=0.0)))
    up = float((~bool(bears.all())) & (pal_due <= 0.0) & (float(ask.get('reclined', 0.0)) <= 0.5)
               & (float(st[latent.TO][latent.ZMP]) < 0.5) & (abs(float(out[latent.SLID])) <= 1e-6))
    hold = max(1.0, float((out[latent.KS][ARMED] / g['rest'][latent.K][ARMED]).max()))
    w_gait = min(1.0, max(0.0, (GAIN_MAX - float(st[latent.NOW][latent.GAIN])) / GAIN_MAX))
    w_drive = min(1.0, abs(float(st[latent.TO][latent.AMP][modal.DRIVE])) / stride.STIRS)
    w_arms = min(1.0, abs(float(st[latent.TO][latent.AMP][modal.ARMS])) / stride.STIRS)
    foot = min(1.0, max(0.0, float(out[latent.HELD]) - 1.0))
    # a sole up while borne is no stride: counted one, lying back the robot's neck let go and flexed at 1034
    # deg/s
    strides = float(g['a'][modal.STRIDES]) * (1.0 - float(g['a'][modal.BORNE]))
    rest = (1.0 - strides) * w_gait
    w_base = sw * max(w_hop, rest)
    # the robot's neck holds pitch through a brake and its blend into stand (`NOW[GAIN]`), and when seated;
    # arms brace against reversal whip and stance transitions in proportion to squared floor grip, staying free
    # as reaction inertia on slippery floors
    g_on = max(float(st[latent.TO][latent.GAIN]), float(st[latent.NOW][latent.GAIN]))
    brake = foot * (1.0 - w_drive) * g_on
    held = g['held']
    grip_s = min(1.0, max(0.0, min(float(held[0]), float(held[1])) / wbc.MU))
    active_arm = max(float(g.get('_w_back', 0.0)), ((1.0 - w_hop) * (foot * strides)) * w_arms)
    hold = max(hold, 1.0 + wbc.ARM_BRAKE * (grip_s * grip_s) * active_arm)
    w_neck = sw * max(w_hop, max(rest, brake))
    pelvic = any(int(c.get('body', -1)) == pelvis for c in s.get('contacts', ()))
    return float(isch_w * borne_w * up), hold, w_neck, w_base, w_hop * w_base, w_hop * w_base, pelvic
