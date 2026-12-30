"""The robot's poise on its latent loop: its ZMP into its soles' polygon, and which soles stand.

    low, high = poise.boxes(flat, edge, tilt)       # each sole's box, along and across (2, 2)
    zmp = poise.ignited(zmp, xi, flat, om, beat, stood, was, need, own)   # a rhythm's first swing on its orbit
    at, zmp = poise.stands(zmp, xi, low, high, om, held, up, swaying, beat, bears, at)

Arrays in, arrays out and no branch (tests/test_ortho.py); `machine.law.modal` renders with it. The robot's
ZMP as its springs ask it is brought into the robot's soles' polygon - and, the polygon the robot's
support's, to where its capture point stays in it (`maintain_zmp`). Where each sole is in its step is one value
(`machine.law.soled`); here is read what the floor says of it - whether it is there (`leap.standing`), and whether a sole
goes: one asked up once that ZMP lies in the other, one on its leave once the other stands where it came down.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import gait
from machine.law import soled
from machine.moves import leap
from machine.body.figure import BALL, HEEL, SOLE_HALF

#: A sole out of the polygon; a sway of nothing.
BIG, TINY = 1e3, 1e-9
#: The robot's soles' half length, its figure's.
HALF_M = (BALL + HEEL) / 2.0
#: The robot's poise's numbers, its build's (`[gait.poise]`, `machine.body.gait`).
_G = gait.table('poise')
#: The robot's ZMP kept this far inside a sole's edge, m, and its capture point let toward an edge no
#: faster than its room there over CAPTURE_S.
MARGIN_M, CAPTURE_S = _G['margin_m'], _G['capture_s']
EXTENT = np.array([HALF_M - MARGIN_M, SOLE_HALF - MARGIN_M])
#: A sole stands by `leap.standing`, unless it is asked up: over LIFT_EPS of the lift's
#: unit, it leaves the floor once the robot's ZMP as its springs ask it lies in the other sole's
#: box, GATE_M past its edge at most.
LIFT_EPS, GATE_M = _G['lift_eps'], _G['gate_m']
#: A sole EARLY of its sweep ahead of the robot that bears is down, wherever its swing is.
EARLY = _G['early']
#: No step placed.
UNPLACED = np.zeros(2)
#: Each sole has all of its load.
TOOK = np.ones(2)
#: Along the robot's way, of along and across.
ON = np.array([1.0, 0.0])


def clip(x, low, high):
    """`x` no lower than `low`, no higher than `high`."""
    return np.minimum(np.maximum(x, low), high)


def boxes(flat, edge, tilt):
    """(low, high), each sole's box (2, 2: along, across) round its middle `flat` - along,
    its edge alone as far as it stands on it (`edge`: 1 its ball, -1 its heel), pitched
    `tilt`."""
    on_edge = edge[:, None] * ON
    mid = flat + on_edge * HALF_M * libm.cos(tilt)[:, None]
    return mid - EXTENT * (1.0 - np.abs(on_edge)), mid + EXTENT * (1.0 - np.abs(on_edge))


def spanned(lo, hi, prop):
    """The box `lo` to `hi` grown over what bears the robot off its soles as far as it does: `prop`
    its (low, high, how far)."""
    low, high, by = prop
    return lo + by * (np.minimum(lo, low) - lo), hi + by * (np.maximum(hi, high) - hi)


def into(zmp, xi, lo, hi, om, share):
    """`zmp` in the box `lo` to `hi` - `share` of the way to where the robot's capture point `xi`
    stays in it."""
    plain = clip(zmp, lo, hi)
    viable = clip(clip(zmp, xi - (hi - xi) / (om * CAPTURE_S), xi + (xi - lo) / (om * CAPTURE_S)), lo, hi)
    return plain + share * (viable - plain)


def ignited(zmp, xi, flat, om, beat, stood, was, *, need, own, spot=0.0):
    """`zmp` (along, across) put where the linear inverted pendulum brings the robot's capture point `xi`, by the
    time a standing sole's skipped window ends (`stride.beat`: unbegun past EARLY, no step needed - the other sole's
    swing comes then), inside that sole across by the soles' width over e^(omega T) + 1, where the first swing begins on
    its orbit, and along up to that sole: there on the `spot`, else no further ahead than that. Asked whether that sole
    stood ahead of `xi`, a stand's within a hair of it, the first push of a walk came at once or 0.12 s late by 0.1 deg
    of its heading, its first step 7 or 3.5 cm (docs/findings/scenarios.md)."""
    sweep, phi, phi_w, turns, stepping = beat
    held = own * stepping * (phi > phi_w - np.pi) * (phi < phi_w) * (stood > 0.5) * (was <= 0.5) * (need <= TINY) * (sweep > EARLY)
    spin = np.maximum(turns, TINY)
    grown, orbit = libm.exp(om * (phi_w - phi) / spin), libm.exp(om * 2.0 * phi_w / spin)
    target = ON * np.maximum(xi[0], flat[:, 0])[:, None] + (1.0 - ON) * (flat + (flat[::-1] - flat) / (orbit + 1.0))
    placed = xi + (xi - target) / np.maximum(grown - 1.0, TINY)[:, None]
    placed = placed + ON * (1.0 - spot) * (np.minimum(placed, zmp) - placed)
    return zmp + blas.mm(held, placed - zmp)


def _said(placed, read):
    """Which soles stand: as a step placed says (`modal.PLACED`), else as `read`."""
    return np.where(np.abs(placed) > 0.5, placed > 0.0, read)


def _here(loads, over, rising, borne):
    """Whether the floor bears each sole: `leap.standing` over array operands so `poise.stands` traces statically."""
    rests = (loads.max() >= leap.TOUCH_N) | (borne >= leap.TOUCH_N) | (np.abs(rising) <= leap.REST_M_S)
    return (loads >= leap.TOUCH_N) | ((over <= leap.TOUCH_M) & rests)


def stands(zmp, xi, low, high, om, held, up, *, swaying, beat, bears, at, prop, driven=0.0, placed=UNPLACED, taken=TOOK):
    """(where each sole is in its step, the robot's ZMP): `zmp` as its springs ask it, `xi` the robot's capture
    point, `low` and `high` its soles' boxes, `held` the polygon said (0 none, 1 the robot's
    support's, 2 the dynamic footprint); `up` how far each sole is asked up, `swaying` whether it sways
    as asked; `beat` its stride's (sweep, off, flying, toes), `bears` (loads N, heights over the floor
    as it runs on under them and over the floor felt m, the robot's speed up, what bears it off them
    N), `at` where its rhythm has each sole (`soled.turned`); `prop` what bears it off them (`spanned`), the
    robot's support with them; `driven` how far its drive sways; `taken` how far each sole has taken its load over (`softly.taken`)."""
    sweep, off, flying, toes = beat
    loads, over, felt, rising, borne = bears
    kept, foot = clip(held, 0.0, 1.0), clip(held - 1.0, 0.0, 1.0)
    zmp = zmp + kept * (into(zmp, xi, *spanned(low.min(axis=0), high.max(axis=0), prop), om, 1.0 - foot) - zmp)
    # what the floor says of each sole. One asked up leaves the floor once that ZMP lies in the other and the
    # other bears as much of the robot: let go bearing 196 N, the other 43, it dropped onto it
    # at 51 N and fell (play_about's stop, the robot's head's swing no longer under it). One
    # whose swing has begun goes once the other stands where it came down - or stays
    # down itself, come down ahead of the robot before its swing was out. Where it lands meets
    # the robot's capture point, wherever that has gone: held down till its capture point was 5
    # cm from the other, its ZMP in the other took it further off and the sole went up
    # and down on its ball. One on its leave goes so too once its heel is up as far as a
    # woman's as the robot's toes leave (`toes`): kept down to its swing, at 1.08 m/s its knee went from
    # 28 to 16 deg in 57 ms, and its swing's start reversed it - the robot's hip at its emergency clamp;
    # kept down till its toes bore nothing instead, its heel's rise pressed them and it never left.
    # By its height alone the floor is there only where felt too, and on a driven dynamic footprint, beside a sole that
    # stands, for one that reaches only once its insole feels it: at a 10 deg ramp's top a swing that ended in the air on
    # the ramp's plane run on stood at 0 N, the other was let go and the robot came down at 1.8 kN
    out_up = BIG * (up > LIFT_EPS)[:, None]
    lo_b, hi_b = spanned(low + out_up, high - out_up, prop)
    within = ((zmp >= lo_b - GATE_M) & (zmp <= hi_b + GATE_M)).all(axis=1)
    raised = (up > LIFT_EPS) & ((within[::-1] & swaying) | (over > leap.TOUCH_M)) & (loads <= loads[::-1])
    aloft = driven * (at >= soled.REACHES) * soled.bears(at)[::-1] * (loads <= TINY)
    here = _here(loads, np.maximum(over, felt) + BIG * foot * (1.0 - prop[2]) * aloft, rising, borne)
    landed = _said(placed, (off < 0.5) & here)
    early = (sweep > EARLY) & ((loads >= leap.TOUCH_N) | (at != soled.SWINGS))
    goes = (np.maximum(flying, off * toes) > 0.5) & (landed[::-1] | (over > leap.TOUCH_M)) & ~early
    at = soled.stepped(at, here=here, goes=goes, begun=flying > 0.0, raised=raised)
    at = np.where(np.abs(placed) > 0.5, soled.RAISED * (placed < 0.0), at)
    stance = soled.bears(at)
    # and into the soles that are to stand - the robot's capture point kept in them too while both
    # do, the footprint said: let go there, a drive asked under a sway its soles refused
    # leant it past its toes standing. A sole whose stride has it off is out of it once
    # the other has landed: the robot's weight is off it before it leaves - left in it, it bore 283
    # N of the robot's 305 as it was let go, the other's knee gave 20 deg and the robot sank 26 mm
    # - told to tread softly, not in one pass: the box of the one that leaves goes over into the other's as that takes its load, and the other's comes out of it
    over = taken * taken * (3.0 - 2.0 * taken)
    whole = 1.0 * (over[::-1] >= 1.0)
    left = stance * (1.0 - off * landed[::-1] * whole)
    left = left + (1.0 - left.max()) * stance
    out_of = BIG * (1.0 - left)[:, None]
    to = (stance * stance[::-1] * np.maximum(1.0 - over, off * landed[::-1] * over[::-1] * (1.0 - whole)))[:, None]
    low, high = low + to * (low[::-1] - low), high + to * (high[::-1] - high)
    return at, zmp + kept * (into(zmp, xi, *spanned((low + out_of).min(axis=0), (high - out_of).max(axis=0), prop),
                                  om, foot * left.min()) - zmp)
