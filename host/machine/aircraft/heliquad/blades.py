"""The heliquad's blades as they bend in flight: how far their tips lean, what that puts on the hubs.

    gives = blades.Blades()                                         # straight
    puts = gives.step(thrusts, speeds, pitches, moves, arms, dt)    # `dt` s on: each rotor's thrust, its motor's speed, its blades' pitch, the craft's ways through the air, its arms as
                                                                    # they have given: a row a hub, what that is pushed by across its shaft, N, and turned by, N m, the frame's axes
    gives.told()                                                    # each rotor's tips: how high they stand all round, and how much higher along the arm and beside it, m
    asked(thrusts, speeds, pitches)                                 # what each rotor's servo holds against its blades, N m
    gives.spare()                                                   # the least air between a rotor's blades and its own boom, m

A blade is a beam bolted at its root (`solver.aero_flaps`). The pull bends it up, what it is flung out with holds it down, and once a turn it goes up and comes down: its craft turns, and a blade is a
gyroscope that goes its own way; it goes edge on through the air, and the side that goes into that pulls more than the side that goes with it. What stands still over the frame of that comes round
as the first of its swings does (`solver.aero.disc_held`), in a hundredth of a second. The hub is turned back by what the air and the gyroscope have on the blades, not by how they bend.
"""
import functools

from machine import libm
from machine.aircraft import compile as aircraft_compile, heliquad_form as form
from machine.aircraft.heliquad.airframe import CANT_C, COLL_RAD, GEAR, GOV_RAD_S, K_EACH, ROTOR_AT, SHAFTS, SIDES, SPINS, inflow_v0
from machine.body import mechatronics

_CRAFT = mechatronics.crafts()['heliquad']
#: What a blade weighs, kg; how far its servo turns a rotor's blades, and how far those are then pitched, deg.
KG, SERVO_DEG, LINKAGE_DEG = float(mechatronics.library()['propellers'][_CRAFT['rotor']]['blade_kg']), float(_CRAFT['servo_deg']), float(_CRAFT['linkage_deg'])
#: A blade's bending as its craft's part has it (`solver.aero_flaps.bent`), at the governed speed.
BENT = aircraft_compile.part('blades')['heliquad']
#: Slower than this, rad/s, a rotor is reckoned to turn so fast: as good as still.
_SLOW = 0.02 * GOV_RAD_S / GEAR
_ROTORS = len(SHAFTS)
#: Where along a blade its air over its own boom is looked at, shares of it from its bolt on; the disc over the boom's skin, the boom from the hull on, m; how much of a blade's chord hangs
#: under its line pitched up and pitched down, and half its depth, m.
LOOKED = (0.5, 0.75, 1.0)
_MM = 1e-3
OVER, ARM = _MM * (form.DISC - form.BOOM_R), _MM * (form.HUB_X - form.ARM[0])
HANGS, HALF = (_MM * form.CHORD * (1.0 - form.AXIS), _MM * form.CHORD * form.AXIS), 0.5 * _MM * form.DEEP


#: What a rotor's blades are flung flat by, kg m^2: their chords', less their grips' weights' (`heliquad_form.EVENED`); how far behind the quarter of their chord, where they lift, they are
#: pitched about, m; the servo's own turn a turn of the blade.
_GRAM = 1e-3
FLAT = form.BLADES * (_GRAM * _MM * _MM) * (1e3 * KG * form.CHORD * form.CHORD / 12.0 - 2.0 * form.EVENED[0] * form.EVENED[1] * form.EVENED[1])
BEHIND, SERVED = _MM * form.CHORD * (form.AXIS - 0.25), SERVO_DEG / LINKAGE_DEG


def asked(thrusts, speeds, pitches):
    """What each rotor's servo holds, N m, its blades pulling `thrusts` N at `pitches` of the collective's whole, their motors at `speeds`: they are flung flat again, and lift ahead of the line
    they are pitched about."""
    return [(0.5 * FLAT * (w / GEAR) * (w / GEAR) * libm.sin(2.0 * COLL_RAD * pitch) - BEHIND * thrust) / SERVED for thrust, w, pitch in zip(thrusts, speeds, pitches)]


def spared_np(pitch, up, lean, gone, turned, looked=LOOKED):
    """The least air between each rotor's blades and its own boom, m: blades pitched `pitch` rad, their tips `up` m all round and `lean` more along x, their hub `gone` along its shaft, m, and
    `turned` out along x, rad, `looked` at so far out. The boom bends from the hull out to where its end has gone and turned."""
    import numpy as np
    side = np.array([row[0] for row in SIDES], dtype=float)
    out = side * turned
    hangs = HANGS[0] * libm.sin(np.maximum(pitch, 0.0)) + HANGS[1] * libm.sin(np.maximum(-pitch, 0.0)) + HALF
    least = 0.0 * pitch + ARM
    for x in looked:
        r = _MM * form.BOLT + x * _MM * (form.TIP - form.BOLT)
        on = 1.0 - r / ARM
        boom = on * on * (3.0 - 2.0 * on) * gone + ARM * on * on * (on - 1.0) * out
        least = np.minimum(least, OVER + gone - r * out - boom + x * x * (6.0 - 4.0 * x + x * x) / 3.0 * (up - side * lean) - hangs)
    return least


def _over(turns):
    """What holds a blade flat over one a turn, turning at `turns` rad/s: the slower, the more its own stiffness is of it."""
    share = GOV_RAD_S / GEAR / turns
    return BENT['stiff'] * share * share + BENT['flung']


def driven_np(turns, pitch, thrust, speed, spin):
    """(where each rotor's lean is held, along the arm and beside it, and its tips' mean height, m; the call that tells its hub's moment, the frame's axes, N m, leant so) of rotors turning at
    `turns` rad/s, their blades pitched `pitch` rad and pulling `thrust` N, the craft's middle going at `speed` through the air, m/s, and turning at `spin`, rad/s, the frame's axes."""
    import numpy as np
    (vx, vy, vz), (p, q, r) = speed, spin
    x, y, z = (np.array([row[k] for row in ROTOR_AT], dtype=float) for k in range(3))
    sy, sz = (np.array([row[k] for row in SHAFTS], dtype=float) for k in (1, 2))
    way = -np.array(SPINS, dtype=float)
    # across a shaft: along the arm, x, and beside it, its shaft past that
    along, beside = (vx + q * z - r * y) / turns, ((vy + r * x - p * z) * sz - (vz + p * y - q * x) * sy) / turns
    rolls, tips = p / turns, (q * sz - r * sy) / turns
    air = (pitch * BENT['wide'] - thrust / (BENT['blades'] * turns * turns)) / BENT['far']               # what goes through the disc, of a turn's radian: what its thrust leaves of its pitch
    over = _over(turns)
    up = (BENT['swung'] * pitch - BENT['mid'] * air) / (1.0 + over)
    lifts, loads = 2.0 * BENT['mid'] * pitch - BENT['near'] * air, 2.0 * BENT['wide'] * pitch - BENT['far'] * air
    fa = -2.0 * way * BENT['gyro'] * rolls + BENT['swung'] * tips + way * lifts * beside + BENT['coned'] * up * along
    fb = -2.0 * way * BENT['gyro'] * tips - BENT['swung'] * rolls - way * lifts * along + BENT['coned'] * up * beside
    size = over * over + BENT['eighth'] * BENT['eighth']

    def turned(la, lb):
        ma = -2.0 * way * BENT['j'] * rolls + BENT['held'] * tips - way * BENT['slowed'] * lb + way * loads * beside + BENT['cone'] * up * along
        mb = -2.0 * way * BENT['j'] * tips - BENT['held'] * rolls + way * BENT['slowed'] * la - way * loads * along + BENT['cone'] * up * beside
        whole = 0.5 * BENT['blades'] * turns * turns
        return whole * mb, -whole * ma * sz, whole * ma * sy
    return (over * fa - way * BENT['eighth'] * fb) / size, (over * fb + way * BENT['eighth'] * fa) / size, up, turned


def bent_np(mem, inp, out):
    """Each rotor's lean `mem` (2, n: along the arm and beside it, m of the tip) a step on, and `out` (10, n): its hub's push across the shaft and its moment, the frame's axes, N and N m, then
    its tips' mean height and its lean, m, and its blades' least air over its own boom, m. `inp` (9 n + 7): the motors' speeds, rad/s, the blades' pitch, rad, the thrusts, N, how far each
    arm's end has turned, rad, and gone, m, a hub's three together, then the middle's speed through the air, m/s, and the craft's turning, rad/s, the frame's axes, and the step, s."""
    import numpy as np
    n = _ROTORS
    turns, pitch, thrust, dt = np.maximum(inp[0:n] / GEAR, _SLOW), inp[n:2 * n], inp[2 * n:3 * n], inp[9 * n + 6]
    turned, gone = inp[3 * n:6 * n].reshape(n, 3), inp[6 * n:9 * n].reshape(n, 3)
    ha, hb, up, hub = driven_np(turns, pitch, thrust, (inp[9 * n], inp[9 * n + 1], inp[9 * n + 2]), (inp[9 * n + 3], inp[9 * n + 4], inp[9 * n + 5]))
    way, (sy, sz) = -np.array(SPINS, dtype=float), (np.array([row[k] for row in SHAFTS], dtype=float) for k in (1, 2))
    # it comes to where it is held as the first of its swings does (`solver.aero.disc_held`), and goes round on its way there
    over, eighth = _over(turns), BENT['eighth']
    comes, round_ = eighth * (2.0 + over) / (4.0 + eighth * eighth), (2.0 * over - eighth * eighth) / (4.0 + eighth * eighth)
    left, c, s = libm.exp(-comes * turns * dt), libm.cos(round_ * turns * dt), way * libm.sin(round_ * turns * dt)
    oa, ob = mem[0] - ha, mem[1] - hb
    la, lb = ha + left * (c * oa + s * ob), hb + left * (c * ob - s * oa)
    leans, (mx, my, mz) = -BENT['tilts'] * thrust, hub(la, lb)
    mem[0], mem[1] = la, lb
    out[0], out[1], out[2] = leans * la, leans * lb * sz, -leans * lb * sy
    out[3], out[4], out[5] = mx, my, mz
    out[6], out[7], out[8] = up, la, lb
    out[9] = spared_np(pitch, up, la, gone[:, 1] * sy + gone[:, 2] * sz, turned[:, 2] * sy - turned[:, 1] * sz)


def craft_np(turns, pitch, thrust, speed, spin):
    """What the four rotors' blades, come to where they are held, turn the craft by, N m about its axes (`driven_np`)."""
    import numpy as np
    ha, hb, _up, hub = driven_np(turns, pitch, thrust, speed, spin)
    mx, my, mz = hub(ha, hb)
    return np.stack([np.sum(mx), np.sum(my), np.sum(mz)])


@functools.cache
def holds():
    """What the blades hold a turn of the craft back by at the governed speed, N m a rad/s about x, y and z."""
    import numpy as np
    ones = np.ones(_ROTORS)
    return tuple(-float(craft_np(GOV_RAD_S / GEAR * ones, 0.0 * ones, 0.0 * ones, (0.0, 0.0, 0.0), spin)[k]) for k, spin in enumerate(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))))


@functools.cache
def backs():
    """What the blades turn the craft's nose up by as it goes along that at the governed speed, N m a m/s: (a N of all four's pull, a m/s of the air through it)."""
    import numpy as np
    ones, turns, each = np.ones(_ROTORS), GOV_RAD_S / GEAR, K_EACH * GOV_RAD_S * GOV_RAD_S
    pulled = craft_np(turns * ones, COLL_RAD * ones, each * ones, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0))[0]
    blown = craft_np(turns * ones, COLL_RAD * CANT_C / inflow_v0(GOV_RAD_S) * ones, 0.0 * ones, (0.0, 1.0, 1.0), (0.0, 0.0, 0.0))[0]
    return -float(pulled) / (_ROTORS * CANT_C * each), -float(blown)


@functools.cache
def _compiled():
    """`bent_np` compiled."""
    from tools.cores import bodied
    return bodied.on_args(bent_np, 'heliquad_blades', (0, 1, 2))


class Blades:

    """The blades of one heliquad's rotors, straight till they pull."""

    def __init__(self):
        import numpy as np
        self._mem, self._inp, self._out = np.zeros((2, _ROTORS)), np.zeros(9 * _ROTORS + 7), np.zeros((10, _ROTORS))
        self.reset()

    def reset(self):
        """The blades straight."""
        self._mem[:], self._out[:], self._out[9] = 0.0, 0.0, OVER

    def step(self, thrusts, speeds, pitches, moves, arms, dt):
        """`dt` s on: the rotors' `thrusts`, N, their motors' `speeds`, their blades' `pitches`, of the collective's whole, how the craft `moves` - its middle's speed through the air, m/s, and
        its turning, rad/s, the frame's axes - and its `arms` as they have given (`arms.Arms.bent`). A row a hub: what that is pushed by, N, and turned by, N m."""
        n, inp = _ROTORS, self._inp
        inp[:n], inp[n:2 * n], inp[2 * n:3 * n], inp[9 * n:] = speeds, pitches, thrusts, (*moves[0], *moves[1], dt)
        inp[n:2 * n] *= COLL_RAD
        inp[3 * n:6 * n], inp[6 * n:9 * n] = (row.reshape(-1) for row in arms)
        _compiled()(self._mem, inp, self._out)
        return self._out[:6].T.tolist()

    def told(self):
        """(3, a rotor each): how high its tips stand off its disc all round, m, and how much higher along x and beside that."""
        return self._out[6:9].copy()

    def nearest(self):
        """The rotor whose blades are nearest their own boom."""
        rooms = self._out[9].tolist()
        return rooms.index(min(rooms))

    def spare(self):
        """The least air between a rotor's blades and its own boom, m."""
        return float(self._out[9].min())
