"""A craft's servos between its law's controls and what they move, stepped as bought.

    rack = servoed.Rack(compile.part('servos')['helicopter'])   # its sky's, laid once
    controls = rack.step(asked, dt)                             # what the swashplate and tail hold
    slew, frame = servoed.slews(rack.spec)                      # its blocks' slews (`polars`)

Each craft's law asks its controls, each within -1..1; its servos (`library/servos.toml`, on the
craft's servo bus) take them as a share of their travel through the craft's mix - the helicopter's
three on its swashplate as CCPM at 120 degrees, collective and cyclic sharing their travel as their
pitches stand, its tail's pitch on a fourth; the aerobat's elevator, ailerons and rudder; the
ornithopter's four wing controls - each held at its travel's ends, stepped as bought
(`machine.body.rc_servo`), and read back through the mix's inverse as the controls they hold. A
control no servo moves (the aerobat's throttle) passes as asked. The surfaces' hinge moments are not
modelled: each servo turns at its no-load speed. A step is C's: the bank world_servo.c's (`tools.cores.servo`), the mix
to and from the bank numpy's compiled (`tools.cores.bodied`), bit for bit; numpy's own where no compiler is.
"""
import functools
import math

from machine import libm
from machine.body import rc_servo


def _unmix(mix):
    """`mix`'s inverse on its servos' side, mix^T (mix mix^T)^-1 by Gauss-Jordan in plain floats (its
    rows independent): what each control stands at as its servos hold, the same bits on every machine."""
    n = len(mix)
    aug = [[sum(a * b for a, b in zip(mix[i], mix[j])) for j in range(n)] + [float(i == j) for j in range(n)]
           for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        aug[col], aug[piv] = aug[piv], aug[col]
        lead = aug[col][col]
        aug[col] = [v / lead for v in aug[col]]
        for r in range(n):
            if r != col:
                f = aug[r][col]
                aug[r] = [v - f * w for v, w in zip(aug[r], aug[col])]
    return [[sum(mix[k][c] * aug[k][n + j] for k in range(n)) for j in range(n)] for c in range(len(mix[0]))]


def _rack(servos, names, volts, mix, axes=('pitch', 'roll', 'yaw'), turned_deg=()):
    """A rack of servos `names` on a `volts` bus under `mix` (a row a servo, its share of travel a
    unit of each control), the mix's inverse, as plain lists, and the law's axis each of the controls after
    the first turns the craft about; a servo turns its own travel for the whole of its controls, or what its linkage
    asks of it, `turned_deg`."""
    rows = [rc_servo.at(servos[name], volts) for name in names]
    return {'names': list(names), 'rate': [r[0] for r in rows], 'stall': [r[1] for r in rows],
            'band': [r[2] for r in rows], 'frame': [r[3] for r in rows],
            'travel': [math.radians(float(deg)) for deg in turned_deg or (servos[name]['travel_deg'] for name in names)],
            'mix': [list(map(float, row)) for row in mix],
            'unmix': _unmix([list(map(float, row)) for row in mix]), 'axes': list(axes)}


def _swashed(servos, he, turned_deg=()):
    """A helicopter's rack: CCPM at 120 degrees, its collective and cyclic sharing the swashplate servos' travel as their pitches stand, a tail pitch
    servo beside."""
    coll, cyc = float(he['collective_deg']), float(he['cyclic_deg'])
    kc, kp = coll / (coll + cyc), cyc / (coll + cyc)
    ccpm = [[kc, kp * libm.cos(a), kp * libm.sin(a), 0.0] for a in (0.0, 2.0 * math.pi / 3.0, 4.0 * math.pi / 3.0)]
    return _rack(servos, [he['swash_servo']] * 3 + [he['tail_servo']], float(he['servo_volts']), ccpm + [[0.0, 0.0, 0.0, 1.0]], turned_deg=turned_deg)


def racks(crafts, servos):
    """{craft: its rack} off the crafts' spec and the servos as bought: the helicopters' swashplates and tails (`_swashed`), the 700 class one's
    servos turned as its own horns and linkage ask; the heliquad's, one a rotor; the aerobat's three surfaces, its throttle none; the ornithopter's four."""
    from machine.aircraft import heliquad_blocks
    volts, big = float(crafts['shared']['servo_volts']), crafts['heli700']
    ae, orn = crafts['aerobat'], crafts['ornithopter']
    return {'helicopter': _swashed(servos, crafts['helicopter']), 'heli700': _swashed(servos, big, [big['swash_travel_deg']] * 3 + [big['tail_travel_deg']]),
            'heliquad': heliquad_blocks.rack(crafts['heliquad'], servos, _rack),
            'aerobat': _rack(servos, [ae['surface_servo']] * 3, volts,
                             [[0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
                             ('pitch', 'yaw', 'roll')),          # its elevator, ailerons about its nose, rudder
            'ornithopter': _rack(servos, [orn['wing_servo']] * 4, volts,
                                 [[float(i == j) for j in range(4)] for i in range(4)])}


def slews(rack):
    """`({'pitch': 1/s, 'roll': 1/s, 'yaw': 1/s}, frame s)`: how fast each of a rack's controls swings
    its whole travel - the least of the servos moving it at its no-load speed over its share of their
    travel, each control after the first about its rack's axis - and its servos' longest frame."""
    out = {}
    for col, axis in enumerate(rack['axes'], 1):
        out[axis] = round(min(rate / (abs(row[col]) * travel)
                              for rate, travel, row in zip(rack['rate'], rack['travel'], rack['mix']) if row[col]), 3)
    return out, max(rack['frame'])


def col0_slew(rack):
    """Collective/stroke (control 0) full-travel slew rate, 1/s, from `rack`'s servos."""
    return min(rate / (abs(row[0]) * travel)
               for rate, travel, row in zip(rack['rate'], rack['travel'], rack['mix']) if row[0])


def surface_slew(rack):
    """Slowest servo full-travel slew rate in `rack`, 1/s."""
    return min(rate / travel for rate, travel in zip(rack['rate'], rack['travel']))


def turned(mix, asked, travel):
    """What each servo is asked, rad: the controls `asked` through the `mix`, held at the ends of its `travel`."""
    import numpy as np
    from machine import blas
    return np.clip(blas.mm(mix, asked), -1.0, 1.0) * travel


def stood(unmix, held, travel, passed, asked):
    """The controls the servos hold standing at `held`, rad: back through the mix's inverse; those `passed`
    (1, else 0) as asked."""
    import numpy as np
    from machine import blas
    return np.where(passed > 0.5, asked, blas.mm(unmix, held / travel))


@functools.cache
def _compiled():
    """(`turned`, `stood`) compiled on the arrays they are given, a craft's shapes a program."""
    from tools.cores import bodied
    return bodied.on_shapes(turned, 'servo_turned', (0, 1, 2)), bodied.on_shapes(stood, 'servo_stood', (0, 1, 2, 3, 4))


class Rack:

    """A craft's servos as its sky steps them (`racks`): the law's controls in, what they hold out."""

    def __init__(self, rack):
        import numpy as np
        self.spec = rack
        self.mix, self.unmix = np.asarray(rack['mix'], float), np.asarray(rack['unmix'], float)
        self.travel = np.asarray(rack['travel'], float)
        self.passed = (~self.mix.any(axis=0)).astype(float)
        self.held, self.load = np.zeros(len(self.travel)), np.zeros(len(self.travel))
        self.reset()

    def reset(self):
        """Every servo at its middle, its first step taking the command."""
        from tools.cores import servo
        rate, stall, band, frame = (self.spec[k] for k in ('rate', 'stall', 'band', 'frame'))
        self.bank = (servo.laid(rate, stall, band, frame, [0.0] * len(self.travel))
                     or rc_servo.Bank(rate, stall, band, frame))

    def step(self, controls, dt):
        """`dt` s on under the law's `controls`: the controls the servos hold after it."""
        import numpy as np
        turns, stands = _compiled()
        asked = np.asarray(controls, float)
        self.held[:] = self.bank.step(dt, turns(self.mix, asked, self.travel), self.load)
        return tuple(stands(self.unmix, self.held, self.travel, self.passed, asked).tolist())
