"""A look stacked, a map's boxes gathered and laid as things, in C as in Python (test_registry's)."""
import struct

import numpy as np

#: The draws' seed, their looks and a look's things at most.
SEED, LOOKS, MOST = 23, 40, 90
#: Numbers a bit apart from their neighbours: a zero of either sign, no number, the ends of a double.
ODD = (0.0, -0.0, float('nan'), float('inf'), -float('inf'), 5e-324, 1.7976931348623157e308)


def _box(rng, k):
    """A thing as the robot's eyes lay one: a kind, a centre, half sizes and a turn of three rows, floats all; then an id
    on two of three, and whether the space over it is clear on one of three. One number in ten is an odd one."""
    numbers = [float(x) for x in rng.normal(0.0, 3.0, 15)]
    for at in np.flatnonzero(rng.random(15) < 0.1):
        numbers[at] = ODD[int(rng.integers(len(ODD)))]
    box = ('kind %d' % (k % 7), tuple(numbers[:3]), tuple(numbers[3:6]), tuple(tuple(numbers[6 + 3 * r:9 + 3 * r])
                                                                               for r in range(3)))
    more = int(rng.integers(3))
    return box + ((int(rng.integers(-2 ** 62, 2 ** 62)),) if more else ()) + ((float(rng.random() < 0.5),) if more > 1 else ())


def _otherwise(box):
    """{what: a look of three things, `box` between two boxes of its own, one of them not as the eyes lay it}: each a
    look C leaves to Python."""
    kind, centre, half, turn = box[:4]
    apart = {'a centre an array': (kind, np.array(centre), half, turn), 'a centre a list': (kind, list(centre), half, turn),
             'a whole number in a centre': (kind, (1, centre[1], centre[2]), half, turn),
             "numpy's float in half a size": (kind, centre, (np.float64(half[0]), half[1], half[2]), turn),
             'a turn an array': (kind, centre, half, np.array(turn)), 'a turn of nine': (kind, centre, half, sum(turn, ())),
             'a thing a list': [kind, centre, half, turn], 'a thing of three fields': (kind, centre, half),
             'a kind no word': (7, centre, half, turn), 'an id a float': (kind, centre, half, turn, 3.0),
             'an id past 64 bits': (kind, centre, half, turn, 2 ** 70), 'a clear a whole number': (kind, centre, half, turn, 3, 1)}
    return {what: [box, thing, box] for what, thing in apart.items()}


def _bits(stacked):
    """`stack`'s result as what it holds to the bit: its kinds, then each array's type, shape and bytes."""
    return [list(stacked[0])] + [(a.dtype.str, a.shape, a.tobytes()) for a in stacked[1:]]


def _thing_bits(things):
    """A list of things as what each holds to the bit: a float its eight bytes, any other its type and itself."""
    def told(x):
        if type(x) is tuple:
            return tuple(told(v) for v in x)
        return struct.pack('<d', x) if type(x) is float else (type(x).__name__, x)
    return [told(row) for row in things]


def _stacked_alike(report, rng):
    """`stacked.stack` against its twin on drawn looks and on those C leaves to Python."""
    from machine.eyes import stacked
    from tools.cores import quick
    in_c = quick.looks()[0]
    looks = [[_box(rng, k) for k in range(int(rng.integers(MOST)))] for _ in range(LOOKS)] + [[]]
    took = [in_c is not None and in_c(look, *stacked.stack(look)[1:]) is not None for look in looks]
    apart = [k for k, look in enumerate(looks) if _bits(stacked.stack(look)) != _bits(stacked.stack_twin(look))]
    names = all(a is b for look in looks for a, b in zip(stacked.stack(look)[0], (p[0] for p in look)))
    report.check('a look of boxes is stacked in C, its arrays the twin\'s to the bit - their types, shapes and bytes, an odd '
                 'number\'s too -, its kinds the things\' own words', all(took) and not apart and names,
                 '%d looks, %d taken in C, apart %s' % (len(looks), sum(took), apart[:3]))
    left, wrong = [], []
    for what, look in _otherwise(_box(rng, 0)).items():
        arrays = (np.empty((3, 3)), np.empty((3, 3)), np.empty((3, 3, 3)), np.empty(3, np.int64), np.empty(3))
        left += [what] * (in_c is not None and in_c(look, *arrays) is not None)
        try:
            want = _bits(stacked.stack_twin(look))
        except (TypeError, ValueError, OverflowError) as fault:
            want = type(fault)
        try:
            got = _bits(stacked.stack(look))
        except (TypeError, ValueError, OverflowError) as fault:
            got = type(fault)
        wrong += [what] * (got != want)
    report.check('a thing not as the eyes lay one - an array, a list, a whole number, three fields - is left to Python: '
                 'the twin\'s arrays, or its fault', not left and not wrong, (left, wrong))
    short = [in_c(look, np.empty((1, 3)), *stacked.stack(look)[2:]) for look in looks[:3] if len(look) > 1] if in_c else []
    report.check('an array too short for the look is written into by none of it', all(r is None for r in short), short)


def _things_alike(report, rng):
    """`things.things` against its twin on a map's boxes as `registry.boxed` lays them, and on parts C leaves to Python."""
    from machine.eyes import registry, things
    from tools.cores import quick
    in_c = quick.looks()[1]
    slots = registry.laid(twin=True)
    head = {'pos': np.array([0.0, 1.4, 0.0]), 'quat': np.array([1.0, 0.0, 0.0, 0.0])}
    kinds, apart, taken = ('chair', 'table', 'door', 'wall', 'box'), [], 0
    for k in range(LOOKS):
        look = [(kinds[j % 5], tuple(map(float, rng.normal(0.0, 2.0, 3))), (0.2, 0.3, 0.2), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                 (0.0, 0.0, 1.0)), j + 1) for j in range(int(rng.integers(1, 60)))]
        registry.passed(slots, head, 0.05)
        registry.seen(slots, look, head, 0.05 * k, everywhere=True)
        boxed = registry.boxed(slots)
        got, want = things.things(boxed), things.things_twin(boxed)
        taken += in_c is not None and in_c(*boxed) is not None
        if (_thing_bits(got), type(got)) != (_thing_bits(want), type(want)) or not all(a is b for a, b in zip(got.arrays, want.arrays)):
            apart.append(k)
    report.check('a map\'s boxes are laid as things in C: each thing the twin\'s to the bit, every number a float of '
                 'Python\'s, the arrays beside them the boxes\' own', taken == LOOKS and not apart,
                 '%d looks, %d taken in C, apart %s' % (LOOKS, taken, apart[:3]))
    kinds_, centre, half, turn, slot, clear, swell, vel = boxed
    n, wrong, left = len(kinds_), [], []
    for what, parts in (('no floor velocities', boxed[:7]), ('a velocity a list', boxed[:7] + ([list(v) for v in vel],)),
                        ('a velocity of numpy\'s floats', boxed[:7] + ([tuple(np.float64(x) for x in v) for v in vel],)),
                        ('slots an array', (kinds_, centre, half, turn, np.array(slot), clear, swell, vel)),
                        ('centres of float32', (kinds_, centre.astype(np.float32), half, turn, slot, clear, swell, vel)),
                        ('centres not in C\'s order', (kinds_, np.asfortranarray(centre), half, turn, slot, clear, swell, vel)),
                        ('a clear short', (kinds_, centre, half, turn, slot, clear[:n - 1], swell, vel))):
        handed = in_c is not None and in_c(*parts) is not None
        left += [what] * (handed != (what == 'no floor velocities'))
        wrong += [what] * (_thing_bits(things.things(parts)) != _thing_bits(things.things_twin(parts)))
    report.check('boxes with no floor velocities are laid in C too; a part not as the map lays it - a list for a tuple, '
                 'an array for a list, another type or order, a list short - is left to Python: the twin\'s things',
                 n > 1 and not left and not wrong, (n, left, wrong))


def _boxed_bits(boxed):
    """`boxed`'s parts as what they hold to the bit: its kinds, its arrays' types, shapes and bytes, its lists' numbers.
    A swell or a floor velocity that is no number is told as none, whatever its sign: where two of a slot's fields are
    no numbers - what it shows without end, its velocity none - the product's sign is the first operand's, and which
    stands first is the compiler's choice, in numpy's loop as in C."""
    def summed(part):
        return [tuple('none' if x != x else struct.pack('<d', x) for x in (v if type(v) is tuple else (v,))) for v in part]
    return ([boxed[0]] + [(a.dtype.str, a.shape, a.tobytes()) for a in boxed[1:4]]
            + [_thing_bits([tuple(part)])[0] if part else () for part in boxed[4:6]] + [summed(part) for part in boxed[6:]])


def _boxed_alike(report, rng):
    """`registry.boxed` against its twin on maps whose every field is drawn - the slots on or off, doors among them
    shown and moving, an odd number in ten -, and on a map C leaves to Python."""
    from machine.eyes import registry
    from tools.cores import quick
    in_c, apart, taken, doors = quick.looks()[2], [], 0, 0
    words = ('door', 'chair', 'wall', 'door', 'table')
    for k in range(LOOKS):
        slots = registry.laid(twin=True)
        r = slots['rows']
        for name in ('salience', 'shown', 'swell', 'vel', 'moving', 'clear', 'centre', 'half', 'R'):
            r[name][...] = rng.normal(0.0, 2.0, r[name].shape)
            odd = rng.random(r[name].shape) < 0.1
            r[name][odd] = rng.choice(ODD, int(odd.sum()))
        r['on'][...] = rng.choice((0.0, 1.0, -1.0, float('nan'), 2.5), registry.SLOTS)
        slots['kinds'][:] = [words[int(j)] if j < 5 else None for j in rng.integers(0, 7, registry.SLOTS)]
        least = float(rng.choice((-1.0, 0.0, 0.5, 3.0)))
        got, want = registry.boxed(slots, least), registry.boxed_twin(slots, least)
        taken += in_c is not None and len(got[0]) > 0 and got[1].flags.owndata
        doors += sum(kind == 'door' for kind in want[0])
        if _boxed_bits(got) != _boxed_bits(want) or not all(a is b for a, b in zip(got[0], want[0])):
            apart.append(k)
    report.check("a map's boxes are gathered in C: the twin's kinds, arrays and lists to the bit over drawn maps, a door's "
                 'look wake and a mover\'s floor velocity among them, a swell that is no number none in both',
                 taken == LOOKS and not apart and doors > LOOKS,
                 '%d maps, %d taken in C, %d doors, apart %s' % (LOOKS, taken, doors, apart[:3]))
    slots['kinds'][int(np.flatnonzero(r['on'] > 0.0)[0])] = b'door'
    r['salience'][...] = 9.0
    odd_kind = _boxed_bits(registry.boxed(slots, 0.0)) == _boxed_bits(registry.boxed_twin(slots, 0.0))
    whole = _boxed_bits(registry.boxed(slots, 0)) == _boxed_bits(registry.boxed_twin(slots, 0))
    left = in_c is not None and in_c(slots['kinds'], 0.0, 0.1, np.zeros(registry.SLOTS), *(r[name] for name in (
        'on', 'salience', 'shown', 'swell', 'vel', 'moving', 'clear', 'centre', 'half', 'R'))) is not None
    report.check('a kind that is no word is left to Python, the twin\'s boxes; a least salience a whole number the same '
                 'boxes', odd_kind and whole and not left, (odd_kind, whole, left))


def test_a_look_stacked_and_its_things_laid_in_c_as_in_python(report, _c=None):
    """`stacked.stack`, `registry.boxed` and `things.things` in C (quick_looks.c) against their twins: drawn looks'
    arrays, drawn maps' boxes and a map's things to the bit, an odd number's sign and a number that is none too;
    whatever is not as the robot's eyes and its map lay it left to the twin, with the twin's result; the extension
    built here."""
    from tools.cores import quick
    report.check('the extension is built here, a look\'s things and a map\'s boxes its own', all(
        f is not None for f in quick.looks()), quick.looks())
    rng = np.random.default_rng(SEED)
    _stacked_alike(report, rng)
    _boxed_alike(report, rng)
    _things_alike(report, rng)
