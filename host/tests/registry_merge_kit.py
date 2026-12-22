"""The registry's two slots of one thing merged: in C as in numpy (`test_registry`)."""
import numpy as np


def _same(c, twin):
    """The fields of the C's slots and the twin's apart, bit for bit, and whether their classes match: (names, ok)."""
    a, b = c['rows'], twin['rows']
    return [name for name in a if a[name].tobytes() != b[name].tobytes()], c['kinds'] == twin['kinds']


def test_a_thing_told_anew_under_another_id_stays_one_slot(report, _c):
    """A bed seen whole under one id, then a part of it under another - outside the gate, a slot of its own -, then
    whole under that new id: the second slot grown to the whole is the first's thing; the elder slot keeps its place
    and takes the look and the higher salience, the newer is let go, no look missed. C and numpy bit for bit after
    each look."""
    from machine.eyes import registry
    eye, head = np.eye(3), {'pos': np.array([0.0, 1.5, 0.0]), 'quat': np.array([1.0, 0.0, 0.0, 0.0])}
    at, half = np.array([-1.8, 0.4, 1.75]), np.array([1.05, 0.05, 0.65])
    whole = lambda ident: ('bed', at, half, eye, ident, 1.0)
    part = ('bed', at + np.array([0.4, 0.0, 0.45]), np.array([0.57, 0.05, 0.3]), eye, 136, 1.0)
    chair = ('chair', np.array([1.5, 0.45, 0.8]), np.array([0.3, 0.05, 0.3]), eye, 7, 1.0)
    looks = [[whole(3), chair]] * 12 + [[part, chair], [whole(136), chair], [whole(136), chair]]
    got, twin, apart, beds, taken = registry.laid(), registry.laid(twin=True), [], [], []
    for k, look in enumerate(looks):
        for slots in (got, twin):
            registry.seen(slots, look, head, 0.5 * (k + 1), everywhere=True)
        differ, alike = _same(got, twin)
        apart += [(k, differ, alike)] * bool(differ or not alike)
        r = twin['rows']
        live = [int(i) for i in np.flatnonzero(r['on']) if twin['kinds'][i] == 'bed']
        beds.append(live)
        taken.append(len([b for b in registry.boxes(twin) if b[0] == 'bed']))
    r = twin['rows']
    report.check('a bed told anew under another id is one slot again a look after it is whole, its place the elder\'s, '
                 'in C as in numpy', not apart and beds[11] == [0] and len(beds[12]) == 2 and beds[13] == [0] == beds[14]
                 and int(r['id'][0]) == 136 and taken[13] == 1 == taken[11]
                 and float(r['salience'][0]) > 12.0 * registry.HIT,
                 'apart %s; bed slots a look %s' % (apart[:2], beds[10:15]))
