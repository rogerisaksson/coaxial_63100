"""A walked errand's way as told: its seconds spun in place, on an arc, straight and stood.

    way = house_way.begun()
    house_way.read(way, g, (x, z), yaw)      # a pass of a run (`house_watch.Watch.go`)
    told = house_way.told(way)               # {'spin', 'arc', 'straight', 'stood', 'setoff': s, 'spins', 'path': m, 'turned': deg}

Read while the errand walks (WALKED). A spin is a turn told with no going; the set-off is the spinning before the
robot first goes.
"""
import math

#: The errand's phases a way is read in.
WALKED = ('walk', 'corner', 'door')
#: What a told twist is: a turn with no going, a turn going, going with no turn, none.
KINDS = ('spin', 'arc', 'straight', 'stood')


def kind(twist):
    """Which of KINDS the told `twist` (vx, vy, wz) is."""
    vx, vy, wz = (float(v) for v in twist)
    going, turning = vx != 0.0 or vy != 0.0, wz != 0.0
    return KINDS[(0 if turning else 3) if not going else (1 if turning else 2)]


def begun():
    """A way's tally before its run."""
    return {'s': dict.fromkeys(KINDS, 0.0), 'spins': 0, 'setoff': 0.0, 'gone': False, 'last': None, 'was': None,
            'path': 0.0, 'turned': 0.0}


def read(way, g, at, yaw):
    """A pass of `g` into `way`, the robot at `at` (x, z) heading `yaw`: the seconds since the pass before to the kind
    told, a spin begun counted, the path gone and the angle turned added."""
    phase = (g.get('_errand') or {}).get('phase')
    was, way['was'] = way['was'], (float(g['t']), at, yaw) if phase in WALKED else None
    if was is None or way['was'] is None:
        return
    dt, told_kind = float(g['t']) - was[0], kind(g.get('asked') or (0.0, 0.0, 0.0))
    way['s'][told_kind] += dt
    way['spins'] += int(told_kind == 'spin' and way['last'] != 'spin')
    way['setoff'] += dt * float(told_kind == 'spin' and not way['gone'])
    way['gone'] = way['gone'] or told_kind in ('arc', 'straight')
    way['last'] = told_kind
    way['path'] += math.hypot(at[0] - was[1][0], at[1] - was[1][1])
    way['turned'] += abs(math.remainder(yaw - was[2], math.tau))


def told(way):
    """`way` as a run's line tells it: seconds a kind and of the set-off, its spins, its path (m), its turn (deg)."""
    return dict({k: round(s, 2) for k, s in way['s'].items()}, setoff=round(way['setoff'], 2), spins=way['spins'],
                path=round(way['path'], 2), turned=round(math.degrees(way['turned'])))


def mean_ways(runs, rows, verb):
    """A line of `verb`'s mean way over the runs that ended well, and how many of them spun in place setting off."""
    ways = [r['way'] for a, r in zip(runs, rows) if a[4] == verb and r.get('result') == 'ok' and r.get('way')]
    if not ways:
        return '%s way: none' % verb
    mean = {k: sum(w[k] for w in ways) / len(ways) for k in ways[0]}
    return '%s way (%d): %s; set off spinning %d' % (
        verb, len(ways), ', '.join('%s %.2f' % (k, mean[k]) for k in (*KINDS, 'setoff', 'spins', 'path', 'turned')),
        sum(w['setoff'] > 0.0 for w in ways))
