"""A walked errand's way as told: its seconds spun in place, on an arc, straight and stood.

    way = house_way.begun()
    house_way.read(way, g, (x, z), yaw)      # a pass of a run (`house_watch.Watch.go`)
    told = house_way.told(way)               # {'spin', 'arc', 'straight', 'stood', 'setoff': s, 'spins', 'path': m, 'turned': deg}
    card = house_way.scored(way['walked'])   # {'flips', 'over', 'jerk', 'yaw_jerk', 'bend_power', 'bend_rms'}: how it walked

Read while the errand walks (WALKED). A spin is a turn told with no going; the set-off is the spinning before the
robot first goes. The scorecard (`scored`) reads the walked path itself, sampled each SAMPLE_S: its length over the
straight line between its ends, its jerk and its yaw's squared and summed a metre walked (a person's path is near the
least jerk), and how its speed falls with its bend - the power a person's follows is a third (speed as the bend to
the minus third); the robot's own fit's power and what is left of it tell how its cornering differs.
"""
import math

#: The errand's phases a way is read in.
WALKED = ('walk', 'corner', 'door')
#: What a told twist is: a turn with no going, a turn going, going with no turn, none.
KINDS = ('spin', 'arc', 'straight', 'stood')
#: The walked path's samples apart, s; the least speed (m/s) and bend (1/m) a sample of the bend's law has.
SAMPLE_S, FIT_M_S, FIT_BEND = 0.1, 0.1, 0.05


def kind(twist):
    """Which of KINDS the told `twist` (vx, vy, wz) is."""
    vx, vy, wz = (float(v) for v in twist)
    going, turning = vx != 0.0 or vy != 0.0, wz != 0.0
    return KINDS[(0 if turning else 3) if not going else (1 if turning else 2)]


def begun():
    """A way's tally before its run."""
    return {'s': dict.fromkeys(KINDS, 0.0), 'spins': 0, 'setoff': 0.0, 'gone': False, 'last': None, 'was': None,
            'path': 0.0, 'turned': 0.0, 'walked': [], 'flips': 0, 'side': 0.0}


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
    _sampled(way, g, at, yaw)


def _sampled(way, g, at, yaw):
    """The pass into `way`'s walked samples where SAMPLE_S is past, the turn told crossing from one side to the other
    counted."""
    wz = float((g.get('asked') or (0.0, 0.0, 0.0))[2])
    way['flips'] += int(wz * way['side'] < 0.0)
    way['side'] = wz if wz != 0.0 else way['side']
    if not way['walked'] or float(g['t']) - way['walked'][-1][0] >= SAMPLE_S - 1e-9:
        way['walked'].append((float(g['t']), float(at[0]), float(at[1]), float(yaw)))


def _differed(values, dt):
    """`values`' differences over `dt` s, one fewer."""
    return [(b - a) / dt for a, b in zip(values, values[1:])]


def _bend_law(speeds, bends):
    """(the power, what is left) of speed against bend over the samples that go and bend: the least squares' slope of
    log speed on log bend, negated, and the fit's rms left in log speed; (0, 0) under three samples."""
    pairs = [(math.log(k), math.log(v)) for v, k in zip(speeds, bends) if v >= FIT_M_S and k >= FIT_BEND]
    if len(pairs) < 3:
        return 0.0, 0.0
    mx, my = sum(p[0] for p in pairs) / len(pairs), sum(p[1] for p in pairs) / len(pairs)
    sxx = sum((x - mx) ** 2 for x, _y in pairs)
    slope = sum((x - mx) * (y - my) for x, y in pairs) / sxx if sxx > 0.0 else 0.0
    return -slope, math.sqrt(sum((y - my - slope * (x - mx)) ** 2 for x, y in pairs) / len(pairs))


def scored(walked, flips=0):
    """The walked samples [(t, x, z, yaw)] as a scorecard: the told turn's `flips`, the path `over` the straight line
    between its ends, its `jerk` (m^2/s^5) and its `yaw_jerk` (rad^2/s^5) squared and summed a metre walked, and its
    speed's law of its bend - `bend_power` (a person's a third) and `bend_rms`, the fit's rest in log speed."""
    card = {'flips': flips, 'over': 0.0, 'jerk': 0.0, 'yaw_jerk': 0.0, 'bend_power': 0.0, 'bend_rms': 0.0}
    if len(walked) < 5:
        return card
    dt = SAMPLE_S
    xs, zs = [w[1] for w in walked], [w[2] for w in walked]
    yaws = [walked[0][3]]
    for w in walked[1:]:
        yaws.append(yaws[-1] + math.remainder(w[3] - yaws[-1], math.tau))
    vx, vz = _differed(xs, dt), _differed(zs, dt)
    path = sum(math.hypot(a, b) for a, b in zip(vx, vz)) * dt
    line = math.hypot(xs[-1] - xs[0], zs[-1] - zs[0])
    jx, jz, jy = (_differed(_differed(v, dt), dt) for v in (vx, vz, _differed(yaws, dt)))
    speeds = [math.hypot(a, b) for a, b in zip(vx, vz)]
    heads = [math.atan2(a, b) for a, b in zip(vx, vz)]
    bends = [abs(math.remainder(b - a, math.tau)) / dt / max(v, 1e-9) for a, b, v in zip(heads, heads[1:], speeds[1:])]
    power, rest = _bend_law(speeds[1:], bends)
    per_m = dt / max(path, 1e-9)
    card.update(over=round(path / line, 3) if line > 0.0 else 0.0,
                jerk=round(sum(a * a + b * b for a, b in zip(jx, jz)) * per_m, 2),
                yaw_jerk=round(sum(a * a for a in jy) * per_m, 2), bend_power=round(power, 3), bend_rms=round(rest, 3))
    return card


def told(way):
    """`way` as a run's line tells it: seconds a kind and of the set-off, its spins, its path (m), its turn (deg)."""
    return dict({k: round(s, 2) for k, s in way['s'].items()}, setoff=round(way['setoff'], 2), spins=way['spins'],
                path=round(way['path'], 2), turned=round(math.degrees(way['turned'])),
                card=scored(way['walked'], way['flips']))


def mean_ways(runs, rows, verb):
    """A line of `verb`'s mean way over the runs that ended well, and how many of them spun in place setting off."""
    ways = [r['way'] for a, r in zip(runs, rows) if a[4] == verb and r.get('result') == 'ok' and r.get('way')]
    if not ways:
        return '%s way: none' % verb
    mean = {k: sum(w[k] for w in ways) / len(ways) for k in (*KINDS, 'setoff', 'spins', 'path', 'turned')}
    return '%s way (%d): %s; set off spinning %d%s' % (
        verb, len(ways), ', '.join('%s %.2f' % kv for kv in mean.items()), sum(w['setoff'] > 0.0 for w in ways),
        _mean_card([w['card'] for w in ways if w.get('card')]))


def _mean_card(cards):
    """The mean of the runs' `cards` as the end of a verb's line, '' with none."""
    if not cards:
        return ''
    return '; card ' + ', '.join('%s %.2f' % (k, sum(c[k] for c in cards) / len(cards)) for k in cards[0])
