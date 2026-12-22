#!/usr/bin/env python3
"""A person's way beside the robot's: mocap walks through the house bench's scorecard, runs ranked.

    python tools/sim/way_person.py                 # the person's column (tests/takes/ways.json)
    python tools/sim/way_person.py --reference     # the takes scored anew into tests/takes/ways.json
    python tools/sim/way_person.py LOG [LOG ..]    # each house log's verbs' cards beside the person's, ranked
    person = way_person.column()                   # {measure: a person's value at the robot's size}
    order = way_person.ranked({'here': card, 'there': card}, person)

A take's way is its hips' path sampled as the house bench samples the robot's pelvis (`house_way.SAMPLE_S`), its
heading the one its hips' line lies across, scored by `house_way.scored`. A jerk a metre is brought to the robot's
size by dynamic similarity (`stunts.SIMILAR`: a length as the legs' ratio, a time as its root). The takes hold a
straight walk and a second of an arc, no path whose bend varies: the bend's power fitted on them is their sway's
(0.03), so a person's stays the third the law is known by, and what the fit leaves is ranked by none. Runs are ranked
measure by measure by how far from the person's each is - a ratio's log, the bend's power's difference, the told
turn's flips as they are - and then by the mean of those ranks: no weight is set between unlike measures.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from coaxial.model.blocks import numpy as np  # behind the OpenBLAS cap
from machine.law import modal
from tools.sim import house_way, stunts
from tools.sim.fbx import take

#: The takes a person's way is read from, a name each: the repo's own walk, and the arc beside the repo (`stunts.TAKES`).
WALKS = {'walk': os.path.join(stunts.REPO, 'host', 'tests', 'takes', 'walk.fbx'),
         'walking_arc_left': os.path.join(stunts.TAKES, 'turning', 'Walking Arc Left.fbx')}
#: The take the person's column is, WALKS' first, and where the takes' cards are kept.
PERSON, REFERENCE = next(iter(WALKS)), os.path.join(stunts.REPO, 'host', 'tests', 'takes', 'ways.json')
#: The measures a way is ranked by; those that are ratios, far by their log; the power a person's speed falls with its bend.
MEASURES, RATIOS, BEND_POWER = ('flips', 'over', 'jerk', 'yaw_jerk', 'bend_power'), ('over', 'jerk', 'yaw_jerk'), 1.0 / 3.0
#: A metre's jerk, its yaw's and a speed as powers of length and time: (m/s^3)^2 s / m, (rad/s^3)^2 s / m, m / s.
JERK_DIMS, YAW_JERK_DIMS, SPEED_DIMS = (1.0, -5.0), (-1.0, -5.0), (1.0, -1.0)
#: The least a ratio's measure is taken as, so a way too short to score ranks last and not as a fault.
LEAST = 1e-9


def walked(times, joints):
    """[(t, x, z, yaw)] of a take's hips each `house_way.SAMPLE_S`, its yaw the heading its hips' line lies across:
    ahead is (sin yaw, cos yaw) on the floor, as the robot's is."""
    t = np.asarray(times, float)
    hips, line = joints['Hips'], joints['LeftUpLeg'] - joints['RightUpLeg']
    yaw = np.unwrap(np.arctan2(-line[:, 2], line[:, 0]))
    at = np.arange(t[0], t[-1] + 0.5 * house_way.SAMPLE_S, house_way.SAMPLE_S)
    cols = [np.interp(at, t, c) for c in (hips[:, 0], hips[:, 2], yaw)]
    return list(zip(at.tolist(), cols[0].tolist(), cols[1].tolist(), cols[2].tolist()))


def sized(leg, dims):
    """What a take's quantity of `dims` (its powers of length and time) becomes at the robot's size, its leg `leg` m."""
    return (modal.LEG_M / leg) ** (dims[0] * stunts.SIMILAR['length'] + dims[1] * stunts.SIMILAR['time'])


def card(times, joints):
    """A take's scorecard at the robot's size (`house_way.scored`), with its `leg` m, its `seconds` and its `speed`
    m/s at that size."""
    way = walked(times, joints)
    leg = stunts.measured(times, joints)['leg']
    got = house_way.scored(way)
    path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(way, way[1:]))
    seconds = way[-1][0] - way[0][0]
    return dict(got, jerk=round(got['jerk'] * sized(leg, JERK_DIMS), 2),
                yaw_jerk=round(got['yaw_jerk'] * sized(leg, YAW_JERK_DIMS), 2), leg=round(leg, 4),
                seconds=round(seconds, 2), speed=round(path / max(seconds, LEAST) * sized(leg, SPEED_DIMS), 3))


def measured(walks=None):
    """{name: card} of the takes `walks` ({name: path}, WALKS where none) that are there to read."""
    return {name: card(*take(path)) for name, path in (walks or WALKS).items() if os.path.isfile(path)}


def column(reference=REFERENCE):
    """A person's value of each of MEASURES at the robot's size: PERSON's card as kept, the bend's power the law's."""
    with open(reference, encoding='utf-8') as f:
        kept = json.load(f)[PERSON]
    return dict({m: kept[m] for m in MEASURES}, bend_power=BEND_POWER)


def far(way, person):
    """{measure: how far the card `way` is from `person`'s}: a ratio's log, else the difference; 0 is the person's."""
    return {m: abs(math.log(max(way[m], LEAST) / max(person[m], LEAST))) if m in RATIOS else abs(way[m] - person[m])
            for m in MEASURES}


def ranked(cards, person):
    """[(name, mean rank, {measure: far})] of `cards` ({name: card}), the nearest `person`'s first: each measure
    ranks the cards by how far they are (1 the nearest, a tie its ranks' mean), and a card's ranks are meaned."""
    fars = {name: far(c, person) for name, c in cards.items()}
    ranks = dict.fromkeys(cards, 0.0)
    for m in MEASURES:
        for name in cards:
            nearer = sum(fars[o][m] < fars[name][m] for o in cards)
            tied = sum(fars[o][m] == fars[name][m] for o in cards)
            ranks[name] += (nearer + 0.5 * (tied + 1)) / len(MEASURES)
    return sorted(((name, ranks[name], fars[name]) for name in cards), key=lambda row: (row[1], row[0]))


def cards_of(log):
    """{verb: (runs, card)} of a house log's runs that ended well: each measure's median over them."""
    by = {}
    with open(log, encoding='utf-8') as f:
        rows = [json.loads(line) for line in f if line.startswith('{')]
    for row in rows:
        got = (row.get('way') or {}).get('card')
        if row.get('result') == 'ok' and got:
            by.setdefault(row['verb'], []).append(got)
    return {verb: (len(got), {m: float(np.median([c[m] for c in got])) for m in MEASURES}) for verb, got in by.items()}


def _line(name, way, rank=None):
    """A card as a line of the table."""
    return '%-40s %s%s' % (name, '  '.join('%s %9.3f' % (m, way[m]) for m in MEASURES),
                           '' if rank is None else '  rank %.2f' % rank)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('logs', nargs='*', help='house logs (`house.py --every`), their verbs ranked by the person\'s way')
    parser.add_argument('--reference', action='store_true', help='the takes scored anew into tests/takes/ways.json')
    args = parser.parse_args(argv)
    if args.reference:
        with open(REFERENCE, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(measured(), f, indent=1, sort_keys=True)
            f.write('\n')
    person = column()
    with open(REFERENCE, encoding='utf-8') as f:
        for name, kept in json.load(f).items():
            print(_line('take %s (%.1f s, %.2f m/s)' % (name, kept['seconds'], kept['speed']), kept))
    print(_line('a person', person))
    cards = {}
    for log in args.logs:
        for verb, (runs, way) in cards_of(log).items():
            cards['%s %s (%d)' % (os.path.basename(log), verb, runs)] = way
    for name, rank, _far in ranked(cards, person):
        print(_line(name, cards[name], rank))
    return 0


if __name__ == '__main__':
    sys.exit(main())
