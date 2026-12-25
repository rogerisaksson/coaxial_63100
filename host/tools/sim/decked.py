#!/usr/bin/env python3
"""A craft's card flown near the deck: each stage's heights and its lowest point over airs and seeds.

    python tools/sim/decked.py quad                          # every air, 12 seeds, a row a stage
    python tools/sim/decked.py helicopter --seeds 24 --jobs 16
    python tools/sim/decked.py quad --text quadcopter_15in   # a variant's text
    row = decked.flown('quad', 'gusty', 3)                   # {'hit', 'landed', 'rows': [a stage's]}
    row = decked.flown('quad', 'gusty', 3, knock=('split-s', 1, 1.0))   # knocked 1 m/s down as that stage begins

A flight is the craft's card once through in an air of `weather.AIR` from a seed, all four crafts on their
instruments (`senses.eyes`) from the same seed where `eyed`, or on their truth where not. A stage's row: the height
asked, where and how fast it was entered, the frame's least and most height over it, and the lowest point of the
whole craft - every shape of the frame as it is turned, not its middle, and the ornithopter's wing tips at the
bottom of the stroke asked (`swept`): its shapes are its wings at mid stroke - over the floor. Over the flights a stage's
`need` is the most its lowest point came under its entry, and its spread that need's deviation: what a text's
height for it is the floor's mark and the margin over.
"""
import argparse
import importlib
import json
import math
import os
import statistics
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

#: A flight's commit, GB, the passes a second the aerobat is stepped at (the helicopter and the ornithopter fly their
#: page's steps, `flights.stepped`), and the most a card may take, s (`flights.LIMIT_S`, the aerobat's in wind longer).
RUN_GB, PASSES_HZ, LIMIT_S = 0.4, 120.0, {'quad': 120.0, 'helicopter': 115.0, 'ornithopter': 115.0, 'aerobat': 240.0}
#: MuJoCo's shapes by their number: a sphere, a capsule, a cylinder, a box, a mesh.
SPHERE, CAPSULE, CYLINDER, BOX, MESH = 2, 3, 5, 6, 7


def lowest(sky):
    """The lowest point of the frame's shapes over the floor, m: each shape's own reach down as it is turned."""
    from machine import blas
    model, data, low = sky.model, sky.data, math.inf
    for g in sky._mine:
        y, turn, size, shape = data.geom_xpos[g][1], data.geom_xmat[g], model.geom_size[g], int(model.geom_type[g])
        row = (turn[3], turn[4], turn[5])
        if shape == SPHERE:
            y -= size[0]
        elif shape == CAPSULE:
            y -= size[0] + size[1] * abs(row[2])
        elif shape == CYLINDER:
            y -= size[0] * math.sqrt(max(0.0, 1.0 - row[2] * row[2])) + size[1] * abs(row[2])
        elif shape == BOX:
            y -= sum(abs(row[k]) * size[k] for k in range(3))
        elif shape == MESH:
            mesh = model.geom_dataid[g]
            first, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            y += float(blas.mm(model.mesh_vert[first:first + count], row).min())
        else:
            raise ValueError('a shape of kind %d' % shape)
        low = min(low, y)
    return float(low)


#: The phases of a stroke a tip's height is read at.
PHASES = 17


def swept(sky, controls):
    """The lowest a wing tip of the ornithopter comes over the floor on the stroke `controls` ask, m: each wing its
    span from its shoulder, swung the stroke's angle either way about the frame's nose, at the phase that is lowest."""
    from machine.aircraft.ornithopter import airframe
    stroke = math.radians(abs(airframe.wing_kinematics(controls, (0.0, 0.0))[1]))
    turn, at = sky.data.xmat[sky.frame], sky.data.xpos[sky.frame]
    low = math.inf
    for z in (airframe.FORE_Z, airframe.AFT_Z):
        for side in (-1.0, 1.0):
            root = at[1] + turn[3] * side * airframe.SHOULDER_X + turn[4] * airframe.SHOULDER_Y + turn[5] * z
            for k in range(PHASES):
                phase = stroke * (2.0 * k / (PHASES - 1) - 1.0)
                low = min(low, root + airframe.WING_SPAN * (turn[3] * side * math.cos(phase)
                                                            + turn[4] * math.sin(phase)))
    return float(low)


def _noted(rows, name, row, before, sky, under=math.inf):
    """A pass noted in its stage's row of `rows`, a new one where the stage changed: `before` the frame as entered,
    `under` a point of the craft its shapes do not hold."""
    state = sky.state()
    if not rows or rows[-1]['name'] != name:
        rows.append({'name': name, 'h0': float(before['h']), 'v0': float(before['v']), 'hmin': math.inf,
                     'hmax': -math.inf, 'low': math.inf, 'tilt': 0.0})
    at = rows[-1]
    at.update(ask=row['height'], hend=float(state['h']), hmin=min(at['hmin'], float(state['h'])),
              hmax=max(at['hmax'], float(state['h'])), low=min(at['low'], lowest(sky), under),
              tilt=max(at['tilt'], math.degrees(math.acos(max(-1.0, min(1.0, float(state['turn'][1][1])))))))


def _knocked(sky, rows, name, knock):
    """`sky`'s frame knocked down `knock`'s m/s as its stage - (name, its turn in the card, m/s) - begins: an impulse
    of its mass by that, once."""
    turn = sum(row['name'] == name for row in rows) + 1
    if knock and (name, turn) == tuple(knock[:2]) and (not rows or rows[-1]['name'] != name):
        sky.data.qvel[1] -= knock[2]


def _quad(air, seed, eyed, knock=None):
    """(the stages' rows, what was struck, landed) of the quad's card on its core (`streams.Flight`)."""
    from machine.aircraft import aerobatics, aerokin, senses
    from tools.sim import streams
    card = aerobatics.CARD
    flight = streams.Flight(air=air, eyes=senses.eyes(seed) if eyed else None)
    route, law, rows, t = aerobatics.routine(card), aerokin.fresh(), [], 0.0
    while t < LIMIT_S['quad']:
        name, row = streams.asked(flight, route, law, t, 0.01)
        if rows and rows[-1]['name'] == card[-1][0] and name == card[0][0]:
            return rows, flight.sky.hit, True
        _knocked(flight.sky, rows, name, knock)
        before = flight.sky.state()
        streams.flew(flight, route, law, row, 0.01)
        _noted(rows, name, row, before, flight.sky)
        t += 0.01
    return rows, flight.sky.hit, False


def _wing_law(craft, air, eyes):
    """Run the aerobat card at `PASSES_HZ` in `air` on `eyes`."""
    from machine.aircraft import aerobatics, aerokin, airfield, senses, weather
    dt = 1.0 / PASSES_HZ
    sky, core, law = craft.Sky(airfield.solids()), craft.Core(), aerokin.fresh()
    sky.stand(False)
    route, rows = aerobatics.routine(craft.CARD), []
    for k in range(int(LIMIT_S['aerobat'] / dt)):
        state = sky.state()
        told = senses.told(eyes, sky.state(False), dt) if eyes is not None else state
        route['seen'] = dict(aerokin.seen(law, told, dt, craft.PULL_MAX, craft.PULL_MAX), spent=False)
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        ans = core.step(law, row, told, dt, craft.PULL_MAX)
        if air is not None:
            weather.blown(air, dt)
        sky.step(ans.speeds + ans.controls, dt, air)
        _noted(rows, stage, row, state, sky)
        if sky.hit is not None:
            break
        if [r['name'] for r in rows[-2:]] == ['land', 'idle']:
            return rows, sky.hit, True
    return rows, sky.hit, False


def _rotor_law(kind, craft, air, eyes):
    """Run the helicopter or ornithopter card on `flights.stepped` in `air` on `eyes`."""
    from machine.aircraft import aerobatics, aerokin
    from tools.sim import flights
    dt = flights.STEP_S
    sky, core, law = craft.Sky(), craft.Core(), aerokin.fresh()
    route, rows, is_orni = aerobatics.routine(craft.CARD), [], kind == 'ornithopter'
    for k in range(round(LIMIT_S[kind] / dt)):
        state = sky.state()
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        for _state, ans in flights.stepped(sky, core, law, row, craft.PULL_MAX, air, eyes=eyes):
            _noted(rows, stage, row, state, sky, swept(sky, ans.controls) if is_orni else math.inf)
        if [r['name'] for r in rows[-2:]] == ['land', 'idle']:
            return rows, sky.hit, True
    return rows, sky.hit, False


def _law(kind, air, seed=1, eyed=True):
    """(the stages' rows, what was struck, landed) of the helicopter's, the ornithopter's or the aerobat's card on
    its law (`flights`' loops), in `air` on `senses.eyes(seed)` where `eyed`: the helicopter's and the ornithopter's
    on their page's steps (`flights.stepped`), each pass noted, the aerobat's a pass of 1 / PASSES_HZ s."""
    from machine.aircraft import senses
    craft = importlib.import_module('machine.aircraft.' + kind)
    eyes = senses.eyes(seed) if eyed else None
    return _wing_law(craft, air, eyes) if kind == 'aerobat' else _rotor_law(kind, craft, air, eyes)


def flown(kind, air='calm', seed=1, eyed=True, knock=None):
    """{'kind', 'air', 'seed', 'hit', 'landed', 'rows'}: `kind`'s card in the air `air` of `seed` - 'still', none -,
    the quad's knocked down as `knock`'s stage begins (`_knocked`)."""
    from machine.aircraft import weather
    blows = None if air == 'still' else weather.air(seed, air)
    rows, hit, landed = _quad(blows, seed, eyed, knock) if kind == 'quad' else _law(kind, blows, seed, eyed)
    return {'kind': kind, 'air': air, 'seed': seed, 'hit': hit, 'landed': landed, 'rows': rows}


def _job_flown(job):
    """Run one `(kind, air, seed[, stage, turn, m_s])` tuple through `flown`."""
    knock = (str(job[3]), int(job[4]), float(job[5])) if len(job) > 3 else None
    return flown(str(job[0]), str(job[1]), int(job[2]), knock=knock)


def flights(jobs, asked=None, text=None):
    """[`flown`'s] of `jobs`, [(kind, air, seed) or (kind, air, seed, a knock's stage, turn, m/s)], across
    worker processes (`--batch`): `text` the variant its kind flies, or its own."""
    from tools.dev import background
    if not jobs:
        return []
    n = max(1, background.workers(RUN_GB, asked=asked, most=len(jobs)))
    batches = [list(jobs[i::n]) for i in range(n) if jobs[i::n]]

    def run_batch(batch):
        kinds = {'COAXIAL_' + str(j[0]).upper(): text for j in batch} if text else {}
        env = dict(os.environ, PYTHONPATH=HOST, **kinds)
        run = subprocess.run([sys.executable, '-X', 'utf8', os.path.abspath(__file__), '--batch', json.dumps(batch)],
                             cwd=HOST, capture_output=True, text=True, env=env)
        got = [json.loads(line) for line in run.stdout.splitlines() if line.startswith('{')]
        if len(got) == len(batch):
            return got
        return got + [{'kind': j[0], 'air': j[1], 'seed': j[2], 'hit': 'lost', 'landed': False,
                       'rows': [], 'error': run.stderr[-300:]} for j in batch[len(got):]]

    with ThreadPoolExecutor(len(batches)) as pool:
        parts = list(pool.map(run_batch, batches))
    out: list[dict] = [{}] * len(jobs)
    for i, part in enumerate(parts):
        out[i::n] = part
    return out


def stages(got):
    """[a stage's summary] over the flights `got`, in the first's order, a stage by its name and its turn in the
    card: {'name', 'n', 'ask', 'entry': its entries' median, 'low': the least lowest point, 'top': the most
    height, 'need': the most a lowest point came under its entry, 'spread': that need's deviation}."""
    keyed = {}
    for flight in got:
        seen = {}
        for row in flight['rows']:
            seen[row['name']] = seen.get(row['name'], 0) + 1
            keyed.setdefault((row['name'], seen[row['name']]), []).append(row)
    out = []
    for (name, _turn), rows in keyed.items():
        needs = [row['h0'] - row['low'] for row in rows]
        out.append({'name': name, 'n': len(rows), 'ask': rows[0]['ask'],
                    'entry': statistics.median(row['h0'] for row in rows), 'low': min(row['low'] for row in rows),
                    'top': max(row['hmax'] for row in rows), 'need': max(needs), 'spread': statistics.pstdev(needs),
                    'ends': (min(row['hend'] for row in rows), max(row['hend'] for row in rows))})
    return out


def main(argv=None):
    """A kind's card over every air and `--seeds` seeds, a row a stage; 1 where a flight struck or did not land."""
    from machine.aircraft import weather
    parser = argparse.ArgumentParser(description="A craft's card near the deck, over airs and seeds.")
    parser.add_argument('kind', nargs='?', default='quad')
    parser.add_argument('--seeds', type=int, default=12)
    parser.add_argument('--jobs', type=int, default=None)
    parser.add_argument('--text', default=None, help="a variant's text (COAXIAL_<KIND>)")
    parser.add_argument('--one', nargs='+', metavar='KIND AIR SEED [STAGE TURN M_S]')
    parser.add_argument('--batch', default=None)
    args = parser.parse_args(argv)
    if args.one:
        print(json.dumps(_job_flown(args.one)))
        return 0
    if args.batch:
        for job in json.loads(args.batch):
            print(json.dumps(_job_flown(job)), flush=True)
        return 0
    got = flights([(args.kind, air, seed) for air in weather.AIR for seed in range(1, args.seeds + 1)], args.jobs,
                  args.text)
    bad = [(f['air'], f['seed'], f['hit'] or 'not landed') for f in got if f['hit'] or not f['landed']]
    print('%s: %d flights, %d struck or not landed %s' % (args.kind, len(got), len(bad), bad[:6] or ''))
    print('%-16s %4s %8s %7s %7s %7s %6s %6s  %s' % ('stage', 'n', 'ask', 'entry', 'low', 'top', 'need', 'spread',
                                                     'ends'))
    for s in stages(got):
        print('%-16s %4d %8.2f %7.2f %7.3f %7.2f %6.3f %6.3f  %.2f..%.2f' % (
            s['name'], s['n'], s['ask'], s['entry'], s['low'], s['top'], s['need'], s['spread'], *s['ends']))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
