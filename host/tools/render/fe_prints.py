"""Every printed piece through the FE: held where it bears, loaded where its drive or a hand bears.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/fe_prints.py [--net] [NAME ...]
    fe_prints.read(name)      # {'kind', 'drives', 'margin', 'grams', 'h', 'cells', 'held', 'loaded'}

A piece is read in its sketch's frame amid the sketch's other parts (`scene`), voxelled on its bed - its layers
up, as it prints - at the finest voxel that keeps it under CELLS. The piece's voxels within CONTACT voxels of
another part bear on that part. A part named a drive (`fe_scenes.DRIVE`, its last word: a unit's still side, its output
ring, the unit drawn whole) loads the piece where it bears with its joint's loads at the margin (`knee_loads.loads`,
the joint by `fe_scenes.JOINTS` from the sketch and the part's first word): its swing about the drive's axis, the
larger of its lateral and torsional moments about either axis across it, its axial force along and across it - six
cases -, the piece held where it bears on all else; a piece on two drives is read each way and told the less. A
piece whose sketch shapes it (CASES) is read on that case, its load paths drawn by hand there; one checked by hand
(CHECKED) as that check reads it - the foot's half, amid the whole foot its sketch draws round it, as a beam. A
guard, a lid, a cover, a shim (HAND, its last word) carries no drive's loads, whatever it stands on: it is held
where it bears and pressed by a hand, HAND_N over a disc HAND_MM across, inward, where it stands farthest from its
holds - as is a piece no drive bears on. The margin is `topo.whole`'s: the polymer's allowable over the principal
stress, and ACROSS of it over the stress up the layers, read `topo.READ_OFF_MM` off the patches, where it
converges. A piece that bears on nothing is told 'unheld'.
"""
import functools
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import fe_scenes, primitives  # noqa: E402

#: The most voxels a piece is read on and the least voxel, mm; how near another part's face a voxel's middle
#: bears on it, in voxels.
CELLS, LEAST_MM, CONTACT = 60000, 0.8, 1.0
#: A hand's press on a piece no drive bears on, N, and the disc it spreads over, mm across.
HAND_N, HAND_MM = 200.0, 20.0
#: A reading's check: read again on FINER times the voxels, it holds within SETTLED of itself - a sharp inner corner's
#: peak grows with every refinement (the fork: x0.69, 0.40, 0.32 at 1.81, 1.25, 0.96 mm) and is no reading.
FINER, SETTLED = 2.5, 0.10
#: A piece's last word that makes it a hand's to press, never a drive's to load.
HAND = ('guard', 'lid', 'cover', 'shim', 'cage')
#: {piece: (the joint whose loads it bears, the parts that load it, the part whose axis its swing turns about -
#: None: the loading parts' own box)}: the bearing pieces no drive touches in their sketch - a tube's feet and
#: heads, the ankle's fork and levers -, held where they bear on all else. A cross is a joint: through it pass the
#: leg's forces, no moment about its pins ('cross': the leg's axial along and across).
PATHS = {'thigh foot': ('knee axes', ('thigh seat',), 'knee drive'),
         'shank head': ('knee axes', ('shank seat',), 'output ring'),
         'multi-clamp': ('knee axes', ('output ring',), 'output ring', ('shank tube', 'shank seat')),
         'shank foot': ('cross', ('fork', 'fork flange'), None), 'fork': ('cross', ('cross',), None),
         'pitch lever': ('ankle', ('bands', 'lugs'), 'bands'),
         'roll lever': ('ankle_roll', ('bands', 'lugs'), 'bands')}
#: A path's fourth, where given: the parts that hold it alone.
#: {piece: why it is not read yet}: pieces whose design loads come through a linkage not laid here - a drive's
#: peak is no design load (all-time peaks ran 3-5 times what a robot of its mass asks).
UNREAD = {'upper pectoral crank': "the pushrod's design force (`shoulder_rolled.linkage`) is not laid on it yet",
          'pitch leaf': "the leaf rod's design force is not laid on it yet", 'roll leaf': 'as the pitch leaf',
          'pitch leaf stem': 'as the leaves', 'roll leaf stem': 'as the leaves'}
#: Why a piece on a joint whose loads its build does not state is not read (`_stated`).
UNSTATED = "its joint's loads are not measured on this build (`tools/sim/legload.py --table --write`)"
#: {piece: the module whose `read` checks it by hand}: the foot's half, drawn amid the whole foot that would hold it
#: all over, read as the beam it is sized as (`foot_checked`).
CHECKED = {'foot half': 'foot_checked'}
#: {piece: (the module whose `cases` shape it, its case's name)}: read on those cases, their load paths drawn there.
CASES = {'yoke': ('leg_shaped', 'yoke'), 'block': ('leg_shaped', 'block'), 'thigh arm': ('leg_shaped', 'thigh arm'),
         'thigh knuckle': ('leg_shaped', 'thigh knuckle'), 'stator clamp': ('leg_shaped', 'stator clamp'),
         'trunk lever': ('trunk_shaped', 'lever')}
#: Peak memory per worker process, GB: a leg sketch (`PIECE_GB`) or an upper region (`ABOVE_GB`).
PIECE_GB, ABOVE_GB = 8.0, 12.0
#: The joints with no row of loads, read by their drive's peak alone (`drives.peak` of LEFT's joint): the ankle's.
#: The load models a reading may rest on: DIRECTIONAL ones are design loads along a frame measured on the sketch (the
#: knee's: x its axis, y up the shank); a drive's peak (LEFT) or the ENVELOPE - each joint's largest force and moment
#: laid every way across its drive's axis, that axis guessed from the part's spread (`_axis`) - only bound a reading
#: from above: no ground for a change to a piece.
LEFT = {'ankle': 'left_ankle', 'ankle_roll': 'left_ankle_roll'}
DIRECTIONAL = ('knee axes', 'cross')


def _bed(way):
    """3x3: the turn laying a piece on its bed - its rows (across, up, deep), up along `way`."""
    import numpy as np
    up = np.asarray(way, float) / np.linalg.norm(way)
    side = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < primitives.ALONG else (0.0, 1.0, 0.0))
    side /= np.linalg.norm(side)
    return np.array([side, up, np.cross(side, up)])


def _axis(tris):
    """(middle (3,), axis (3,)) of a drive drawn as a can: its box's middle, the way its spread stands apart - wrong for
    a part that is no plain can (an ankle drive drawn with its board and leads read y, laid along x): the readings it
    serves are ENVELOPE or a peak's, never a change's ground."""
    import numpy as np
    pts = tris.reshape(-1, 3)
    middle = 0.5 * (pts.min(axis=0) + pts.max(axis=0))
    spread, ways = np.linalg.eigh(np.cov((pts - middle).T))
    odd = int(np.argmax([abs(spread[k] - np.mean(np.delete(spread, k))) for k in range(3)]))
    return middle, ways[:, odd]


def _loads(joint):
    """{'swing', 'across' N mm, 'axial' N}: a joint's loads at the margin, its moments across the drive the larger
    of its lateral and its torsion; a joint with no row its drive's peak as its swing alone."""
    import numpy as np
    from machine.body import drives, mechatronics, structural
    from tools.render import knee_loads as kl
    if joint == 'knee axes':                             # the knee's design loads along its own frame's axes - x its
        got = kl.loads('knee')                           # axis, y up the shank, z ahead, as its load row's are
        force = structural.MARGIN * np.array(mechatronics.load_table()['knee']['force'], float)
        moment = np.array((got['swing'], got['torsion'], got['lateral']))
        return {'axes': [(f * way, np.zeros(3)) for f, way in zip(force, np.eye(3))]
                + [(np.zeros(3), m * way) for m, way in zip(moment, np.eye(3))]}
    if joint == 'cross':                                 # the leg's forces along the shank's own axes (the knee's
        force = structural.MARGIN * np.array(mechatronics.load_table()['knee']['force'], float)   # row: x its axis)
        return {'axes': [(f * way, np.zeros(3)) for f, way in zip(force, np.eye(3))]}   # a cross passes no moment
    if joint in LEFT:
        return {'swing': structural.MARGIN * 1e3 * drives.peak(LEFT[joint]), 'across': 0.0, 'axial': 0.0}
    got = kl.loads(joint)
    return {'swing': got['swing'], 'across': max(got['lateral'], got['torsion']), 'axial': got['axial']}


def _housings(others, parts, middles, room, h, knee_frame):
    """{drive part: [across, up, deep] MPa}: each drive the piece grips, its housing mounted in the band's bore
    (`topo.housed`: its wall's stretch) - a clamped housing carries across the piece's bore as the piece put together
    does. A housing's axis lies along the knee's frame's x where the sketch's loads are laid in that frame
    (`knee_frame`: its drives all coaxial with x, measured), else along its spread's (`_axis`); its radius and its
    length are its drawing's."""
    import numpy as np
    from tools.render import topo
    out = {}
    for part in parts:
        got = others[part]
        middle, axis = _axis(got)
        if knee_frame:
            axis = np.array((1.0, 0.0, 0.0))
        rel = got.reshape(-1, 3) - middle
        along = rel @ axis
        radius = float(np.linalg.norm(rel - np.outer(along, axis), axis=1).max())
        vox = middles - middle
        on = vox @ axis
        off = np.linalg.norm(vox - on[..., None] * axis, axis=-1)
        out[part] = topo.housed(1e3 * off, 1e3 * radius, (on >= along.min()) & (on <= along.max()), room, 1e3 * h)
    return out


def _filled(tris, turn, cells):
    """(a voxel's side m, the box's (low, high) corner, the room [across, up, deep], its voxels' middles, which of it are
    its skin) of a piece's `tris` on its bed (`turn`), `cells` voxels to its box at the most."""
    import numpy as np
    from tools.render import knee_mount as km, roomed
    pts = tris.reshape(-1, 3) @ turn.T
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    h = max(LEAST_MM * 1e-3, (float(np.prod(hi - lo)) / cells) ** (1.0 / 3.0))
    lo, hi = lo - 2.0 * h, hi + 2.0 * h
    grid = roomed.Grid(lo, hi, h)
    grid.mark(km.points([(t @ turn.T, None) for t in tris], 0.25 * h))
    room = grid.closed()
    skin = room & ~np.all([np.roll(room, s, axis=a) for a in range(3) for s in (-1, 1)], axis=0)
    return h, (lo, hi), room, np.stack(grid.centres(), axis=-1), skin


def _bearing(others, turn, h, corners, middles, skin):
    """{part: [across, up, deep]}: the skin's voxels each of `others` {part: tris} bears on, CONTACT off at the most: only
    what stands within reach of the piece's box (its `corners`) can."""
    import numpy as np
    from scipy.spatial import KDTree
    from tools.render import knee_mount as km
    bears, reach, (lo, hi) = {}, (CONTACT + 0.5) * h, corners
    for part, got in others.items():
        laid = got @ turn.T
        close = laid[np.all((laid.max(axis=1) >= lo - reach) & (laid.min(axis=1) <= hi + reach), axis=1)]
        if not len(close):
            continue
        near = KDTree(km.points([(t, None) for t in close], 0.5 * h))
        d, _i = near.query(middles[skin], distance_upper_bound=reach)
        mask = np.zeros(skin.shape, bool)
        mask[skin] = np.isfinite(d)
        if mask.any():
            bears[part] = mask
    return bears


def _pathed(name, bears, others, drives, joints, gripped):
    """(what bears, all else drawn, the drives, their joints, the drives it grips) of a piece whose load path PATHS names:
    the loading parts as one drive, 'load', held by the parts it names alone where it does; any other as it is."""
    import numpy as np
    if name not in PATHS:
        return bears, others, drives, joints, gripped
    joint, loading, about, *holding = PATHS[name]
    gripped = [p for p in gripped if p not in loading]
    if not any(p in bears for p in loading):
        return bears, others, drives, joints, gripped
    bears['load'] = np.any([bears.pop(p) for p in loading if p in bears], axis=0)
    if holding:
        bears = {p: m for p, m in bears.items() if p == 'load' or p in holding[0]}
    others = dict(others, load=others[about] if about else np.concatenate([others[p] for p in loading]))
    drives, joints = ['load'], {'load': joint}
    return bears, others, drives, joints, gripped


def _wrenches(got, turn, axis):
    """[(force N, moment N mm)] the bed's frame: a joint's loads (`_loads`) each alone, along its own frame's axes where it
    tells them, else about the drive's `axis` and two ways across it."""
    import numpy as np
    if 'axes' in got:
        return [(turn @ f, turn @ mo) for f, mo in got['axes']]
    none, across = np.zeros(3), np.linalg.svd(np.c_[axis, np.zeros((3, 2))].T)[2][1:]
    return [(none, got['swing'] * axis), (none, got['across'] * across[0]), (none, got['across'] * across[1]),
            (got['axial'] * axis, none), (got['axial'] * across[0], none), (got['axial'] * across[1], none)]


def _driven(drives, joints, others, bears, housings, at):
    """[(held, loaded, loads, the housings mounted)]: a case a drive - held where all else bears, the drive's joint's loads
    on its own patch about its middle (`at`: the bed's turn, its low corner)."""
    import numpy as np
    cases, (turn, lo) = [], at
    for drive in drives:
        held = np.any([m for p, m in bears.items() if p != drive], axis=0) if len(bears) > 1 else None
        if held is None or not held.any():
            continue
        middle, axis = _axis(others[drive])
        got: Any = _loads(joints[drive])
        spot, patch = 1e3 * (np.asarray(middle, float) @ turn.T - lo), bears[drive]
        cases.append((held, patch, [[(patch, f, mo, spot)] for f, mo in _wrenches(got, turn, turn @ axis)
                                    if np.any(f) or np.any(mo)],
                      sum((v for p, v in housings.items() if p != drive), np.zeros(patch.shape))))
    return cases


def _pressed(room, skin, bears, housings, middles, lo):
    """[(held, loaded, loads, the housings mounted)]: a hand's press (HAND_N over HAND_MM) where the skin is free, farthest
    from what holds the piece; none where it is held all over."""
    import numpy as np
    from scipy.spatial import KDTree
    held = np.any(list(bears.values()), axis=0)
    free = room & skin & ~held
    if not free.any():
        return []
    far = KDTree(middles[held]).query(middles[free])[0]
    press = middles[free][int(np.argmax(far))]
    near = free & (np.linalg.norm(middles - press, axis=-1) <= 0.5e-3 * HAND_MM)    # known(half its width, mm to m)
    inward = middles[room].mean(axis=0) - press
    force = HAND_N * inward / np.linalg.norm(inward)
    return [(held, near, [[(near, force, np.zeros(3), 1e3 * (press - lo))]], sum(housings.values(), np.zeros(room.shape)))]


def _rested(models):
    """What a piece's loads rest on, its drives' `models` (joints): a hand's press with none, a frame's measured axes, a
    drive's peak, or each joint's envelope."""
    return ('hand' if not models else 'directional' if models <= set(DIRECTIONAL)
            else 'peak' if models & set(LEFT) else 'envelope')


@functools.lru_cache(maxsize=None)
def _stated(joint):
    """Whether the build states what `joint` bears: its loads measured (`mechatronics.load_table`) - the knee's, where its
    forces are laid along its own frame's axes -, its drive's peak taken for them (LEFT), or a mount's own (MEASURED)."""
    from machine.body import mechatronics
    from tools.render import knee_loads as kl
    table = mechatronics.load_table()
    return 'knee' in table if joint in DIRECTIONAL else joint in table or joint in LEFT or joint in kl.MEASURED


def _unread(out: dict[str, Any]) -> dict[str, Any]:
    """`out`, a piece's, as told where it is not read: it bears on nothing, or its joint's loads are not stated."""
    return dict(out, kind='unread', why=UNSTATED) if out['bears'] else out


def case(name, cells=CELLS) -> dict[str, Any]:
    """{'case': a `topo` case on the piece's voxels or None, 'kind', 'drives', 'h', 'held', 'loaded'}."""
    from tools.render import topo
    tris, way, others, joints = fe_scenes.scene(name)
    turn = _bed(way)
    h, corners, room, middles, skin = _filled(tris, turn, cells)
    bears = _bearing(others, turn, h, corners, middles, skin)
    gripped = [p for p in bears if p in fe_scenes.drive_parts(others, joints)]   # before a named path narrows them
    drives = [] if name.split()[-1] in HAND else [p for p in bears if p in joints]
    bears, others, drives, joints, gripped = _pathed(name, bears, others, drives, joints, gripped)
    models = {joints[d] for d in drives}
    out: dict[str, Any] = {'kind': 'unheld', 'drives': drives, 'bears': sorted(bears), 'h': round(1e3 * h, 2),
                           'held': 0, 'loaded': 0, 'case': None, 'loads': _rested(models)}
    if not bears or not all(map(_stated, models)):
        return _unread(out)
    housings = _housings(others, gripped, middles @ turn, room, h, bool(models & set(DIRECTIONAL + tuple(LEFT))))
    cases = (_driven(drives, joints, others, bears, housings, (turn, corners[0])) if drives
             else _pressed(room, skin, bears, housings, middles, corners[0]))
    out['kind'] = 'drive' if drives else 'hand' if cases else 'held all over'
    if not cases:
        return out
    out['case'] = [topo.case('%s %d' % (name, k), room, held | patch, held, loads, 1e3 * h, 1.0,   # read off them:
                             mounted=mounted if mounted.any() else None)                      # `topo.READ_OFF_MM`
                   for k, (held, patch, loads, mounted) in enumerate(cases)]
    out['held'], out['loaded'] = int(cases[0][0].sum()), int(cases[0][1].sum())
    return out


def read(name, cells=CELLS):
    """{'kind', 'drives', 'margin', 'grams', 'h', 'cells', 'held', 'loaded'}: the piece's least margin over its
    readings (`topo.whole`), None where it bears on nothing."""
    import importlib
    from tools.render import topo
    if name in UNREAD:
        return {'kind': 'unread', 'drives': [], 'bears': [], 'margin': None, 'grams': None, 'h': 0.0, 'cells': 0,
                'held': 0, 'loaded': 0, 'why': UNREAD[name], 'loads': None, 'converged': None}
    if name in CHECKED:                                  # checked by hand, as it is sized
        got = importlib.import_module('tools.render.' + CHECKED[name]).read()
        return {'kind': 'beam', 'drives': [], 'bears': [], 'margin': got['margin'], 'grams': None, 'h': 0.0,
                'cells': 0, 'held': 0, 'loaded': 0, 'loads': 'case', 'converged': None}
    if name.startswith('trunk frame '):                  # the pelvis's frame read whole, on its keepers (`trunk_held`)
        from tools.render import trunk_held
        return {'kind': 'assembly', 'drives': [], 'bears': [], 'margin': trunk_held.read().get(name), 'grams': None,
                'h': 1e3 * trunk_held.H_M, 'cells': 0, 'held': 0, 'loaded': 0, 'loads': 'assembly', 'converged': None}
    if name in CASES:                                    # its sketch's own case, its load paths drawn by hand
        module, called = CASES[name]
        c = importlib.import_module('tools.render.' + module).cases()[called]
        told = topo.whole(c)
        return {'kind': 'shaped', 'drives': [], 'bears': [], 'margin': round(told['margin'], 2), 'loads': 'case',
                'converged': None,
                'grams': round(told['grams'], 1),
                'h': c['h'], 'cells': int(c['room'].sum()), 'held': int(c['held'].sum()), 'loaded': 0}
    got = case(name, cells)
    out = {k: v for k, v in got.items() if k != 'case'}
    if not got['case']:
        return dict(out, margin=None, coarse=None, converged=None, grams=None, cells=0)
    told = [topo.whole(c) for c in got['case']]
    coarse = min(t['margin'] for t in told)              # read again on FINER the voxels: what holds is a reading,
    finer = case(name, int(FINER * cells))['case']
    if not finer:
        return dict(out, margin=round(coarse, 2), coarse=round(coarse, 2), converged=False,
                    grams=round(told[0]['grams'], 1), cells=int(got['case'][0]['room'].sum()))
    fine = min(topo.whole(c)['margin'] for c in finer)   # a corner's peak runs on
    return dict(out, margin=round(fine, 2), coarse=round(coarse, 2), converged=abs(fine - coarse) <= SETTLED * coarse,
                grams=round(told[0]['grams'], 1), cells=int(got['case'][0]['room'].sum()))


def _sketched(names, net=False):
    """Read `names` in this process, one after another, under its guard: a JSON line each on stdout - with `net`
    its net sections too (`fe_net`)."""
    import json
    from tools.dev import background
    from tools.render import prints
    legs = {p[0] for p in prints.PIECES}
    background.guarded(PIECE_GB if all(name in legs for name in names) else ABOVE_GB, alone=True)
    for name in names:
        try:
            got: dict[str, Any] = dict(piece=name, **read(name))
            if net:
                from tools.render import fe_net
                got['net'] = fe_net.read(name)
        except Exception as fault:                       # told and passed: one piece's fault reads no other
            got = {'piece': name, 'fault': '%s: %s' % (type(fault).__name__, fault)}
        print(json.dumps(got), flush=True)


def main(argv=None):
    """Read the named or all printed pieces across memory-throttled worker processes (`PIECE_GB` per leg sketch,
    `ABOVE_GB` per upper region)."""
    import argparse
    import concurrent.futures
    import json
    import subprocess
    from machine.process import tether
    from tools.dev import background, focus, ledger
    from tools.render import prints, upper_printed
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='*', help="pieces (`prints`'), every one by default")
    parser.add_argument('--here', action='store_true', help="read them in this process (a worker's share)")
    parser.add_argument('--net', action='store_true', help="read each one's net sections too (`fe_net`)")
    args = parser.parse_args(argv)
    names = args.names or [p[0] for p in prints.PIECES + prints.trunk() + upper_printed.rows()]
    if args.here:
        _sketched(names, args.net)
        return 0
    background.lower()
    groups: dict = {}
    sketches = {p[1] for p in prints.PIECES}
    for name in names:                                   # a leg's pieces a sketch, those above the legs a region each
        groups.setdefault(next((p[1] for p in prints.PIECES if p[0] == name), None) or fe_scenes.region_of(name)
                          or 'above', []).append(name)

    def run(item):
        idx, (key, group) = item
        group_gb = PIECE_GB if key in sketches else ABOVE_GB
        with ledger.reserved(1, group_gb, 'fe-%d' % idx):
            with subprocess.Popen([sys.executable, '-X', 'utf8', '-u', os.path.abspath(__file__), '--here',
                                   *(['--net'] if args.net else []), *group],
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                  encoding='utf-8', errors='replace') as proc:
                tether.hold(proc)
                try:
                    stdout, stderr = proc.communicate()
                finally:
                    if proc.poll() is None:
                        focus.kill_tree(proc.pid)
        lines = [json.loads(line) for line in stdout.splitlines() if line.startswith('{')]
        done = {line['piece'] for line in lines}
        tail = (stderr.strip().splitlines() or ['exit %d' % proc.returncode])[-1]
        return lines + [{'piece': name, 'fault': tail} for name in group if name not in done]

    each = PIECE_GB if set(groups) <= sketches else ABOVE_GB   # a region above the legs stands the whole round it
    jobs = background.workers(each, most=len(groups))
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        for lines in pool.map(run, enumerate(groups.items())):
            for line in lines:
                print(json.dumps(line), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
