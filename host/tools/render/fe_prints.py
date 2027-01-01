"""Every printed piece through the FE: held where it bears, loaded where its drive or a hand bears.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/fe_prints.py [--net] [NAME ...]
    fe_prints.read(name)      # {'kind', 'drives', 'margin', 'grams', 'h', 'cells', 'held', 'loaded'}

A PRINT'S STRENGTH MEANS NOTHING UNLESS THE DRIVES SIT CLAMPED IN IT. A clamp is stiff because of what fills it, as a fork's tube
fills the thin clamps of its crown: read as an empty hole it goes oval, and the knee's large clamp bore x0.68 so, x0.94 with its drive's
ring in it. So every drive a print grips is mounted in its bore, the one that loads it too (`fe_rooms.housings`), and a print whose drive
is not there is refused, never read (`_clamped`).

A piece is read in its sketch's frame amid the sketch's other parts (`scene`), voxelled on its bed - its layers
up, as it prints - at the finest voxel that keeps it under CELLS (`fe_rooms`). The piece's voxels within its CONTACT voxels of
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

from tools.render import fe_rooms as fr, fe_scenes  # noqa: E402

#: The most voxels a piece is read on.
CELLS = 60000
#: A hand's press on a piece no drive bears on, N, and the disc it spreads over, mm across.
HAND_N, HAND_MM = 200.0, 20.0
#: A reading's check: read again on FINER times the voxels, it holds within SETTLED of itself - a sharp inner corner's
#: peak grows with every refinement (the fork: x0.69, 0.40, 0.32 at 1.81, 1.25, 0.96 mm) and is no reading.
FINER, SETTLED = 2.5, 0.10
#: A piece's last word that makes it a hand's to press, never a drive's to load.
HAND = ('guard', 'lid', 'cover', 'shim', 'cage')
#: {piece: (the joint whose loads it bears, the parts that load it, the part whose axis its swing turns about -
#: None: the loading parts' own box)}: the bearing pieces no drive touches in their sketch - a tube's feet and
#: heads -, held where they bear on all else. A cross is a joint: through it pass the
#: leg's forces, no moment about its pins ('cross': the leg's axial along and across).
PATHS: dict[str, Any] = {}
#: A path's fourth, where given: the parts that hold it alone.
#: {piece: why it is not read yet}: pieces whose design loads come through a linkage not laid here - a drive's
#: peak is no design load (all-time peaks ran 3-5 times what a robot of its mass asks).
UNREAD = {'upper pectoral crank': "the pushrod's design force (`shoulder_rolled.linkage`) is not laid on it yet",
          'pitch leaf': "the leaf rod's design force is not laid on it yet", 'roll leaf': 'as the pitch leaf'}
#: Why a piece on a joint whose loads its build does not state is not read (`_stated`).
UNSTATED = "its joint's loads are not measured on this build (`tools/sim/legload.py --table --write`)"
#: {piece: the module whose `read` checks it by hand}: the foot's half, drawn amid the whole foot that would hold it
#: all over, read as the beam it is sized as (`foot_checked`).
CHECKED = {'foot half': 'foot_checked'}
#: {piece: (the module whose `cases` shape it, its case's name)}: read on those cases, their load paths drawn there.
CASES = {'yoke': ('leg_shaped', 'yoke'), 'block': ('leg_shaped', 'block'), 'thigh arm': ('leg_shaped', 'thigh arm'),
         'thigh knuckle': ('leg_shaped', 'thigh knuckle'), 'stator clamp': ('leg_shaped', 'stator clamp'), 'multi-clamp': ('leg_shaped', 'multi-clamp'),
         'fork': ('leg_shaped', 'fork'), 'pitch lever': ('leg_shaped', 'pitch lever'), 'roll lever': ('leg_shaped', 'roll lever'),
         'pitch leaf head': ('leg_shaped', 'pitch leaf head'), 'roll leaf head': ('leg_shaped', 'roll leaf head'), 'trunk lever': ('trunk_shaped', 'lever')}
#: Peak memory per worker process, GB: a leg sketch (`PIECE_GB`) or an upper region (`ABOVE_GB`).
PIECE_GB, ABOVE_GB = 8.0, 12.0
#: The joints with no row of loads, read by their drive's peak alone (`drives.peak` of LEFT's joint): the ankle's.
#: The load models a reading may rest on: DIRECTIONAL ones are design loads along a frame measured on the sketch (the
#: knee's: x its axis, y up the shank); a drive's peak (LEFT) or the ENVELOPE - each joint's largest force and moment
#: laid every way across its drive's axis, that axis guessed from the part's spread (`fe_rooms.axis_of`) - only bound a reading
#: from above: no ground for a change to a piece.
LEFT = {'ankle': 'left_ankle', 'ankle_roll': 'left_ankle_roll'}
DIRECTIONAL = ('knee axes', 'cross')


def _loads(joint):
    """{'swing', 'across' N mm, 'axial' N}: a joint's loads at the margin, its moments across the drive the larger
    of its lateral and its torsion; a joint with no row its drive's peak as its swing alone; a directional one's a unit of each along its frame's
    'axes' and how much of each at once, 'rows' (`met_loads`)."""
    import numpy as np
    from machine.body import drives, mechatronics, structural
    from tools.render import knee_loads as kl
    if joint in DIRECTIONAL:                             # the knee's design loads along its own frame's axes - x its axis, y up the shank, z ahead, as
        from tools.render import met_loads                # its load row's are -, or the leg's forces along them through a cross, which passes no moment
        got, whole = kl.loads('knee'), joint == 'knee axes'
        force = structural.MARGIN * np.array(mechatronics.load_table()['knee']['force'], float)
        moment = np.array((got['swing'], got['torsion'], got['lateral'])) * whole
        count = 6 if whole else 3
        rows = met_loads.rows('knee' if whole else 'ankle', force, moment)[:, :count]
        return {'axes': [(way, np.zeros(3)) for way in np.eye(3)] + [(np.zeros(3), way) for way in np.eye(3)][:count - 3], 'rows': rows}
    if joint in LEFT:
        return {'swing': structural.MARGIN * 1e3 * drives.peak(LEFT[joint]), 'across': 0.0, 'axial': 0.0}
    got = kl.loads(joint)
    return {'swing': got['swing'], 'across': max(got['lateral'], got['torsion']), 'axial': got['axial']}


def _pathed(name, bears, others, drives, joints):
    """(what bears, all else drawn, the drives, their joints) of a piece whose load path PATHS names:
    the loading parts as one drive, 'load', held by the parts it names alone where it does; any other as it is."""
    import numpy as np
    if name not in PATHS:
        return bears, others, drives, joints
    joint, loading, about, *holding = PATHS[name]
    if not any(p in bears for p in loading):
        return bears, others, drives, joints
    bears['load'] = np.any([bears.pop(p) for p in loading if p in bears], axis=0)
    if holding:
        bears = {p: m for p, m in bears.items() if p == 'load' or p in holding[0]}
    others = dict(others, load=others[about] if about else np.concatenate([others[p] for p in loading]))
    drives, joints = ['load'], {'load': joint}
    return bears, others, drives, joints


def _wrenches(got, turn, axis):
    """[(force N, moment N mm)] the bed's frame: a joint's loads (`_loads`) each alone, along its own frame's axes where it
    tells them, else about the drive's `axis` and two ways across it."""
    import numpy as np
    if 'axes' in got:
        return [(turn @ f, turn @ mo) for f, mo in got['axes']]
    none, across = np.zeros(3), np.linalg.svd(np.c_[axis, np.zeros((3, 2))].T)[2][1:]
    return [(none, got['swing'] * axis), (none, got['across'] * across[0]), (none, got['across'] * across[1]),
            (got['axial'] * axis, none), (got['axial'] * across[0], none), (got['axial'] * across[1], none)]


def _driven(name, drives, joints, others, bears, housings, at):
    """[(held, loaded, loads, the housings mounted, how much of each load at once or None)]: a case a drive - held where all else bears, the drive's joint's loads
    on its own patch about its middle (`at`: the bed's turn, its low corner), every drive's housing in its bore: the one that loads the
    piece stands clamped in it as well, and a bore read empty round it went oval - the knee's large clamp x0.68, its ring in it x0.94."""
    import numpy as np
    _clamped(name, housings)
    cases, (turn, lo) = [], at
    for drive in drives:
        held = np.any([m for p, m in bears.items() if p != drive], axis=0) if len(bears) > 1 else None
        if held is None or not held.any():
            continue
        middle, axis = fr.axis_of(others[drive])
        got: Any = _loads(joints[drive])
        spot, patch = 1e3 * (np.asarray(middle, float) @ turn.T - lo), bears[drive]
        cases.append((held, patch, [[(patch, f, mo, spot)] for f, mo in _wrenches(got, turn, turn @ axis)
                                    if np.any(f) or np.any(mo)],
                      sum(housings.values(), np.zeros(patch.shape)), got.get('rows')))
    return cases


def _clamped(name, housings):
    """Raises where a print bears on a drive whose housing is not mounted in it: its strength would mean nothing."""
    from machine.errors import MachineError
    empty = [p for p, housing in housings.items() if not housing.any()]
    if empty:
        raise MachineError('refused: the %s is read with no drive clamped in it (%s): its strength means nothing so' % (name, ', '.join(empty)))


def _pressed(room, skin, bears, housings, middles, lo):
    """[(held, loaded, loads, the housings mounted, None)]: a hand's press (HAND_N over HAND_MM) where the skin is free, farthest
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
    return [(held, near, [[(near, force, np.zeros(3), 1e3 * (press - lo))]], sum(housings.values(), np.zeros(room.shape)), None)]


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


def _told(name, out, cases, stood, clamps_) -> dict[str, Any]:
    """`out`, a piece's, with its `cases` (`_driven`, `_pressed`) laid for `topo` where they are `stood` (its room, its turn, its voxels' low corner and middles, m, their side, m): as it is screwed where it has `clamps_`, its slits open, its screws
    across them, and what they press it onto its drives with."""
    import numpy as np
    from tools.render import gripped as grips, topo
    room, turn, low, middles, h = stood
    laid = [dict(topo.case('%s %d' % (name, k), room, held | patch, held, loads, 1e3 * h, 1.0,          # read off them: `topo.READ_OFF_MM`
                           mounted=mounted if mounted.any() else None), stands=(turn, 1e3 * low), **({} if rows is None else {'rows': rows}))
            for k, (held, patch, loads, mounted, rows) in enumerate(cases)]
    spots = tuple(np.moveaxis(1e3 * middles @ turn, -1, 0))
    return dict(out, case=[grips.laid(c, clamps_, spots, *c['stands']) for c in laid] if clamps_ else laid, held=int(cases[0][0].sum()), loaded=int(cases[0][1].sum()), spots=spots)


def case(name, cells=CELLS) -> dict[str, Any]:
    """{'case': a `topo` case on the piece's voxels or None, 'solid': its faces, m (`cut_cells.laid`), 'kind', 'drives', 'h', 'held', 'loaded'}."""
    from tools.render import clamps
    tris, way, others, joints = fe_scenes.scene(name)
    turn = fr.bed(way)
    h, corners, room, middles, skin = fr.filled(tris, turn, cells)
    bears = fr.bearing(others, turn, h, corners, middles, skin)
    gripped = [p for p in bears if p in fe_scenes.drive_parts(others, joints)]   # before a named path takes them for one
    drives = [] if name.split()[-1] in HAND else [p for p in bears if p in joints]
    drawn = others
    bears, others, drives, joints = _pathed(name, bears, others, drives, joints)
    models = {joints[d] for d in drives}
    out: dict[str, Any] = {'kind': 'unheld', 'drives': drives, 'bears': sorted(bears), 'h': round(1e3 * h, 2),
                           'held': 0, 'loaded': 0, 'case': None, 'loads': _rested(models), 'solid': tris}
    if not bears or not all(map(_stated, models)):
        return _unread(out)
    housings = fr.housings(drawn, gripped, middles @ turn, room, h, bool(models & set(DIRECTIONAL + tuple(LEFT))))
    cases = (_driven(name, drives, joints, others, bears, housings, (turn, corners[0])) if drives
             else _pressed(room, skin, bears, housings, middles, corners[0]))
    out['kind'] = 'drive' if drives else 'hand' if cases else 'held all over'
    return _told(name, out, cases, (room, turn, corners[0], middles, h), clamps.of(name)) if cases else out


def bare(name, cells=CELLS):
    """(the first case of the piece `name`, its solid not stood in it, its voxels' middles (x, y, z), mm, the drawing's frame): what its clamps' grip is reckoned on."""
    got = case(name, cells)
    return got['case'][0], got['spots']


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
        c = importlib.import_module('tools.render.' + module).one(called)
        told = topo.whole(c)
        return {'kind': 'shaped', 'drives': [], 'bears': [], 'margin': round(told['margin'], 2), 'loads': 'case',
                'converged': None,
                'grams': round(told['grams'], 1),
                'h': c['h'], 'cells': int(c['room'].sum()), 'held': int(c['held'].sum()), 'loaded': 0}
    from tools.render import cut_cells
    got, laid = case(name, cells), lambda one: [topo.whole(cut_cells.laid(c, one['solid'])) for c in one['case']]
    out = {k: v for k, v in got.items() if k not in ('case', 'solid')}
    if not got['case']:
        return dict(out, margin=None, coarse=None, converged=None, grams=None, cells=0)
    told = laid(got)
    coarse = min(t['margin'] for t in told)              # read again on FINER the voxels: what holds is a reading,
    finer = case(name, int(FINER * cells))
    if not finer['case']:
        return dict(out, margin=round(coarse, 2), coarse=round(coarse, 2), converged=False,
                    grams=round(told[0]['grams'], 1), cells=int(got['case'][0]['room'].sum()))
    fine = min(t['margin'] for t in laid(finer))         # a corner's peak runs on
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
