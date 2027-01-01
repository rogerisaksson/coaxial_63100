"""How a clamp presses on its drive: what of its screws' pull arrives there, and where.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/gripped.py 'multi-clamp' [--write]
    clamp = gripped.Clamp('multi-clamp band', ears, torque, thrust, (x0, x1))       # a ring's ears (`pinched.Ears`) and what its drive asks of it, N mm and N
    c = gripped.laid(c, [clamp], spots, turn, corner)        # a `topo` case with its screws, and what they press the print onto its drives with

A printed bore is PLAY_MM wider than the housing it goes round, and a slit ring bends before it grips: what its screws pull goes first to close it. Reckoned on the print alone, its slit
open: how each patch of its bore moves for the screws' pull and for a push on each other patch; then the least push that keeps every patch out of a drive that is stiff and lies where
it will, nowhere pulling. A band whose slit ended at the floor of the cage beside it got 26 % of a free ring's push at 0.1 mm of play, two thirds of that on the outer third of its
width: the cage, a whole ring, held it open. With the slit 18 mm on into the cage, 65 %.

As it is drawn on, a ring slides on its drive toward its slit and is held back there: its pull dies off round it (`pinched.slid`), and it presses the less.
"""
import argparse
import functools
import math
import os
import sys
import tomllib
from typing import Any, NamedTuple

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.body import mechatronics  # noqa: E402
from machine.errors import MachineError  # noqa: E402
from tools.render import pinched  # noqa: E402

#: The play of a printed bore on a turned housing, across it, mm: as a bore sized by a test print comes.
PLAY_MM = 0.1
#: How many patches a bore is parted in, round it from its slit and along it.
TURNS, SLICES = 16, 3
#: How far from its bore's round a voxel's middle lies that is pressed there, voxels; how many patches are solved for at once.
SKIN_H, AT_ONCE = 0.9, 6
#: Where the search for a screw's pull begins, a share of what it needs by hand.
FROM = 0.3
#: The steps in which the pull is halved in on, and what its patches' own stiffness is laid up by lest one has none, a share.
HALVINGS, RIDGE = 24, 1e-9


class Clamp(NamedTuple):
    """A ring that holds a drive: its name in the build's grips, its ears, what the drive asks of it, N mm about the axis and N along it, where along its own x the housing stands in it, mm,
    and what of its print's loads comes in by friction there: {a load's number: (N mm about its x, N along it)} of a unit of each."""
    name: str
    ears: Any
    torque: float
    thrust: float
    along: tuple[float, float]
    rubs: dict[int, tuple[float, float]] = {}            # noqa: RUF012


@functools.lru_cache(maxsize=None)
def build(name=mechatronics.ROBOT):
    """{clamp: {'pull_n', 'arrives', 'push_n': [[a row of SLICES] of TURNS]}} of the build `name`, {} where none is reckoned."""
    if not os.path.exists(_path(name)):
        return {}
    with open(_path(name), 'rb') as f:
        return tomllib.load(f)


def _path(name):
    return os.path.join(mechatronics.HERE, 'body', 'grips', name + '.toml')


def asked(clamp):
    """What has to press on the clamp's drive in all, N, for friction to hold it."""
    return math.hypot(clamp.torque / clamp.ears.bore, clamp.thrust) / pinched.grip()


def ways():
    """(TURNS * SLICES, 2): the way each patch of a bore is pushed, from its axis, across its slit's bearing and along it: (out through the slit, across it)."""
    import numpy as np
    turn = 2.0 * math.pi * (np.arange(TURNS) + 0.5) / TURNS
    return np.repeat(np.stack([np.cos(turn), np.sin(turn)], axis=1), SLICES, axis=0)


def patches(clamp, spots, h):
    """[(TURNS * SLICES) masks of voxels]: those that stand at the bore, by their bearing from its slit and their place along it; `spots` (x, y, z) their middles, mm."""
    import numpy as np
    ears, (x0, x1) = clamp.ears, clamp.along
    off = np.stack(spots, axis=-1) - pinched.at(ears, 0.0, 0.0, 0.0)
    x, u, v = (off @ way for way in pinched.ways(ears))
    near = (np.abs(np.hypot(u, v) - ears.bore) < SKIN_H * h) & (x > x0) & (x < x1)
    turn = np.minimum((np.arctan2(v, u) % (2.0 * math.pi) / (2.0 * math.pi) * TURNS).astype(int), TURNS - 1)
    along = np.clip(((x - x0) / (x1 - x0) * SLICES).astype(int), 0, SLICES - 1)
    return [near & (turn == a) & (along == b) for a in range(TURNS) for b in range(SLICES)]


def _pushed(clamp, spots, h, turn, corner, push):
    """[(a patch, N, no moment, the axis beside it)]: the drive's `push`, N each, on its patches, as a case's loads."""
    import numpy as np
    (x0, x1), (_along, out, across) = clamp.along, pinched.ways(clamp.ears)
    middle = [turn @ pinched.at(clamp.ears, x0 + (b + 0.5) / SLICES * (x1 - x0), 0.0, 0.0) - corner for b in range(SLICES)]
    return [(patch, turn @ (n * (way[0] * out + way[1] * across)), np.zeros(3), middle[k % SLICES])
            for k, (patch, way, n) in enumerate(zip(patches(clamp, spots, h), ways(), push))]


def _rubbed(clamp, spots, h, turn, corner, push):
    """{a load: [(a patch, N, no moment, the axis beside it)]}: the torque and the thrust of each of the print's loads the clamp holds by friction, along its bore as it is pressed there."""
    import numpy as np
    (x0, x1), (along, out, across), of = clamp.along, pinched.ways(clamp.ears), push / push.sum()
    middle, stand, got = [turn @ pinched.at(clamp.ears, x0 + (b + 0.5) / SLICES * (x1 - x0), 0.0, 0.0) - corner for b in range(SLICES)], patches(clamp, spots, h), {}
    for load, (torque, thrust) in clamp.rubs.items():
        got[load] = [(patch, turn @ (share * (thrust * along + torque / clamp.ears.bore * np.cross(along, way[0] * out + way[1] * across))), np.zeros(3), middle[k % SLICES])
                     for k, (patch, way, share) in enumerate(zip(stand, ways(), of)) if share > 0.0]
    return got


def laid(c, clamps, spots, turn, corner):
    """The case `c` with each of `clamps` drawn on its drive as the build's grips have it: its `ties`, what is `pushed`, and what of its loads is `slid` in by friction. One not reckoned
    pulls as much as by hand and is pressed alike all round."""
    import numpy as np
    from machine.body import structural
    from tools.render import cut_cells
    ties, pushed, slid, brass = [], [], dict(c.get('slid', {})), np.zeros(c['room'].shape)
    for clamp in clamps:
        told = build().get(clamp.name)
        pull = told['pull_n'] if told else pinched.drawn(clamp.torque, clamp.thrust, clamp.along[1] - clamp.along[0], clamp.ears)['pull']
        push = np.array(told['push_n'], float).ravel() if told else np.full(TURNS * SLICES, 2.0 * math.pi * clamp.ears.screws * pull / (TURNS * SLICES))
        ties += pinched.tied(clamp.ears, pull, turn, corner, spots)
        brass += cut_cells.filling(pinched.let_in(clamp.ears), spots, turn, c['h'])
        pushed += _pushed(clamp, spots, c['h'], turn, corner, push)
        for load, parts in _rubbed(clamp, spots, c['h'], turn, corner, push).items():
            slid[load] = [*slid.get(load, []), *parts]
    stands, own = brass > 0.0, np.zeros(brass.shape)
    return dict(c, ties=ties, pushed=pushed, slid=slid, let_in=stands, bonded=stands | (c.get('bonded', own) > 0.0),
                inlaid=np.where(stands, 1e3 * structural.BRASS[0] * brass, c.get('inlaid', own)))


def _met(stiff, closing, pull, play):
    """The least push, N each, that keeps every patch out of the drive as its screws `pull`: `stiff` how the patches move out for a newton on each, `closing` for a newton of the pull."""
    import numpy as np
    from scipy.optimize import nnls
    low = np.linalg.cholesky(stiff + RIDGE * np.trace(stiff) / len(stiff) * np.eye(len(stiff)))
    held = 1e3 * np.linalg.norm(low) * ways().T                               # the drive lies where it will: nothing pushes it in all
    return nnls(np.vstack([low.T, held]), np.r_[-np.linalg.solve(low, 0.5 * play + closing * pull), 0.0, 0.0], maxiter=10000)[0]


def _loose(c, clamps, spots):
    """The case `c` with nothing holding a ring it draws together: where what holds the print bears on the ring itself - a collar's flange, screwed down once its drive is clamped -, it is
    held by its edge across from the slit alone."""
    import numpy as np
    off, h = np.stack(spots, axis=-1), c['h']
    for clamp in clamps:
        _along, out, across = pinched.ways(clamp.ears)
        u, v = ((off - pinched.at(clamp.ears, 0.0, 0.0, 0.0)) @ way for way in (out, across))
        if (c['held'] & (np.hypot(u, v) < clamp.ears.outside + h)).any():
            far = c['room'] & (np.abs(v) < clamp.ears.outside)
            return dict(c, held=far & (u < u[far].min() + 2.0 * h))
    return c


def reckoned(c, faces, clamps, spots):
    """{clamp: {'pull_n', 'arrives', 'push_n'}}: what each of the `clamps` of the case `c`, its print's `faces` m, has to be drawn with to hold its drive over the play of its bore."""
    import numpy as np
    from tools.render import case_read, cut_cells, topo
    turn, corner = c['stands']
    c = _loose(c, clamps, spots)
    got, out = case_read.opened(cut_cells.laid(laid(c, clamps, spots, turn, corner), faces)), {}
    lay = lambda parts: topo.laid_on([(patch & got.c['room'], *rest) for patch, *rest in parts], got.alone.basis.mesh, got.alone.basis, got.alone.cells)
    for clamp in clamps:
        ties = pinched.tied(clamp.ears, 1.0, turn, corner, spots)
        loads = [lay([one for tie in ties for one in tie.drawn()])] + [lay([part]) for part in _pushed(clamp, spots, c['h'], turn, corner, np.ones(TURNS * SLICES))]
        moves = np.concatenate([case_read.alone(got, loads[k:k + AT_ONCE]) for k in range(0, len(loads), AT_ONCE)])
        stiff = np.array(loads[1:]) @ moves.T
        closing, stiff = stiff[:, 0], 0.5 * (stiff[:, 1:] + stiff[:, 1:].T)
        need, by_hand, most = asked(clamp) / pinched.slid(), pinched.drawn(clamp.torque, clamp.thrust, 1.0, clamp.ears)['pull'], pinched.most(clamp.ears)
        low, high = FROM * by_hand, most
        if _met(stiff, closing, most, PLAY_MM).sum() < need:
            raise MachineError('refused: %s holds its drive by %.0f N of the %.0f it takes, its screws as hard as they may' % (clamp.name, _met(stiff, closing, most, PLAY_MM).sum(), need))
        for _step in range(HALVINGS):
            middle = 0.5 * (low + high)
            low, high = (low, middle) if _met(stiff, closing, middle, PLAY_MM).sum() >= need else (middle, high)
        push = _met(stiff, closing, high, PLAY_MM)
        out[clamp.name] = {'pull_n': high, 'arrives': float(push.sum()) / (2.0 * math.pi * clamp.ears.screws * high), 'push_n': push.reshape(TURNS, SLICES)}
    return out


def written(name, rows):
    """`rows` laid in the build `name`'s grips beside those that are there."""
    kept = {**build(name), **rows}
    lines = ["# How each printed clamp of this build presses on its drive (`tools/render/gripped.py NAME --write`): what each of its screws pulls, N, what share of a free ring's push arrives over a",
             "# play of %.1f mm, and the push on each patch of its bore, N: a row for each of its %d bearings from the slit round, along the axis from its low end." % (PLAY_MM, TURNS)]
    for key in sorted(kept):
        row = kept[key]
        lines += ['', "['%s']" % key, 'pull_n = %.0f' % row['pull_n'], 'arrives = %.2f' % row['arrives'], 'push_n = [']
        lines += ['  [%s],' % ', '.join('%.1f' % v for v in line) for line in row['push_n']] + [']']
    os.makedirs(os.path.dirname(_path(name)), exist_ok=True)
    with open(_path(name), 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines) + '\n')
    build.cache_clear()


def main(argv=None):
    from tools.render import clamps
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('names', nargs='+', help="the prints (`clamps.PRINTS`)")
    parser.add_argument('--write', action='store_true', help="keep them as the build's own")
    args = parser.parse_args(argv)
    for name in args.names:
        rows = clamps.reckoned(name)
        for key, row in rows.items():
            print('%s: %.0f N a screw, %.0f %% arrives' % (key, row['pull_n'], 100.0 * row['arrives']), flush=True)
        if args.write:
            written(mechatronics.ROBOT, rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
