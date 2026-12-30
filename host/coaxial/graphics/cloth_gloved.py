"""The robot's hands that grip as they are drawn: in work gloves, hung as its tee and jeans are.

    parts = cloth_gloved.parts()                          # the two gloves as the body's parts, none on a build without such hands
    parts = cloth_gloved.bare()                           # the two hands under them, a bone a shell
    corners = cloth_gloved.moved_to(turns, swung)         # where the left glove's corners come to hang on a hand posed so (`cloth_hand.placed`)

A glove is hung once, on a hand at rest: the robot's law holds its fingers still, and what the hand closes on is its world's
(`machine/world/hands.py`). The glove is hung on the hand it is knitted to (`cloth_glove.RELAXED`), and that hand is then moved to the pose asked for, slowly,
as the robot's limbs are out of sight (`cloth_worn`); the right one is the left one's mirror. A cuff bends with the forearm (`plated.BLENDS`).
"""
import functools

from coaxial.graphics import cloth_drawn, cloth_glove, cloth_hand, cloth_world
from coaxial.graphics.cloth_cut import numpy
from coaxial.graphics.livery import TUBE
from machine.body import hand_form as form, mechatronics
from machine.errors import MachineError

#: Whether the build has hands that grip; the segment each glove rides, by its side.
WORN, RIDES = bool(mechatronics.robot().get('hand')), (('left', 1.0), ('right', -1.0))
#: What of the body's parts a glove covers whole: the bare hands (`bare`).
COVERED = tuple('hand_' + name for name, _side in RIDES)
#: A hand at rest: how far its fingers' bones and its thumb's stand folded, deg; its thumb is swung back as far as it goes.
REST = {**dict.fromkeys(form.FINGERS, (22.0, 28.0, 14.0)), 'thumb': (12.0, 18.0)}
#: How long the glove is left to hang as it is cut, how long it is moved to a pose, and left again, s.
HUNG_S, MOVED_S, STILL_S = 0.8, 1.0, 0.6


@functools.lru_cache(maxsize=1)
def cut():
    """The left glove as it is cut (`cloth_cut.Cut`)."""
    return cloth_glove.knitted()


def _part_way(turns, swung, share):
    """`cloth_hand.placed` a `share` of the way from the hand the glove is cut to, to one posed so."""
    none = (0.0, 0.0, 0.0)
    first = {digit: cloth_glove.RELAXED.get(digit, none) for digit in form.DIGITS}
    mixed = {digit: tuple((1.0 - share) * a + share * b for a, b in zip(own, turns.get(digit, none))) for digit, own in first.items()}
    return cloth_hand.placed(mixed, (1.0 - share) * cloth_glove.SWUNG + share * swung)


def fitted():
    """The left glove in its world (`cloth_world.Garment`), hung on the hand it is cut to."""
    own = cloth_world.Garment(cut(), cloth_hand.shells(), cloth_hand.placed(cloth_glove.RELAXED, cloth_glove.SWUNG))
    at = own.frames(_part_way({}, 0.0, 0.0))
    own.stepped(at, at, HUNG_S, cloth_world.steps(HUNG_S, 'glove'))
    return own


def moved_to(turns, swung=form.SWINGS_DEG):
    """Where the left glove's corners come to hang on a hand whose digits stand folded by `turns` {digit: deg a bone}, its thumb swung back `swung` deg."""
    own, count, step = fitted(), cloth_world.steps(MOVED_S, 'glove'), cloth_world.step('glove')
    was = own.frames(_part_way(turns, swung, 0.0))
    for k in range(count):
        share = (k + 1.0) / count
        now = own.frames(_part_way(turns, swung, share * share * (3.0 - 2.0 * share)))
        own.stepped(was, now, step, 1)
        was = now
    own.stepped(was, was, STILL_S, cloth_world.steps(STILL_S, 'glove'))
    if not own.whole():
        raise MachineError('the glove tore as it was hung')
    return own.corners()


def meshed(turns, swung=form.SWINGS_DEG):
    """The left glove as it is drawn on a hand posed so: (corners (n, 3), triangles that turn out of it, uv, inks), m, the hand's own axes."""
    np, made = numpy(), cloth_drawn.Drawn(cut())
    places, facings = made.laid(made.skins.laid(moved_to(turns, swung)))
    triangles = made.triangles.copy()
    a, b, c = (places[triangles[:, k]] for k in range(3))
    turned = np.einsum('nk,nk->n', np.cross(b - a, c - a), facings[triangles].sum(axis=1)) < 0.0
    triangles[turned] = triangles[turned][:, ::-1]
    return places, triangles, np.stack([np.zeros(len(places)), made.tones], 1), made.inks


def _mirrored(mesh, side):
    """A `mesh` of the left hand's, or for the `side` -1 the right one's."""
    corners, triangles, uv, inks = mesh
    return mesh if side > 0.0 else (corners * (-1.0, 1.0, 1.0), triangles[:, ::-1], uv, inks)


@functools.lru_cache(maxsize=1)
def parts():
    """The two gloves on hands at rest as the body's parts: [(name, parent, joints, offset, rest, mesh)]."""
    if not WORN:
        return []
    mesh = meshed(REST)
    return [('like_%s_hand' % name, name + '_hand', (), (0.0, 0.0, 0.0), 0.0, _mirrored(mesh, side)) for name, side in RIDES]


@functools.lru_cache(maxsize=1)
def bare():
    """The two hands at rest as the body's parts, each bone the shell its glove meets."""
    from scipy.spatial import ConvexHull
    np, placed, corners, triangles = numpy(), cloth_hand.placed(REST), [], []
    for seg, (shell,) in cloth_hand.shells().items():
        if seg != cloth_hand.WRIST:
            hull, (turn, spot) = ConvexHull(shell), placed[seg]
            faces = hull.simplices.copy()
            a, b, c = (shell[faces[:, k]] for k in range(3))
            turned = np.einsum('nk,nk->n', np.cross(b - a, c - a), hull.equations[:, :3]) < 0.0
            faces[turned] = faces[turned][:, ::-1]
            triangles.append(faces + sum(len(each) for each in corners))
            corners.append(shell @ turn.T + spot)
    places = np.vstack(corners)
    mesh = places, np.vstack(triangles), np.zeros((len(places), 2)), np.full(len(places), TUBE, np.uint32)
    return [(called, name + '_hand', (), (0.0, 0.0, 0.0), 0.0, _mirrored(mesh, side)) for called, (name, side) in zip(COVERED, RIDES)]
