"""The heliquad drawn in braille of the solids it is built of.

    lines = render(pose, rotors, 96, 40, lit=gpu.LitRaster())   # the GPU's lit raster
    lines = render(pose, rotors, 96, 40, see='sheer')           # ... its drives, its boards and its pack seen through the hull
"""
import functools
import math
from typing import Any

from machine.rig import ansi
from coaxial.graphics import craft_view, eyes_moved, heliquad_moved, shapes, told_rows
from coaxial.graphics.helicopter import force_arrows
from coaxial.graphics.lit import GLOW, paint
from coaxial.graphics.quadcopter import BLADES_RAD_S, Mesh, pose_meshes, render_craft, swept_rings
from machine.aircraft import gimbal, heliquad, heliquad_form, heliquad_small_rows

#: The camera: the eye's distance in reaches framed, and the reach the heliquad fills, m: its tips 1.05 m out.
SIGHT, REACH = craft_view.SIGHT, 1.22
#: The layer that is clear plastic, and the share of what lies behind it that it covers.
DOME = ('dome', 0.34)
#: The layer that is the whole craft in a few faces kept in the tree, still and whole: the front page's small picture, drawn before any page has made the solids.
SMALL = 'small'
#: What leaves a rotor to the air: its blades are shown, slower than the others'.
SLOWED = ('belt', 'drive')
#: The joints that are a blade's own, that go with it.
BLADED = ('blade', 'tip')
#: How those are seated in its nose.
SEAT = gimbal.seated('heliquad')
#: An arrow of a rotor's thrust, m a newton.
ARROW_M_PER_N = 0.004
#: The groups of its pieces (`heliquad_solid`) a layer of `quadcopter.LAYERS` draws; what of them the pack is and what stands in the drives'
#: train: the shell is what no skin hides, a quarter of its half a million faces; the frame's layer shows the two barrels that bear, their hull off them, one without the pack what is
#: in them, the bare one the train alone. A rotor's blades are in every layer.
GROUPS = {'shell': ('skin', 'frame', 'outside'), 'dome': ('glass',), 'frame': ('frame', 'inside', 'outside'), 'pack': ('inside', 'outside'), 'bare': ('inside', 'outside')}
PACK, TRAIN = 'pack', ('stator', 'base', 'belt', 'arm', 'spring', 'servo')


#: How large a cell a far craft's solids are laid by, a share of a dot, and those there are, m, none the solids as made; how far along an axis of it what faces that way faces, a share.
CELL_SHARE, CELLS_M, FACES = 0.33, (0.0, 0.002, 0.004, 0.008), 0.38
#: What a corner's facing counts as, along, against or neither of each axis: three digits of three.
FACED = (9, 3, 1)


def _coarser(piece, cell):
    """A told `piece` with what of its corners lies in one `cell`, m, and faces one way made one: no thin rod's two sides."""
    from coaxial.model.blocks import numpy as np
    name, group, ink, corners, normals, triangles = piece
    at = np.floor(corners / cell).astype(np.int64)
    at -= at.min(0)
    wide, deep = (at.max(0) + 1)[1:]
    faces = ((normals > FACES).astype(np.int64) - (normals < -FACES) + 1) @ np.array(FACED)
    _cells, one = np.unique(((at[:, 0] * wide + at[:, 1]) * deep + at[:, 2]) * (3 * FACED[0]) + faces, return_inverse=True)
    middle, mean = (np.stack([np.bincount(one, of[:, k]) for k in range(3)], 1) / np.bincount(one)[:, None] for of in (corners, normals))
    laid = one[triangles]
    return (name, group, ink, middle, mean / np.maximum(1e-9, np.linalg.norm(mean, axis=1))[:, None],
            np.unique(laid[(laid != np.roll(laid, 1, 1)).all(1)], axis=0))


class Told(Mesh):

    """Pieces of the told solids laid end to end, as `quadcopter.Mesh` lays its own, by a `cell`."""

    def __init__(self, pieces, cell=0.0):
        from coaxial.model.blocks import numpy as np
        pieces = [_coarser(p, cell) for p in pieces] if cell else pieces
        self.parts, self.spans, base = [p[0] for p in pieces], [], 0
        for _name, _group, _ink, corners, _normals, _triangles in pieces:
            self.spans.append((base, base + len(corners)))
            base += len(corners)
        self.corners = np.concatenate([p[3] for p in pieces]).astype(float)
        self.normals = np.concatenate([p[4] for p in pieces]).astype(float)
        self.index = np.concatenate([p[5] + low for p, (low, _high) in zip(pieces, self.spans)]).astype(np.uint32)
        self.materials = np.concatenate([np.full(len(p[3]), paint(p[2]) | GLOW * (p[0] == eyes_moved.LIT)) for p in pieces]).astype(np.uint32)
        self.uv = np.zeros((base, 2))
        self._faces = np.repeat(np.arange(len(pieces)), [len(p[5]) for p in pieces])

    @functools.cached_property
    def _dots(self):
        """The splat's dots and each part's among them, laid when first asked."""
        return shapes.sampled(self, self._faces)

    @property
    def dense(self):
        """The splat's dots."""
        return self._dots[0]

    @property
    def dense_spans(self):
        """Each part's among the splat's dots."""
        return self._dots[1]


def meshes_current():
    """Whether the solids it is drawn of are kept for the code as it stands."""
    from tools.render import heliquad_solid
    return not heliquad_solid.missing()


def warm_meshes(on_step=None):
    """The solids it is drawn of made and kept, `on_step` told (the share done, what) as each part comes."""
    import importlib.util
    from machine.errors import MachineError
    from tools.dev.suites_views import CAD
    from tools.render import heliquad_solid
    if importlib.util.find_spec(CAD) is None:
        raise MachineError('the heliquad is drawn of solids that %s makes, which this Python has not: none is made for an Intel Mac or an arm64 Windows, '
                           'elsewhere setup lays it. The quad of fixed propellers is drawn without: python terminal/views/show_quad.py' % CAD)
    heliquad_solid.built(step=on_step)


@functools.cache
def _solids():
    """The told solids of the craft, read off the disk once a process."""
    from tools.render import heliquad_solid
    return heliquad_solid.told()


def _layered(piece, see):
    """Whether a told `piece` is one of the layer `see`'s."""
    name, group, *_rest = piece
    return group in GROUPS[see] and (see != 'frame' or not name.startswith(PACK)) and (see != 'bare' or name.rstrip('0123456789').split(' ')[0] in TRAIN)


def _pieces(see):
    """The told pieces a layer `see` draws that stand still in the craft."""
    return [p for p in _solids() if not heliquad_moved.moves(p[0]) and _layered(p, see)]


@functools.cache
def heliquad_mesh(see='shell', cell=0.0):
    """The mesh of the frame, a layer `see` of it by a `cell`, m: all that no joint moves."""
    if see == SMALL:
        return Mesh([(name, told_rows.meshed(*part)) for name, *part in told_rows.parts(heliquad_small_rows)])
    return Told(_pieces(see), cell)


def _stood(piece, k, j):
    """A blade's piece as rotor `k`'s blade `j` has it at rest in the craft."""
    from coaxial.model.blocks import numpy as np
    from tools.render import heliquad_solid
    name, side, end, _ahead = heliquad_form.ROTORS[k]
    way = heliquad_form.way(side, end)
    turn = shapes.turn_about('x', heliquad_solid.lean(end)) @ shapes.turn_about('y', heliquad_solid.SET_DEG[name] + way * 360.0 / heliquad_form.BLADES * j)
    called, group, ink, corners, normals, triangles = piece
    over = np.array([1.0, 1.0, way])
    return called, group, ink, (corners * over) @ turn.T + heliquad.ROTOR_AT[k], (normals * over) @ turn.T, triangles if way > 0.0 else triangles[:, ::-1]


def _own(row, told):
    """The pieces of `told` on the joint `row`, at rest in the craft."""
    kind, k, *blade = row
    pieces = {piece[0]: piece for piece in told if piece[1] == 'rotor'} if blade else {}
    return [_stood(pieces[name], k, *blade) for name in heliquad_moved.PIECES[kind]] if blade else [piece for piece in told if heliquad_moved.moves(piece[0]) == row]


@functools.cache
def _jointed(row, names, cell):
    """The mesh of the pieces `names` on the joint `row` by a `cell`, m, at rest in the craft's axes; None of none."""
    pieces = [p for p in _own(row, _solids()) if p[0] in names]
    return Told(pieces, cell) if pieces else None


@functools.cache
def joints(see='shell', cell=0.0):
    """The mesh a layer `see` draws, by a `cell`, m, of each of the craft's joints (`heliquad_moved.rows`), None where it draws nothing on one: what the frame's giving alone moves as what
    stands, what turns and slides in its group's layers, a rotor's own in every one."""
    told, groups = _solids(), (*GROUPS[see], 'rotor')
    return [_jointed(row, tuple(p[0] for p in _own(row, told) if (_layered(p, see) if row[0] in heliquad_moved.GIVEN else p[1] in groups)), cell) for row in heliquad_moved.rows()]


@functools.cache
def eyes():
    """The meshes of the eyes' joints (`eyes_moved.LOOKS`)."""
    return [Told(_own((kind, 0), _solids())) for kind in eyes_moved.LOOKS]


def _gone(pose):
    """What each rotor has lost (`heliquad.heads.LOST`), or None."""
    whole: Any = (None,) * heliquad.ROTORS
    return pose.get('gone') or whole


def _seen(row, see, rotors, gone):
    """Whether the joint `row` is drawn in the layer `see`."""
    kind, k = row[:2]
    if kind not in BLADED:
        return True
    slow = see == 'bare' or kind == 'tip' or gone[k] in SLOWED or abs(rotors[k][1]) < BLADES_RAD_S
    return slow and gone[k] != 'blades'


def _cell_m(width, height, reach, lens):
    """How large a cell a drawing of `width` x `height` cells that shows `reach` m is laid by: the largest under its share of a dot."""
    from coaxial.graphics import engine
    cam = engine.fine(engine.camera(width, height, reach, distance=SIGHT * reach, zoom=lens))
    return max(cell for cell in CELLS_M if cell <= CELL_SHARE * cam['distance'] / cam['scale'])


def _posed(pose, rotors, dense, see='shell', *, cell=0.0):
    """(positions, normals, uv, materials, index) in the world, the solids laid by a `cell`, m."""
    if see in (DOME[0], SMALL):
        return pose_meshes(pose, rotors, dense, heliquad_mesh(see), [])
    placed = heliquad_moved.placed([r[0] for r in rotors], pose.get('pitch') or (0.0,) * heliquad.ROTORS, pose.get('flex'))
    drawn = [(row, part, at) for row, part, *at in zip(heliquad_moved.rows(), joints(see, cell), *placed) if part is not None]
    for (kind, k, *_blade), part, _at in drawn:
        if kind == 'motor' and rotors[k][2] is not None:                    # a can turns: its heat is painted on it here
            part.materials[slice(*part.span('can%d' % k))] = paint(ansi.thermal_rgb(rotors[k][2]))
    shown = [(part, *at) for row, part, at in drawn if _seen(row, see, rotors, _gone(pose))]
    looks = zip(eyes(), *eyes_moved.looked(pose['turn'], pose.get('aim') or gimbal.REST, SEAT.mount))
    return pose_meshes(pose, rotors, dense, heliquad_mesh(see, cell), [*shown, *looks])


@functools.cache
def _rings():
    """(each rotor's rim round its hub (a rotor each, n, 3), those hubs), leant on their booms."""
    from coaxial.model.blocks import numpy as np
    from tools.render import heliquad_solid
    k = np.arange(craft_view.RING_N) * (2.0 * math.pi / craft_view.RING_N)
    ring = np.stack([np.cos(k), np.zeros_like(k), np.sin(k)], 1) * heliquad.ROTOR_R
    return np.stack([ring @ shapes.turn_about('x', heliquad_solid.lean(end)).T for _name, _side, end, _ahead in heliquad_form.ROTORS]), np.array(heliquad.ROTOR_AT, float)


def ahead():
    """The C its joints are moved by, built with its flight's (`tools.sim.warmed`)."""
    heliquad_moved.ahead(*_rings())


def _discs(pose, rotors, m, cam, centre):
    """[(dots, ink)]: each fast rotor's swept disc, leant on its boom and with that as it gives, its rim dotted."""
    swept = zip(zip(*heliquad_moved.rimmed(*_rings(), pose.get('flex'))), rotors, _gone(pose))
    return swept_rings(pose, [(ring, rotor) for ring, rotor, gone in swept if gone not in (*SLOWED, 'blades')], m, cam, centre)


def _arrows(pose, thrusts, m, cam, centre):
    """[(dots, ink)]: each rotor's thrust, `thrusts` N, up the frame's axis from its hub, against it."""
    return force_arrows(pose, thrusts, [(spot, 1, 0, ARROW_M_PER_N) for spot in heliquad.ROTOR_AT], m, cam, centre)


def render(pose, rotors, width, height, yaw=30.0, pitch=18.0, reach=REACH, *, centre=None,
           colour=True, lit=None, world=True, gate=None, thrusts=None, line_=False, inset=None,
           see='shell', lens=1.0, field=None, wind=None, clock=0.0):
    """The heliquad at `pose` on its `rotors`, `width` x `height` cells: lines."""
    return render_craft(pose, rotors, width, height, yaw, pitch, reach, sight=SIGHT, base_reach=REACH, centre=centre,
                        colour=colour, lit=lit, world=world, gate=gate, thrusts=thrusts, line_=line_, inset=inset,
                        see=see, lens=lens, posed_fn=functools.partial(_posed, cell=_cell_m(width, height, reach, lens)), discs_fn=_discs, arrows_fn=_arrows, course_mod=field, wind=wind, clock=clock, clear=DOME, seat=SEAT)


def warm(lit=None):
    """The heliquad's solids, blades, grounds and raster warmed (`Ahead.serve`)."""
    from coaxial.graphics.gpu_motion import warm_craft
    warm_craft(render, heliquad.ROTORS, lit, ways=True)
    for cell in CELLS_M:
        joints('shell', cell)
        heliquad_mesh('shell', cell)
