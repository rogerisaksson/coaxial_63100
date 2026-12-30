"""The 700 class helicopter drawn: a machine of our own, its CAD solids' faces.

A canopy over a skeleton of a frame on its skids, the 63100 board hung in the arch between their legs, motor and head on one axis; what stands behind the
panes is seen through them.

    lines = render(pose, rotors, 96, 40, lit=gpu.LitRaster())   # the GPU's lit raster
    lines = render(pose, rotors, 96, 40)                        # the helicopter's dots splatted here

`pose` is `machine.aircraft.heli700.Sky.state()`'s, its 'turn', 'at' and 'controls'; `rotors` its one
drive's (angle rad, speed rad/s, can C, board C[, sink C]), its can, board and heatsink painted
their heat (`ansi.thermal_rgb`). What the controls move is drawn as they have it (`heli_form.linked`): the
servos' horns, the swashplate, the links and the grips, the tail's crank and collar, and the ball in its nose on its three motors as the
pose's 'aim' has them look (`eyes_moved`). A rotor slower than
BLADES_RAD_S shows its blades; faster, the disc they sweep, its rim dotted where the frame does not cover
it, and its head as a stroboscope would light it, turning slowly. The collective's arrow points up the mast
on positive pitch and down it when inverted on negative pitch.
"""
import base64
import functools
import math
import zlib

from coaxial.graphics import craft_view, eyes_moved
from coaxial.graphics.helicopter import force_arrows
from coaxial.graphics.lit import GLOW, paint
from coaxial.graphics.quadcopter import ARROW_M_PER_N, BLADES_RAD_S, CELLS, Mesh, pose_meshes, render_craft, swept_rings
from machine import blas
from machine.aircraft import gimbal, heli700 as heli_phys
from machine.aircraft.heli_form import form, linkage, linked, solid_rows

#: The camera: the eye's distance in reaches framed, and the reach the helicopter fills, m - the main rotor's tips 0.78 m out, the
#: tail rotor 0.98 behind.
SIGHT, REACH = craft_view.SIGHT, 1.05

#: What the sky flies and stands on, m: the main rotor's disc on the mast and its radius, the tail rotor's radius, the ground under the feet; the
#: form stands on that ground, its mast where the craft balances.
DISC_M, ROTOR_R, TAIL_R = heli_phys.DISC_M, heli_phys.ROTOR_R, heli_phys.TAIL_R
GROUND = heli_phys.SKID_M + heli_phys.FOOT_M
#: The layer that is seen through, the panes, and the share of what lies behind one that it covers; the piece of the eyes that shines by itself and the one
#: that is a pane; how those are seated.
GLASS, LIT, VISOR, SEAT = ('glass', 0.22), 'eye lit', 'visor', gimbal.seated('heli700')
#: What is drawn of a layer, by how a part's name begins: the airframe is all but the canopy; bare, what turns on the mast's axis, and the tail's.
CANOPY, BARE = ('canopy', 'glass'), ('servo', 'tail servo', 'tail shaft', 'tail pulley', 'can0', 'board', 'sink0', 'gear', 'pulley')
#: What moves with another part, drawn as one with it; how fast a head past BLADES_RAD_S is seen to turn, Hz; the controls let go.
WITH = {'spindle': 'hub', 'hub bolt': 'hub', 'mast': 'hub', 'swash bearing': 'swashplate', 'arm R': 'grip R', 'arm L': 'grip L', 'blade bolt R': 'grip R', 'blade bolt L': 'grip L',
        'hub sleeves': 'hub', 'grip bearings R': 'grip R', 'grip bearings L': 'grip L'}
STROBE_HZ, LEVEL = 0.25, (0.0, 0.0, 0.0, 0.0)
#: The parts that move.
MOVES = tuple(linked.moved(LEVEL))
#: A corner of the table, m a step.
STEP_M = 1e-3 / solid_rows.UNITS

#: The meshes, each built once, by part and layer.
MESHES: dict = {}


def _placed(corners):
    """The form's `corners` (n, 3) m, y up from the ground, in the helicopter's axes, y up from where it balances."""
    from coaxial.model.blocks import numpy as np
    return corners - np.array((0.0, GROUND, 0.0))


#: The tail rotor's and the main hub's places, m.
TAIL_AT, HUB_AT = (form.TAIL.x, form.TAIL.y - GROUND, form.TAIL.z), (0.0, form.DISC - GROUND, 0.0)


@functools.cache
def _solids():
    """[(a part's name, its ink, its corners (n, 3) m in the form's axes, its faces)], off their table."""
    from coaxial.model.blocks import numpy as np

    def told(rows, kind):
        return np.frombuffer(zlib.decompress(base64.b85decode(''.join(rows))), kind)
    corners, faces = told(solid_rows.CORNERS, '<i2').reshape(-1, 3) * STEP_M, told(solid_rows.FACES, '<u2').reshape(-1, 3)
    out, at, of = [], 0, 0
    for name, ink, n, m in solid_rows.PARTS:
        out.append((name, ink, corners[at:at + n], faces[of:of + m].astype(np.int64)))
        at, of = at + n, of + m
    return out


def _mesh(ink, corners, faces, glow=0):
    from coaxial.model.blocks import numpy as np
    return corners, faces, np.zeros((len(corners), 2)), np.full(len(corners), paint(ink) | glow)


def heli_parts(see='shell'):
    """[(name, mesh)]: what of the helicopter stands still, in its own axes, x across, y up, z ahead; `see` a layer: all but its panes, the panes
    alone, the airframe without its canopy, the pack's cells lit in it, bare what turns on the mast's axis, and the tail's."""
    keep = {'shell': lambda name: not name.startswith(GLASS[0]), GLASS[0]: lambda name: name.startswith(GLASS[0]),
            'bare': lambda name: name.startswith(BARE)}.get(see, lambda name: not name.startswith(CANOPY))
    return [(name, _mesh(CELLS if see == 'pack' and name.startswith('pack') else ink, _placed(corners), faces))
            for name, ink, corners, faces in _solids() if name not in MOVES and name not in eyes_moved.LOOKING and keep(name)]


def moving_parts(lead):
    """[(name, mesh)] of the part `lead` and those that move with it, in the form's axes."""
    return [(name, _mesh(ink, corners, faces)) for name, ink, corners, faces in _solids() if WITH.get(name, name) == lead]


def heli_mesh(which, see='shell'):
    """The cached `Mesh` for the `'frame'` as the layer `see` has it, or for a part that moves (MOVES)."""
    got = MESHES[(which, see)] = _built(which, see)
    return got


@functools.cache
def _built(which, see):
    """`heli_mesh`, laid once."""
    return Mesh(heli_parts(see) if which == 'frame' else moving_parts(which))


@functools.cache
def _mounted():
    """How the eyes' mount is turned in the frame: its front up (`form.BALL.up`)."""
    from coaxial.model.blocks import numpy as np
    c, s = math.cos(form.BALL.up), math.sin(form.BALL.up)
    return np.array(((1.0, 0.0, 0.0), (0.0, c, s), (0.0, -s, c)))


@functools.cache
def looking():
    """{a joint of the eyes', or their visor: its `Mesh`}, in the mount's own axes about the ball's middle, once."""
    from coaxial.model.blocks import numpy as np
    middle, up, held = np.array((0.0, form.BALL.y, form.BALL.z)), _mounted(), {}
    for name, ink, corners, faces in _solids():
        joint = VISOR if name == VISOR else eyes_moved.LOOKING.get(name)
        if joint:
            held.setdefault(joint, []).append((name, _mesh(ink, (corners - middle) @ up, faces, GLOW * (name == LIT))))
    return {joint: Mesh(parts) for joint, parts in held.items()}


def _looked(pose):
    """{a joint of the eyes': how it is turned and where its middle is in the frame} for the sight the pose holds: the ball turns back what the frame turns."""
    up = _mounted()
    turns, _spots = eyes_moved.looked(blas.mm(pose['turn'], up), pose.get('aim') or gimbal.REST, (0.0, 0.0, 0.0))
    return {joint: (blas.mm(up, turn), (0.0, form.BALL.y - GROUND, form.BALL.z)) for joint, turn in zip(eyes_moved.LOOKS, turns)}


def _spun(rotors, clock):
    """((how far, rad, how fast, rad/s) of the head, of the tail rotor) as their drive, the first of `rotors`, turns them: past what shows its blades as a
    stroboscope would light them at `clock`, s."""
    angle, w, *_heat = rotors[0]
    w_head = w / heli_phys.MAIN_GEAR
    head = math.tau * STROBE_HZ * clock if abs(w_head) >= BLADES_RAD_S else angle / heli_phys.MAIN_GEAR
    return (head, w_head), (head * form.TAIL_BELT, w_head * form.TAIL_BELT)


def _posed(pose, rotors, dense, see='shell', clock=0.0):
    """(positions, normals, uv, materials, index) in the world: the helicopter frame at `pose`, each part its controls move where they have
    it, the eyes where they look, and a slow rotor's blades."""
    eyes = _looked(pose)
    if see == GLASS[0]:
        return pose_meshes(pose, rotors, dense, heli_mesh('frame', see), [(looking()[VISOR], *eyes[eyes_moved.LOOKS[-1]])])
    (head, w_head), (tail, w_tail) = _spun(rotors, clock)
    hidden = [name for name in linkage.BLADES if abs(w_tail if name.startswith('tail') else w_head) >= BLADES_RAD_S and see != 'bare']
    moving = [(heli_mesh(name), turn, (x, y - GROUND, z))
              for name, (turn, (x, y, z)) in linked.moved(pose.get('controls') or LEVEL, head, tail).items() if name not in hidden and name not in WITH]
    return pose_meshes(pose, rotors, dense, heli_mesh('frame', see), moving + [(looking()[joint], *at) for joint, at in eyes.items()])


@functools.cache
def _swept():
    """((ring, its middle) the head's tips sweep, the tail rotor's), m, laid once."""
    from coaxial.model.blocks import numpy as np
    k = np.arange(craft_view.RING_N) * (2.0 * math.pi / craft_view.RING_N)
    return ((np.stack([np.cos(k), np.zeros_like(k), np.sin(k)], 1) * ROTOR_R, HUB_AT),
            (np.stack([np.zeros_like(k), np.cos(k), np.sin(k)], 1) * TAIL_R, TAIL_AT))


def _discs(pose, rotors, m, cam, centre):
    """[(dots, ink)]: when turning faster than BLADES_RAD_S, the ring the main rotor's tips sweep and the tail rotor's upright one, their rims dotted."""
    return swept_rings(pose, zip(_swept(), _spun(rotors, 0.0)), m, cam, centre)


#: The collective's arrow from the mast's hub along it, m a newton, the tail's from its hub across.
LIFT_M_PER_N = 0.01
ARROWS = ((HUB_AT, 1, 0, LIFT_M_PER_N), (TAIL_AT, 0, 2, ARROW_M_PER_N))


def render(pose, rotors, width, height, yaw=30.0, pitch=18.0, reach=REACH, *, centre=None,
           colour=True, lit=None, world=True, gate=None, thrusts=None, line_=False, inset=None,
           see='shell', lens=1.0, field=None, wind=None, clock=0.0):
    """The 3D helicopter at `pose` on its `rotors`, `width` x `height` cells, `reach` m framed
    about `centre` from SIGHT reaches off through a `lens` that much nearer: lines."""
    return render_craft(pose, rotors, width, height, yaw, pitch, reach, sight=SIGHT, base_reach=REACH, centre=centre,
                        colour=colour, lit=lit, world=world, gate=gate, thrusts=thrusts, line_=line_, inset=inset,
                        see=see, lens=lens, posed_fn=lambda p, r, dense, layer: _posed(p, r, dense, layer, clock), discs_fn=_discs,
                        arrows_fn=lambda p, t, m, c, ctr: force_arrows(p, t, ARROWS, m, c, ctr),
                        course_mod=field, wind=wind, clock=clock, clear=GLASS, mount=SEAT.mount)


def warm(lit=None):
    """Warm helicopter frame, stopped blades, course track/gates, and GPU/cffi pipelines inside `Ahead.serve`."""
    from coaxial.graphics.gpu_motion import warm_craft
    ways = next((getattr(r[1], 'ways', None) for r in heli_phys.COURSE_CARD if 'lapped' in str(r[4]).split()), True)
    warm_craft(render, len(heli_phys.DRIVES), lit, ways=ways or True)
