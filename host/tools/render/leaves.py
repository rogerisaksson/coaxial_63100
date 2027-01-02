"""The ankle's two rods as built: a printed cartridge of leaves, a fork above it and a rod end below.

    pin, bend, ball, turn = leaves.ends('ankle', 30.0, 5.0)   # m in the knee's frame, rad: the ankle at 30 and 5 deg
    leaf, low, up = leaves.laid('ankle', 30.0, 5.0)           # [(tri, colour)] each, there
    leaves.held()                                             # {check: what it may bear over what it bears}

A rod's ball rides the heel's shaft as the foot carries it (`linkage.ball`); its lever turns to keep the rod's
length (`ends`). Both rods are alike (`[leaf]`): a cartridge printed flat in one piece - two blocks, between them
thin leaves side by side, half bowed one way about the rod's line and half the other, every root round - and a
spine up its middle. Pulled, the leaves straighten until they lie on the spine's flanks, shaped as the leaves
themselves at their allowable stress; pushed, they bow until the spine's end meets the upper block on its pad
(`stops`): the leaves never bend past what the print bears, whatever the rod is asked. Under the lower block a stem of
the same print round the thread of a steel rod end, bought: its lined ball rides the shaft, the foot's roll its tilt, 22
degrees with the rod's own lean - a printed eye round a plain spherical bearing gave 15. Over the cartridge the head, a print of its own: a neck down the drive's outer side, bowed back round the lever's ring (`necked`), and a
fork round the lever's lug. `reach` tells what the rods ask of the fork over the ankle and the tube's feet.
"""
import functools
import math
from typing import Any

from tools.render import elbow_mount as em
from tools.render import foot
from tools.render import knee_mount as km, primitives

#: A rod end's ball (`materials.toml`: `plain`), an eye's boss, the shaft's and pins' radii, m.
EYE_M, EYE_X, BALL_M, SHAFT_M = 0.012, 0.006, 0.007, 0.004
#: Up from the ball to the lower block, a block's length, where the stem begins, its half width, m.
LOW_M, BLOCK_M, STEM_FROM_M, STEM_M = 0.032, 0.010, 0.022, 0.008
#: How far up from its ball the rod end's thread goes, m: 5 mm of it is sawn off.
SHANK_M = 0.037
#: The cartridge, as deep either side of the rod's line: its innermost leaves' roots off that line, the air between
#: two leaves side by side, a root's round, the pad's thickness on the spine, m.
ROOT_M, AIR_M, ROUND_M, PAD_M = 0.005, 0.0017, 0.003, 0.001
#: The head: its outward cheek, a gap off the pin, its play, round, bushes' and neck's width, m.
CHEEK_M, GAP_X, PLAY_M, FORK_R, BUSH_R, NECK_W = 0.0078, 0.004, 0.0005, 0.011, 0.005, 0.0223
#: The inks: the pins' and the balls' steel, the pads' soft polymer.
STEEL, PAD = (200, 204, 212), foot.TPU
KINDS = ('ankle', 'ankle_roll')
#: The spine's two rails' and its ribs' thickness, its windows' corners' round, m; the least window, mm2.
RAIL_M, RIB_M, PANE_M, LEAST_MM2 = 0.0024, 0.0024, 0.0012, 12.0
#: How often `stops` takes a leaf's own push again: a fixed point, settled long before.
ROUNDS = 20
#: A block's width past its outermost leaf, m; the pin's end past the fork's cheek, m.
PAST_M, PIN_PAST_M = 0.0, 0.0015
#: The pin's head's radius as a share of its own.
PIN_HEAD = 1.6


def sphere(c, r, colour, k=10):
    """A ball `r` round about `c`: a CAD sphere (`primitives.ball`)."""
    solid = primitives.ball(c, r)
    return [(t, colour) for t in solid]


def hull(points):
    """The convex hull of 2-d points, its outline in order round."""
    import numpy as np
    from scipy.spatial import ConvexHull
    pts = np.asarray(points, float)
    return pts[ConvexHull(pts).vertices]


def ring(c, r, k=24):
    return [(c[0] + r * math.cos(t), c[1] + r * math.sin(t)) for t in [2.0 * math.pi * i / k for i in range(k)]]


@functools.lru_cache(maxsize=None)
def sizes() -> dict[str, Any]:
    """{'n', 'w', 't', 'a', 'l', 'e', 'allow'}: the cartridge as `[leaf]` states it - how many leaves, each one's
    width and thickness, their bow and their length, m - and its print's modulus and allowable stress, Pa."""
    from machine.body import mechatronics, structural
    leaf = mechatronics.robot()['leaf']
    solid = structural.SOLIDS[leaf['material']]
    return {'n': int(leaf['leaves']), 'w': float(leaf['width_m']), 't': float(leaf['thick_m']),
            'a': float(leaf['arch_m']), 'l': float(leaf['length_m']), 'e': 1e9 * float(solid[0]),
            'allow': 1e6 * float(solid[2])}


@functools.lru_cache(maxsize=None)
def worst():
    """The most a rod is asked, N: half the pitch drives' torque at the margin (`sized.torque`) on the rod's least
    arm - its lever at the travel's end - with the roll's on the balls' half spacing, both at once."""
    from machine.body import drives, linkage
    from tools.render import sized
    arm = linkage.RODS['ankle'][0][2] * math.cos(math.radians(max(abs(t) for t in drives.TRAVEL['ankle'])))
    return 1e-3 * sized.torque('ankle') / (2.0 * arm) + 1e-3 * sized.torque('ankle_roll') / (
        2.0 * abs(linkage.ROD_AT['ankle'][2]))


@functools.lru_cache(maxsize=None)
def stops():
    """{'pull', 'push': (the leaves' bow there m, the rod's stroke m, its force N)}: where the leaves lie on the
    spine, pulled - their bending with the most a rod is asked (`worst`) across them at the print's allowable -,
    and where the spine's end meets the upper block, pushed - their bending with their own push there at it. A leaf
    held at both roots, a bump between: its bending E t pi^2 (a - a0) / l^2, the rod's force 4 n pi^2 E I / l^2
    ln(a0 / a), its stroke pi^2 (a0^2 - a^2) / 4 l."""
    s = sizes()
    n, w, t, a0, l, e, allow = (s[k] for k in ('n', 'w', 't', 'a', 'l', 'e', 'allow'))
    bend, force = e * t * math.pi ** 2 / l ** 2, 4.0 * n * math.pi ** 2 * e * w * t ** 3 / 12.0 / l ** 2
    pull = a0 - (allow - worst() / (n * w * t)) / bend
    push = a0
    for _round in range(ROUNDS):                             # its own push across the leaves: a fixed point
        push = a0 + (allow - force * math.log(push / a0) / (n * w * t)) / bend
    return {'pull': (pull, math.pi ** 2 * (a0 ** 2 - pull ** 2) / (4.0 * l), force * math.log(a0 / pull)),
            'push': (push, math.pi ** 2 * (push ** 2 - a0 ** 2) / (4.0 * l), force * math.log(push / a0))}


def heeled():
    """((radius, how far off a rod's pull) m): the heel's pin where the foot's cone lets go of it."""
    from tools.render import ankle_crossed
    return (SHAFT_M, 1e-3 * (ankle_crossed.ball()[1] - ankle_crossed.CONE_MM)),


def inward(inner, outer):
    """The thickness of a head's fork's cheek toward the leg's middle, m."""
    return NECK_W - CHEEK_M - 2.0 * PLAY_M - abs(outer - inner)


def held():
    """{check: what a part may bear over what it bears}, the most a rod is asked on each (`worst`)."""
    from machine.body import mechatronics, structural
    s, load, plain = sizes(), worst(), mechatronics.materials()['plain']
    _through, sunk, long_ = mechatronics.materials()['fasteners']['M8']
    from tools.render import hip_laid as hl
    steel, post = 1e6 * structural.STEEL[2], 2.0 * (ROOT_M - 0.5 * s['t'] - PAD_M)
    tall = s['l'] - stops()['push'][1]
    spine = 2.0 * (ROOT_M + stops()['pull'][0] - 0.5 * s['t'] - PAD_M)        # across, where it is widest
    from tools.render import ankle_levered as al, necked
    mean = 0.5 * (post + spine)
    return {'spine root': s['allow'] * min(post, 2.0 * RAIL_M) * s['w'] / load,      # solid at its foot, two rails from there
            # known(Euler's post, one end held and one pinned: 2.05 pi^2 E I / l^2)
            'spine post': 2.05 * math.pi ** 2 * s['e'] * s['w'] * (mean ** 3 - (mean - 2.0 * RAIL_M) ** 3) / 12.0 / tall ** 2 / load,
            **necked.held(),
            'pin': steel / math.sqrt(3.0) * 2.0 * math.pi * SHAFT_M ** 2 / load,
            'cheeks': s['allow'] * 2.0 * 2.0 * BUSH_R * min(CHEEK_M, inward(*al.lever(KINDS[0])[1])) / load,
            # known(the two bushings' lengths but for their flanges, the pin across them)
            'eye bushing': plain['lined'][1] * plain['eye'][1] * 2.0 * (plain['eye'][3] - plain['eye'][5]) / load,
            'rod end': plain['rod_end'][8] / load,
            # known(a round bar bent, 32 M / pi d^3): the heel's shaft at the ball's side and at the horn
            'heel shaft': 1e6 * hl.YIELD_MPA * math.pi / 32.0 / load * min((2.0 * r) ** 3 / off for r, off in heeled()),
            # known(what is left of a square round a round hole; a cylinder's shear at a yield's root of three)
            'stem': 1e-6 * s['allow'] * (1e6 * 2.0 * STEM_M * s['w'] - 0.25 * math.pi * sunk ** 2) / load,
            'insert': 1e-6 * s['allow'] / math.sqrt(3.0) * math.pi * sunk * long_ / load}


def ends(kind, pitch=0.0, roll=0.0):
    """(pin, bend, ball, turn) of a rod, m in the knee's frame and rad, the ankle at `pitch` and `roll`, deg: its
    ball as the foot carries it (`linkage.ball`), its lever's pin where the lever, turned `turn` from its rest, keeps
    the length the rod is drawn with at rest (`skeleton.rod`), its bend where its ends then put it."""
    from machine.body import linkage, skeleton
    seg, hub, pin, _bend, ball = skeleton.rod('left_', kind)
    r, t0 = linkage.RODS[kind][0][2:4]
    t = linkage.root(kind, math.dist(pin, ball), math.radians(pitch), math.radians(roll), linkage.laid(kind)[1])
    at = (pin[0], hub[1] - r * math.cos(t), hub[2] + r * math.sin(t))
    to = tuple(o + v for o, v in zip(seg[3], linkage.ball(kind, math.radians(pitch), math.radians(roll))))
    return at, linkage.bent(kind, at, to, (1.0, 0.0, 0.0), 1.0), to, math.remainder(t - t0, math.tau)


def frame(kind, pitch=0.0, roll=0.0):
    """(its ball, its three ways - back from its line, up it, out across it toward the leg's outer side -, its
    length) of a rod, the knee's frame, the ankle at `pitch` and `roll`, deg: what its prints are laid in."""
    import numpy as np
    pin, _bend, ball, _turn = ends(kind, pitch, roll)
    out, at, span = math.copysign(1.0, pin[0]), np.array(ball), math.dist(pin, ball)
    along = (np.array(pin) - at) / span
    side = np.array((out, 0.0, 0.0)) - out * along[0] * along
    side /= np.linalg.norm(side)
    return at, np.array([out * np.cross(along, side), along, side]), span


def bump(u):
    """A leaf's bow a share `u` of the way up it, its most 1: flat into both its roots."""
    return math.sin(math.pi * u) ** 2


def _cartridge(slab, long, half, mids, flank):
    """[(tri, colour)]: a rod's cartridge printed flat, less its upper block."""
    import numpy as np
    base, t = LOW_M + BLOCK_M, sizes()['t']
    leaf = slab([(LOW_M, -half), (LOW_M, half), (base, half), (base, -half)])
    us = np.linspace(0.0, 1.0, 33)
    fat = [0.5 * t + ROUND_M - math.sqrt(ROUND_M ** 2 - (ROUND_M - d) ** 2)
           for d in (min(u * long, (1.0 - u) * long, ROUND_M) for u in us)]    # round into both roots
    edge = max(abs(bow(0.0)) for bow in mids)
    for bow in mids:                                         # the outermost leaves' outer sides run straight on into the blocks' own
        side = lambda way, bow=bow: [(base + u * long, bow(u) + way * (0.5 * t if way * bow(0.0) >= edge else f)) for u, f in zip(us, fat)]
        leaf += slab(side(1.0) + side(-1.0)[::-1])
    ups, side = flank
    leaf += slab([(base + u * long, f) for u, f in zip(ups, side)], spine=True)
    end = base + ups[-1] * long
    return leaf + slab([(end, -side[-1]), (end, side[-1]), (end + PAD_M, side[-1]), (end + PAD_M, -side[-1])], PAD)


def _truss(flank, deep) -> Any:
    """The CadQuery solid of the spine, mm, `deep` m across: ribs between its two flanks [(up the rod, out)] m."""
    import cadquery as cq
    import numpy as np
    from tools.render import outlines, trussed
    flank, thick = np.asarray(flank, float), 1e3 * deep
    prism = lambda rows: cq.Solid.extrudeLinear(outlines.face(np.concatenate([rows, (rows * (1.0, -1.0))[::-1]]), -0.5 * deep, 0), cq.Vector(thick, 0.0, 0.0))
    inner = (flank - (0.0, RAIL_M))[flank[:, 1] > 2.0 * RAIL_M]
    (low, high), out = (1e3 * inner[k, 0] for k in (0, -1)), 1e3 * float(inner[:, 1].max())
    many = max(round((high - low) / (2.0 * out)), 1)                          # as many bays as stand square between the flanks
    at = [low + (high - low) * k / many for k in range(many + 1)]
    ribs = [trussed.strip(((a, way * out), (b, -way * out)), -thick, thick, 1e3 * RIB_M) for k, (a, b) in enumerate(zip(at, at[1:])) for way in ((-1.0) ** k,)]
    left = prism(inner).cut(*ribs)
    faces = [min(piece.Faces(), key=lambda one: one.Center().x) for piece in left.Solids()]
    wires = [wire for face in faces for wire in trussed.eased(face.outerWire(), round_=1e3 * PANE_M, least=LEAST_MM2)]
    return prism(flank).cut(*(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(2.0 * thick, 0.0, 0.0)).translate(cq.Vector(-0.5 * thick, 0.0, 0.0)) for wire in wires)).Solids()[0]


def _spined(flank, deep):
    """(n, 3, 3) m: that, its depth, up the rod and out of its line."""
    import inspect
    from tools.render import trussed
    return primitives.kept('spring spine', lambda: _truss(flank, deep), repr([[round(float(v), 7) for v in row] for row in flank]), repr((deep, RAIL_M, RIB_M, PANE_M, LEAST_MM2)), inspect.getsource(_truss), trussed.drawn_by())


def wide():
    """Half the width of a cartridge's block, m."""
    s = sizes()
    return ROOT_M + (s['n'] // 2 - 1) * (s['t'] + AIR_M) + 0.5 * s['t'] + PAST_M


def _head(at, axes, pin, *, lug):
    """[(tri, colour)]: a rod's head, a print of its own (`necked`)."""
    from tools.render import necked
    out = math.copysign(1.0, pin[0])
    inner, outer = lug or (pin[0] - out * (GAP_X - PLAY_M), pin[0] + out * (GAP_X - PLAY_M))
    reach = abs(outer - pin[0]) + PLAY_M + CHEEK_M
    up = [(tri @ axes + at, em.FRAME) for tri in necked.drawn()]
    for a, b in necked.pins():
        up += km.rod(tuple(a @ axes + at), tuple(b @ axes + at), 0.5 * 1e-3 * necked.PIN_MM, STEEL)
    thin = inward(inner, outer)
    for face_x, way, thick in ((inner, -out, thin), (outer, out, CHEEK_M)):
        x0, x1 = sorted((face_x + way * PLAY_M, face_x + way * (PLAY_M + thick)))
        up += km.rod((x0, pin[1], pin[2]), (x1, pin[1], pin[2]), BUSH_R, STEEL)
    past = (pin[0] + out * (reach + PIN_PAST_M), pin[1], pin[2])
    up += km.rod((inner - out * (PLAY_M + thin), pin[1], pin[2]), past, SHAFT_M, STEEL)
    return up + km.rod((pin[0] + out * reach, pin[1], pin[2]), past, PIN_HEAD * SHAFT_M, STEEL)


def laid(kind, pitch=0.0, roll=0.0, lug=None, bow=None):
    """(leaf, low, up), [(tri, colour)] each: a rod's cartridge - its two blocks, its leaves bowed `bow` (else as
    printed), its spine and its pad -, its lower end - the stem, the eye on the heel's shaft, its ball - and its
    head - the neck, the fork round the lever's lug, its bushes and its pin -, the ankle at `pitch` and `roll`, deg.
    Each laid along the rod's line from its ball, across it toward the leg's outer side and back from it; the
    fork's cheeks square to x, PLAY_M off the lug's two faces `lug` (x, its inner and its outer), else GAP_X. known(form:
    the stem's end inside the eye, a share of its radius)"""
    import numpy as np
    from machine.body import mechatronics
    from tools.render import necked
    pin, _bend, ball, _turn = ends(kind, pitch, roll)
    s = sizes()
    n, w, t, a0, long = s['n'], s['w'], s['t'], s['a'] if bow is None else bow, s['l']
    at, axes, _span = frame(kind, pitch, roll)

    def laying(h0, h1):
        """What lays a profile [(up the rod, out)] from `h0` to `h1` back from the rod's line, or the `spine` between two such."""
        def lay(outline, colour=em.FRAME, spine=False):
            drawn = [(tri, colour) for tri in _spined(outline, h1 - h0)] if spine else foot.slab(outline, h0, h1, colour)
            return [(tri @ axes + at, c) for tri, c in drawn]
        return lay
    half, pitch_m = n // 2, t + AIR_M
    mids = [lambda u, way=way, j=j: way * (ROOT_M + j * pitch_m + a0 * bump(u)) for way in (1.0, -1.0) for j in range(half)]
    pull, push = stops()['pull'][0], stops()['push'][1]
    ups = np.linspace(0.0, 1.0 - push / long, 25)
    leaf = _cartridge(laying(-0.5 * w, 0.5 * w), long, wide(), mids, (ups, [ROOT_M + pull * bump(u) - 0.5 * t - PAD_M for u in ups]))
    leaf += [(tri @ axes + at, em.FRAME) for tri in necked.block()]
    leaf += laying(-0.5 * w, 0.5 * w)([(STEM_FROM_M, -STEM_M), (STEM_FROM_M, STEM_M), (LOW_M, STEM_M), (LOW_M, -STEM_M)])
    # The lower end, bought: a rod end's head round its ball, its shank up the rod's line into the stem.
    (_number, _bore, _wide, head, across, _reach, _thread, size, *_most), up_ = mechatronics.materials()['plain']['rod_end'], axes[1]
    low = km.rod(tuple(at - 0.5e-3 * head * axes[2]), tuple(at + 0.5e-3 * head * axes[2]), 0.5e-3 * across, STEEL)
    low += km.rod(tuple(at + 0.5e-3 * across * up_), tuple(at + SHANK_M * up_), 0.5e-3 * size, STEEL) + sphere(ball, EYE_X * math.sqrt(2.0), STEEL)
    return leaf, low, _head(at, axes, pin, lug=lug)


@functools.lru_cache(maxsize=None)
def reach():
    """(top, ahead), m: how high over the ankle's axis the lower ends' eyes rise and how far ahead of it the rods
    then come above them - their stems, their cartridges -, the toes farthest down and the foot rolled either way
    and not: what the fork over the ankle and the tube's two feet keep off (`leg_clamped.under`,
    `knee_clamped.shank_line`)."""
    import numpy as np
    from machine.body import drives
    from machine.body.figure import SHANK
    top, ahead, (up, down) = -1.0, -1.0, drives.TRAVEL['ankle']
    for roll in tuple(drives.TRAVEL['ankle_roll']) + (0.0,):
        for kind in KINDS:
            top = max(top, ends(kind, down, roll)[2][1] + SHANK + EYE_M)
            for pitch in (up, down):                       # the rods stand nearest the tube at the travel's ends
                ball = ends(kind, pitch, roll)[2]
                leaf, stem, _head = laid(kind, pitch, roll)
                low = np.concatenate([tri for tri, _c in leaf + stem])
                ahead = max(ahead, float(low[low[:, 1] > ball[1] + EYE_M][:, 2].max()))
    return top, ahead
