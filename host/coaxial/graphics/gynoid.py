"""The robot: a slender body on `machine.body.figure`'s joints, posed, lit, drawn in braille.

1.69 m tall; each part is a closed loft or ellipsoid hung off its parent at `machine.body.figure`'s
offset. Without `root`, the lowest foot stands on y = 0.
"""
import math
from typing import Any

from coaxial.graphics import (arrows as _arrows, clothed, drape, drums, engine, form, gpu_motion, gynoid_layers,
                              head_coax, hoses, likeness, marks, mecha_coax, mechanism, panels, plated, swung,
                              under)
from coaxial.graphics.callouts import callouts, packed
from coaxial.graphics.fsaa import raster_mesh
from coaxial.graphics.gynoid_form import DENIM, EYES, HAIR, HUNG, TEE, Z0, figure_meshes, lazy_np
from coaxial.graphics.lit import PLATE, SKIN, braille, grid, paint, project
from coaxial.graphics.lit_cells import brought_up
from coaxial.graphics.panels import SHELL
from coaxial.graphics.props import lines as prop_lines
from coaxial.graphics.raster import DOTS_X, DOTS_Y
from coaxial.graphics.shapes import moved, sampled, smooth, turn_about, view
from machine.body import figure, mechatronics

#: The camera's distance, what it looks at and the half height it holds, m.
DISTANCE, CENTRE, REACH = 3.2, (0.0, 0.84, 0.0), 0.92
#: How far about its middle the robot is taken to reach, REACHes: the raster's range of depth.
DEEP_OF = 1.4


def worn(name):
    return name.startswith(('cloth_', 'hair')) or name.endswith('_sole')


def _plated(meshes, extra, like, headed, dressed):
    """The robot's plates on its mechanism, the figure at `like` worn on it, `dressed` in what that wears; `headed` under the
    coaxial build's own head."""
    worn = like and _liked(like)
    got = plated.parts(meshes, extra, worn, own_head=headed)
    if not (dressed and worn):
        return got
    return clothed.dressed([p for p in got if not (headed and p[0] == 'mecha_collar')], worn)


def _bared(meshes, extra):
    """What is left on the robot undressed, its feet in `meshes` a plate's."""
    extra = [p for p in extra if not worn(p[0])] + mechanism.bands(meshes)
    for name, (c, t, u, _m) in list(meshes.items()):
        if name.endswith(('_foot', '_toes')):
            meshes[name] = (c, t, u, lazy_np().full(len(c), PLATE))
    return extra


def _parts(dressed=True, like=None, plates=False, own_head=False):
    meshes, extra = figure_meshes()
    meshes, headed = panels.over(meshes), own_head and mechatronics.ROBOT != mechatronics.BASE
    if not (plates or dressed):
        extra = _bared(meshes, extra)
    if headed:
        meshes, extra = head_coax.apply(meshes, extra)
    if plates:
        return _plated(meshes, extra, like, headed, dressed)
    out = [(s[0], s[1], s[2], s[3], s[4], meshes[s[0]]) for s in figure.SEGMENTS]
    out += [(n, p, j, o, 0.0, m) for n, p, *r in extra for j, o, m in [_split(r)]]
    if headed:
        at = {s: lazy_np().array(p) for s, (p, _t) in figure.frames({}, Z0, figure.IDENT).items()}
        out += head_coax.terminal_parts(at['torso'], at['neck'], at['head'], dressed=True)
    return out


def _liked(like, _read={}):
    """Figure at `like` worn on the robot (`likeness.worn`), read once."""
    if like not in _read:
        _read[like] = likeness.worn(like, (('hair', paint(HAIR)), ('eye', paint(EYES)), ('jean', paint(DENIM, True)), (
            'skin', SHELL), ('face', SKIN), ('', paint(TEE, True)), ('joint', panels.OPEN)), HUNG) + form.worn(like)
    return _read[like]


def _split(rest) -> tuple[Any, Any, Any]:
    return (rest[0], rest[1], rest[2]) if len(rest) == 3 else ((), rest[0], rest[1])


def _turned(here, spot, joint, axis, deg):
    """(A segment's turn, where its origin stands) from `here` at `spot`, turned `deg` about `joint`'s `axis`: through where that stands in
    the segment where that is not its origin (`figure.ANCHORS`)."""
    turned, through = here @ turn_about(axis, deg), figure.ANCHORS.get(joint)
    if through is not None:
        spot = spot + figure.sub(figure.apply(here, through), figure.apply(turned, through))
    return turned, spot


def _raised(name, rest, spread, level):
    """An arm's part's turn at `rest`, deg, the robot's arms `spread` deg further out, or `level`: straight to the sides."""
    if name.endswith(('_upper_arm', '_shoulder_roll')):
        return (90.0 if level else abs(rest) + spread) * math.copysign(1.0, rest)
    return 0.0 if level and name.endswith('_forearm') else rest


class Body:

    """The parts' meshes laid end to end once, normals smoothed; `pose(angles)` turns them."""
    slack: Any = None          # its cloth weighed, and that cloth's swing as a drawing keeps it (`swung`)
    swing: Any = None
    sewn: Any = None           # the built robot's own tee and jeans (`cloth_worn`)

    def __init__(self, dressed=True, see=None, like=None, plates=False, own_head=False, built=False):
        self.built = bool(built and mechatronics.ROBOT != mechatronics.BASE and see != 'actuators')
        plates = not see and (plates or bool(like))
        self.parts: list[Any] = (mecha_coax.parts(see == 'mechanism', dressed and not see, like and _liked(like))
                                 if self.built else mechanism.parts(see == 'actuators') if see
                                 else _parts(dressed, like, plates, own_head=own_head))
        self.see = see or ('plated' if (plates or self.built) else None)
        self._dress(dressed and not see)
        self._lay(like or self.sewn)

    def _dress(self, dressed):
        """The parts as they are worn: the built robot's in its own tee and jeans where `dressed`, a figure's under what it wears."""
        if self.built and dressed:
            from coaxial.graphics import cloth_worn
            self.sewn, self.parts = cloth_worn.dressed(self.parts, mecha_coax.posed)
        if not self.see:
            rest = self.frames_at({})
            self.parts = under.covered(self.parts, rest)
            self.parts = under.dressed(self.parts, rest, worn) if dressed else self.parts

    def _lay(self, clad):
        np, n = lazy_np(), 0
        cs, ts, us, ms, spans, faces = [], [], [], [], [], []
        for i, (*_h, (c, t, u, m)) in enumerate(self.parts):
            cs.append(c)
            ts.append(t + n)
            us.append(u)
            ms.append(m)
            spans.append((n, n + len(c)))
            faces.append(np.full(len(t), i))
            n += len(c)
        self.corners, self.index = np.vstack(cs), np.vstack(ts).astype(np.uint32)
        self.uv, self.materials = np.vstack(us), np.concatenate(ms).astype(np.uint32)
        self.spans, self.normals = spans, smooth(self.corners, self.index)
        self.soles = [i for i, p in enumerate(self.parts) if p[0].endswith(('_foot', '_toes'))]
        self.drums = {p[0][6:]: i for i, p in enumerate(self.parts) if p[0].startswith('drive_')}
        self.patches = drums.patches(self.parts)
        self.dense, self.dense_spans = sampled(self, np.concatenate(faces))
        self.dense_near = drums.near(self.patches, self.parts, self.drums, self.dense, self.dense_spans)
        blends, given = (plated.BLENDS, (self.uv[:, 0], self.dense[2][:, 0])) if clad else (drape.BLENDS, (None, None))
        self.bends = drape.table(self.parts, (self.corners, self.normals, self.spans),
                                 (self.dense[0], self.dense[1], self.dense_spans), blends + head_coax.BENDS, given)
        self._rest_pivots = self.pivots({})

    def frames_at(self, angles, root=None):
        np = lazy_np()
        where, turn = root if root is not None else (Z0, np.eye(3))
        spread, level = float(angles.get('arms_out', 0.0)), 't_pose' in angles
        placed, out = {}, []
        for name, parent, joints, offset, rest, _mesh in self.parts:
            if parent == '*':
                out.append(None)
                continue
            if rest and (level or spread):
                rest = _raised(name, rest, spread, level)
            if parent:
                above, at = placed[parent]
                spot = at + above @ np.asarray(offset, float)
                here = above @ turn_about('z', rest) if rest else above
            else:
                spot, here = np.asarray(where, float), np.asarray(turn, float)
            here: Any = here
            for joint, axis, sign in joints:
                deg = sign * float(angles.get(joint, 0.0))
                if deg:
                    here, spot = _turned(here, spot, joint, axis, deg)
            placed[name] = (here, spot)
            out.append((here, spot))
        if self.built:
            mecha_coax.posed(self.parts, placed, out)
        elif self.see:
            mechanism.posed(self.parts, placed, angles, out)
        return out

    def floor(self, frames):
        return min((float((self.corners[slice(*self.spans[i])] @ frames[i][0][1]).min() + frames[i][1][1])
                    for i in self.soles if self.spans[i][1] > self.spans[i][0]), default=0.0)

    def pivots(self, angles, root=None, _frames=None):
        frames = _frames if _frames is not None else self.frames_at(angles, root)
        floor = lazy_np().array([0.0, self.floor(frames) if root is None else 0.0, 0.0])
        return {joint: spot - floor for (_n, _p, joints, *_r), (_t, spot)
                in zip(self.parts, frames) for joint, _a, _s in joints}

    def pose(self, angles, dense=False, root=None, _frames=None):
        frames = _frames if _frames is not None else self.frames_at(angles, root)
        floor = 0.0 if root is not None else self.floor(frames)
        src = (self.dense[0], self.dense[1], self.dense_spans) if dense else (
            self.corners, self.normals, self.spans)
        pos, norm = moved(*src, frames)
        drape.bent(pos, norm, frames, angles, self.bends, dense)
        if floor:
            pos[:, 1] -= floor
        return pos, norm


def _band(depth, width):
    across = lazy_np().nonzero((depth > 0.0).any(axis=0))[0]
    if not len(across):
        return None
    return max(0, int(across[0]) // DOTS_X - 1), min(width, int(across[-1]) // DOTS_X + 2)


_BODY = {}


def _body_kept(key, dressed, see, like, plates, own_head, built):
    """A body of plates off the disk where it was kept, else built, its clothes hung, and kept."""
    from coaxial.graphics import gynoid_cache
    got = gynoid_cache.load_body(Body, key)
    if got is not None:
        return got
    got = Body(dressed, see, like, plates, own_head=own_head, built=built)
    if dressed and not see and got.sewn is None:
        swung.held(got, lambda: body(False, None, like, True, own_head=own_head, built=built))
    gynoid_cache.save_body(got, key)
    return got


def body(dressed=True, see=None, like=None, plates=False, own_head=False, built=False):
    key = (mechatronics.ROBOT, dressed, see, like, plates, own_head, built)
    got = _BODY.get(key)
    if got is not None:
        return got
    if built or like:
        got = _body_kept(key, dressed, see, like, plates, own_head, built)
    else:
        got = Body(dressed, see, like, plates, own_head=own_head, built=built)
    _BODY[key] = got
    return got


class Follow:

    """A camera's place over the floor, (x, z), tracking mean velocity and position."""

    def __init__(self, seconds=1.0):
        self.seconds, self.at = seconds, None

    def __call__(self, place, speed, t):
        if self.at is None or math.dist(place, self.at[0]) > 1.0 or t < self.at[2]:
            self.at = (tuple(place), tuple(speed), t)
            return self.at[0]
        at, mean, then = self.at
        if t == then:
            return at
        on, pull = min(1.0, (t - then) / self.seconds), min(1.0, (t - then) / (4.0 * self.seconds))
        mean = tuple(m + (s - m) * on for m, s in zip(mean, speed))
        at = tuple(a + m * (t - then) + (p - a) * pull for a, m, p in zip(at, mean, place))
        self.at = (at, mean, t)
        return at


MARK = gynoid_layers.MARK


def _marked(overlay, mark, m, cam, centre, travel, width, *, height):
    return gynoid_layers.marked(overlay, mark, m, cam, centre, travel, width, height=height, np=lazy_np())


def _heated(who, heat):
    return gynoid_layers.heated(who, heat)


def _wired(who, frames, root, m, fine, centre):
    return gynoid_layers.wired(who, frames, root, m, fine, centre, lazy_np())


def looked(width, height, yaw, pitch, zoom, pan):
    """The view's attitude, its camera at dot resolution and the point it looks at."""
    np, m = lazy_np(), view(yaw, pitch)
    fine = engine.fine(engine.camera(width, height, REACH, distance=DISTANCE, zoom=zoom))
    return m, fine, np.asarray(CENTRE) + np.asarray(pan) @ np.reshape(m, (3, 3))[:2]


def seen_from(yaw, pitch, zoom, travel, pan):
    """(the eye's place in the world, m, its right hand's way) as `render` has it: as much nearer as its picture is `zoom`ed."""
    m, (x, y, z), (aside, up), off = view(yaw, pitch), CENTRE, pan, DISTANCE / zoom
    return (x + travel[0] + aside * m[0] + up * m[3] + off * m[6], y + aside * m[1] + up * m[4] + off * m[7],
            z + travel[1] + aside * m[2] + up * m[5] + off * m[8]), m[:3]


def cells(points, width, height, yaw=30.0, pitch=8.0, zoom=1.0, travel=(0.0, 0.0), *, pan=(0.0, 0.0)):
    """(row, col) cells for world `points` in `render`, or None behind eye."""
    if not len(points):
        return []
    sx, sy, w = project(lazy_np().asarray(points, float) - (travel[0], 0.0, travel[1]),
                        *looked(width, height, yaw, pitch, zoom, pan))
    return [(int(y // DOTS_Y), int(x // DOTS_X)) if k > 0.0 else None
            for x, y, k in zip(sx.tolist(), sy.tolist(), w.tolist())]


def _called(who, stood, labels, v, size, room, band):
    """(overlay, leaders): the callouts of `labels` {joint: rows} of the robot `who`, `stood` (its angles, its root, its
    frames), seen by `v` in `size` (width, height): the first `room` rows, beside the `band`; (None, None) of no labels."""
    if not labels:
        return None, None
    (angles, root, frames), (width, height) = stood, size
    pivots, rest = who.pivots(angles, root=root, _frames=frames), who._rest_pivots
    names = [j for j in labels if j in pivots]

    def dots_of(of):
        return dict(zip(names, zip(*(a.tolist() for a in project([of[j] for j in names], *v)[:2]))))
    return callouts(labels, dots_of(pivots), dots_of(rest), width, height, room, band)


def _clad(who, stood, clock, travel, bare):
    """(places, facings) of the robot `who`, `stood` (its angles, its root, its frames), its clothes as they hang at `clock`: its own
    tee and jeans in their world (`cloth_worn`), a likeness's swung on it (`swung`)."""
    angles, root, frames = stood
    laid = who.pose(angles, root=root, _frames=frames)
    if who.sewn is None:
        return swung.worn(who, laid, clock, travel, bare)
    from coaxial.graphics import cloth_worn
    return cloth_worn.worn(who, laid, stood, clock, travel)


def _through(who, stood, laid, heat, bare, draw):
    """(depth, colour, (the robot undressed, its frames, its depth)) of `who`, `stood` (its angles, its root) and `laid`, seen through its tee and
    jeans: `bare` drawn whole and each garment alone over it (`raster_under.seen`)."""
    from coaxial.graphics import cloth_worn
    from tools.cores import raster_under
    angles, root = stood
    frames = bare.frames_at(angles, root)
    under = draw((*bare.pose(angles, root=root, _frames=frames), bare.uv, _heated(bare, heat), bare.index))
    depth, colour = raster_under.seen(raster_under.SHEER, under, [draw(mesh) for mesh in cloth_worn.on(who).apart(laid)])
    return depth, colour, (bare, frames, under[0])


def _stamped(overlay, size, v: tuple[Any, Any, Any], travel, *, legend, mark, inset):
    """`overlay` with the `legend` in its last row, the `mark` where it stands and the `inset`'s cells over them."""
    width, height = size
    if legend:
        overlay = {**(overlay or {}), **{(height - 1, c): (ord(ch), packed(fg, bg))
                                         for c, (ch, fg, bg) in enumerate(legend[:width])}}
    if mark is not None:
        overlay = _marked(overlay, mark, *v, travel, width, height=height)
    return {**(overlay or {}), **inset} if inset else overlay


def _outlined(horizon, v: tuple[Any, Any, Any], travel):
    """[(dots, ink)] of the `horizon`'s layers [(segments, ink)] in view."""
    return [(d, ink) for segs, ink in (horizon or ())
            for d in (_arrows.rasterize(segs, *v, travel),) if d is not None]


def render(angles, width, height, yaw=30.0, pitch=8.0, zoom=1.0, colour=True, *, travel=(0.0, 0.0),
           lit=None, root=None, labels=None, heat=None, props=None, legend=None, dressed=True, dents=None,
           mark=None, around=False, see=None, pan=(0.0, 0.0), inset=None, arrows=None, horizon=None, rounds=None,
           like=None, hosed=None, own_head=False, built=False, clock=None, sheer=False):
    """Render the robot at `angles` into `width` x `height` braille lines; `sheer`, seen through its own tee and jeans."""
    who = body(dressed, see, like if not see else None, not dressed and not see, own_head=own_head, built=built)
    sheer = sheer and who.sewn is not None
    m, fine, centre = v = looked(width, height, yaw, pitch, zoom, pan)
    mats = _heated(who, heat)
    frames, wired = who.frames_at(angles, root), []
    hosing, within, inner = who, frames, None         # whose hoses are drawn, where its parts are, the depth that hides them: the frame's own

    def bare():
        return body(False, None, like, True, own_head=own_head, built=built)

    def draw(mesh, t=None):
        places, facings, uv, inks, triangles = mesh
        return raster_mesh(places, facings, uv, inks, triangles, m, fine, centre=centre, reach=REACH * DEEP_OF, card=lit, clock=t)
    laid = () if see == 'actuators' else _clad(who, (angles, root, frames), clock if dressed else None, travel, bare)
    if see == 'actuators':
        depth, rgb, wired = _wired(who, frames, root, *v)
    elif sheer:
        depth, rgb, (hosing, within, inner) = _through(who, (angles, root), laid, heat, bare(), draw)
    else:
        depth, rgb = draw((*laid, who.uv, mats, who.index), t=clock)
    overlay, leaders = _called(who, (angles, root, frames), labels, v, (width, height), height - bool(legend),
                               _band(depth, width) if around else None)
    overlay = _stamped(overlay, (width, height), v, travel, legend=legend, mark=mark, inset=inset)
    fl = grid(*v, travel)
    mb = gpu_motion.mesh_blur_props(lit, width, height, depth, fl) if (clock is not None and see != 'actuators' and not sheer) else []
    return braille(depth, rgb, fl, width, height, colour, overlay, leaders=leaders,
                   props=brought_up(mb + prop_lines(props or (), *v, travel, dents, rounds))
                   + _arrows.layers(arrows, *v, travel, props=props) + wired
                   + brought_up(hoses.layers(hosing, within, hosed, travel, *v, depth=depth if inner is None else inner))
                   + marks.layers(who, laid or (lambda: who.pose(angles, root=root, _frames=frames)), *v, depth)
                   + _outlined(horizon, v, travel))

