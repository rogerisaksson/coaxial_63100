"""The robot's tee and jeans worn: cut and hung on it once, then stepped with it a frame at a time.

    sewn, parts = cloth_worn.dressed(parts, pose_fn)             # the built robot's parts, bare: its garments, its parts in them
    laid = cloth_worn.worn(body, laid, stood, t, travel)         # a pose's corners, the clothes' as they hang at the world's time t

`Sewn` is what the clothes are, kept with the body on disk (`gynoid_cache`): their cuts, the mechanism's shells, how they hang
on the robot at rest and which of the body's corners are theirs. `Worn` is what they do: a MuJoCo world a garment
(`cloth_world`), the two stepped side by side. Places are about the robot's pelvis, so a walk's pace is none of the cloth's
affair; what the pelvis gains or loses of it is given the cloth as a push. A frame past GAP_S, or time going back, hangs
them anew: from how they hang at rest to the robot's pose in MOVED_S that no one sees. A still is hung so too.
"""
import functools
import math
from concurrent.futures import ThreadPoolExecutor
from typing import Any

from coaxial.graphics import cloth_drawn, cloth_gloved, cloth_jeans, cloth_shells, cloth_tee, cloth_tucked, cloth_world, clothed
from coaxial.graphics.cloth_cut import numpy
from coaxial.graphics.hoses import GAP_S
from coaxial.graphics.shapes import turn_about
from machine.body import figure
from machine.errors import MachineError
from tools.cores import raster_cloth

#: How long the garments are moved from one pose to another out of sight and then left to hang, s: as cut to at rest, once;
#: from rest to a pose, at the least.
HUNG_S, MOVED_S, STILL_S = (0.8, 1.6), 0.4, 0.3
#: How fast a joint is turned out of sight at the most, deg/s: a knee bent 90 deg in 0.5 s drew its shin out through the cloth.
TURNED_DEG_S = 90.0
#: How far out from its hang an arm is level, deg.
LEVEL_DEG = 84.0
#: The most steps of the world a frame is given: a page that draws slower than this many skips the cloth's time.
MOST = 24
#: The most a push may be, m/s: the pelvis of a robot set down elsewhere has not been thrown there.
PUSH_M_S = 1.5
#: What of the mechanism is drawn under the clothes, m: how far in from a sleeve's end an arm and from a trouser leg's a shin - a
#: hem is drawn up 150 mm sat down -; the waist, from so high in the pelvis's frame to so high in the torso's: a squat bares it.
SEEN_M = {'_upper_arm': 0.05, '_shank': 0.13, 'pelvis': 0.08, 'torso': 0.14}
#: Over how far from its hole a shoulder's turn is shared between a sleeve and the tee's body in a pose not hung, m.
SHARED_M = 0.08


def _spread(placed, degrees):
    """`placed` {name: (turn, spot)} with each arm turned `degrees` out from its hang about its shoulder."""
    out = dict(placed)
    for side, sign in (('left', 1.0), ('right', -1.0)):
        turn, joint = turn_about('z', sign * degrees), placed[side + '_upper_arm'][1]
        for seg in (side + '_upper_arm', side + '_forearm'):
            own, spot = placed[seg]
            out[seg] = (turn @ own, joint + turn @ (spot - joint))
    return out


def _part_way(angles, share):
    """The pose a `share` of the way from rest to `angles`; the arms level ('t_pose', which is no angle) swung out to it."""
    out = {joint: share * float(deg) for joint, deg in angles.items() if joint != 't_pose'}
    if 't_pose' in angles:
        out.update({'t_pose': 1.0} if share >= 1.0 else {'arms_out': share * LEVEL_DEG})
    return out


def _hung(garment, cut, placed):
    """The corners of `garment` once its robot's arms are let down from the cut's pose to `placed` and it hangs still; none of one torn."""
    count = cloth_world.steps(HUNG_S[0])
    was = garment.frames(_spread(placed, cut.spread))
    for k in range(count):
        share = _soft((k + 1.0) / count)
        now = garment.frames(_spread(placed, cut.spread * (1.0 - share)))
        garment.stepped(was, now, cloth_world.STEP_S, 1)
        was = now
    garment.stepped(was, was, HUNG_S[1], cloth_world.steps(HUNG_S[1]))
    if not garment.whole():
        raise MachineError('the %s tore as it was hung' % cut.name)
    return garment.corners()


def _soft(share):
    """`share` of a move begun and ended at rest."""
    return share * share * (3.0 - 2.0 * share)


class Sewn:

    """The robot's garments as they are made, plain arrays: `cuts`, `shells`, `cut_at` each one's frames as cut, `hung` its
    corners at rest, `drawn` how it is drawn, `clear` what it is kept off, `tucked` the jeans held under the tee, `parts` the garments as the
    body's parts ('like_' and a segment), `of` {part: (garment, its corners' numbers among the drawn)}."""

    def __init__(self, parts, pose_fn):
        built = cloth_shells.Built(parts, pose_fn)
        self.shells = cloth_shells.shells(built)
        self.cuts = [cloth_tee.tee(built, self.shells), cloth_jeans.jeans(built, self.shells)]
        self.cut_at = [_spread(built.placed, cut.spread) for cut in self.cuts]
        self.hung = [_hung(cloth_world.Garment(cut, self.shells, at), cut, built.placed)
                     for cut, at in zip(self.cuts, self.cut_at)]
        self.drawn = [cloth_drawn.Drawn(cut) for cut in self.cuts]
        fine = cloth_shells.shells(built, *cloth_shells.FINE)
        self.rest = {seg: built.placed[seg] for garment in (*(cloth_world.MEETS[cut.name] for cut in self.cuts), fine) for seg in garment}
        skins = [drawn.skins for drawn in self.drawn]
        self.clear = [cloth_tucked.Clear(cut, skin, skin.laid(corners)[0], fine, self.rest)
                      for cut, skin, corners in zip(self.cuts, skins, self.hung)]
        tee, jeans = (skin.laid(corners, clear.off(*cloth_world.frames(clear.segments, self.rest)))
                      for skin, corners, clear in zip(skins, self.hung, self.clear))
        self.tucked = cloth_tucked.Tucked(self.cuts, skins, (tee, jeans))
        self.parts, self.of = [], {}
        for number, (drawn, skin) in enumerate(zip(self.drawn, (tee, self.tucked.under(tee, jeans)))):
            self._parted(number, drawn, drawn.laid(skin)[0], built.placed)

    def _parted(self, number, drawn, places, placed):
        """The garment `number` cut into the body's parts, a segment's each, its corners `places` in that segment's frame."""
        np = numpy()
        for seg in np.unique(drawn.parts).tolist():
            triangles = drawn.triangles[drawn.parts == seg]
            used, index = np.unique(triangles, return_inverse=True)
            turn, spot = placed[seg]
            uv = np.stack([self._share(seg, places[used], placed), drawn.tones[used]], 1)
            name = 'like_' + seg
            self.of[name] = (number, used)
            self.parts.append((name, seg, (0.0, 0.0, 0.0),
                               ((places[used] - spot) @ turn, index.reshape(-1, 3), uv, drawn.inks[used])))

    @staticmethod
    def _share(seg, places, placed):
        """What each corner of the part `seg` takes of its shoulder's turn in a pose not hung: half at the hole, all of it
        SHARED_M down the sleeve, none as far in on the tee's body."""
        np = numpy()
        if seg != 'torso' and not seg.endswith('_upper_arm'):
            return np.zeros(len(places))
        joint = np.abs(placed['left_upper_arm'][1])
        out = np.abs(places[:, 0]) - joint[0] - 0.5 * SHARED_M
        return np.clip(0.5 + 0.5 * out / SHARED_M, 0.0, 0.5) if seg == 'torso' else np.clip(0.75 + 0.5 * out / SHARED_M, 0.5, 1.0)


def _shown(sewn):
    """{segment: (from, to)}: between which heights of its own frame a segment's mechanism is drawn under the clothes `sewn`, m:
    a thigh's nowhere, the waist's where a deep bend bares it, an arm's to SEEN_M in from the highest of its sleeve's end, a
    shin's as far as a hem is drawn up sat down."""
    far = float('inf')
    out = {'torso': (-far, SEEN_M['torso']), 'pelvis': (SEEN_M['pelvis'], far), 'left_thigh': (far, -far), 'right_thigh': (far, -far)}
    for cut, corners, limb in zip(sewn.cuts, sewn.hung, ('_upper_arm', '_shank')):
        for seg in (side + limb for side in ('left', 'right')):
            turn, spot = sewn.rest[seg]
            ends = [float(((corners[row] - spot) @ turn)[:, 1].max()) for row, about in cut.hoops if about == seg]
            out[seg] = (-far, min(ends) + SEEN_M[limb])
    return out


def _over(mesh, height, level):
    """What of a `mesh` (corners, triangles, uv, inks) lies over `level`, its corners' `height` told, and that of what is left: a
    triangle that crosses it cut there."""
    np = numpy()
    corners, triangles, uv, inks = mesh
    in_ = height[triangles] > level
    count = in_.sum(axis=1)
    whole, places, heights, uvs, painted, cut = triangles[count == 3], [corners], [height], [uv], [inks], []
    for many in (1, 2):
        own, at = triangles[count == many], in_[count == many]
        # Turned so that its one corner alone on its side is the first.
        first = np.argmax(at if many == 1 else ~at, axis=1)
        a, b, c = (own[np.arange(len(own)), (first + k) % 3] for k in range(3))
        base = sum(len(each) for each in places)
        for other in (b, c):
            share = ((level - height[a]) / (height[other] - height[a]))[:, None]
            places.append(corners[a] + share * (corners[other] - corners[a]))
            uvs.append(uv[a] + share * (uv[other] - uv[a]))
            heights.append(np.full(len(a), level))
            painted.append(inks[own[:, 0]])
        ab, ac = base + np.arange(len(a)), base + len(a) + np.arange(len(a))
        cut += [np.stack([ab, ac, a], 1)] if many == 1 else [np.stack([ab, b, c], 1), np.stack([ab, c, ac], 1)]
    used, index = np.unique(np.concatenate([whole, *cut]), return_inverse=True)
    kept = [np.concatenate(each)[used] for each in (places, uvs, painted, heights)]
    return (kept[0], index.reshape(-1, 3), kept[1], kept[2]), kept[3]


def _between(mesh, height, low, high):
    """What of a `mesh` lies between `low` and `high`, its corners' `height` told."""
    np = numpy()
    for sign, level in ((1.0, low), (-1.0, -high)):
        if level > -math.inf and len(mesh[1]):
            mesh, height = _over(mesh, sign * height, level)
            height = sign * height
    used, index = np.unique(mesh[1], return_inverse=True)
    return mesh[0][used], index.reshape(-1, 3), mesh[2][used], mesh[3][used]


def ridden(parts, pose_fn):
    """[(the segment a part rides, how high its corners stand in that one's frame at rest, m)] of each of `parts`; (None, None) of an empty one."""
    over = {seg[0]: seg[1] for seg in figure.SEGMENTS}
    turned = {joint: seg[0] for seg in figure.SEGMENTS for joint, *_rest in seg[2]}
    up, out = {part[0]: part[1] for part in parts}, []
    placed, frames = clothed.at_rest(parts, pose_fn=pose_fn)
    for part, frame in zip(parts, frames):
        seg = clothed.rides(part, over, turned, up) if len(part[5][1]) and frame is not None else None
        if seg is None or frame is None:
            out.append((None, None))
            continue
        turn, spot = placed[seg]
        out.append((seg, ((part[5][0] @ frame[0].T + frame[1] - spot) @ turn)[:, 1]))
    return out


def dressed(parts, pose_fn):
    """(`Sewn`, the parts): the built robot's `parts`, bare, in a tee and jeans cut to it, its hands that grip in gloves: what they always cover is not
    drawn, a part that holds or poses another kept with nothing of its own."""
    sewn = Sewn(parts, pose_fn)
    shown, out = _shown(sewn), []
    for part, (seg, height) in zip(parts, ridden(parts, pose_fn)):
        if part[0] in cloth_gloved.COVERED:
            continue
        if seg in shown:
            part = (*part[:5], _between(part[5], height, *shown[seg]))
        if len(part[5][1]) or clothed.holds(part):
            out.append(part)
    return sewn, out + [(name, seg, (), offset, 0.0, mesh) for name, seg, offset, mesh in sewn.parts] + cloth_gloved.parts()


#: What the garments were drawn on last (`Worn.last`); the time gone, s, since a frame there was none of: no step's.
MOVED, HUNG, BEFORE = 'moved', 'hung', -1.0


class Worn:

    """The garments of `body` (`body.sewn`) on the robot as it moves."""

    def __init__(self, body):
        np = numpy()
        self.body, sewn = body, body.sewn
        self.garments = [cloth_world.Garment(cut, sewn.shells, at) for cut, at in zip(sewn.cuts, sewn.cut_at)]
        for garment, corners in zip(self.garments, sewn.hung):
            garment.shaped(corners, sewn.rest)
        names = [part[0] for part in body.parts]
        self.index = {seg: names.index(seg) for seg in sewn.rest}
        self.drawn: list[Any] = []        # what of its skins each corner of a garment is, in the body's order; where there they lie
        self.spans: list[Any] = []
        order = []
        for number, drawn in enumerate(sewn.drawn):
            own = [(names.index(name), used) for name, (of, used) in sewn.of.items() if of == number]
            assert [k for k, _used in own] == list(range(own[0][0], own[0][0] + len(own))), 'a garment\'s parts lie apart'
            order.append(np.concatenate([used for _k, used in own]))
            self.drawn.append((tuple(each[order[-1]] for each in drawn.shares), drawn.fuller[order[-1]]))
            self.spans.append(slice(body.spans[own[0][0]][0], body.spans[own[-1][0]][1]))
        # Each garment's triangles, its corners numbered from its own first (`apart`).
        self.triangles = [body.index[(body.index[:, 0] >= span.start) & (body.index[:, 0] < span.stop)] - span.start for span in self.spans]
        #: What the garments were drawn on last: (MOVED, a frame's time) or (HUNG, a still's pose), (None, None) before any.
        self.last: Any = (None, None)
        self.was: Any = None              # the frame before's robot's frames, where its pelvis stood and its speed
        self.stands: Any = None           # where what each garment's skin is kept off stands, about the pelvis, its links with it
        self.place: Any = 0.0
        self.speed: Any = 0.0
        self.clock: float = 0.0           # how far the garments' worlds have come

    def about(self, frames):
        """([a garment's frames], the pelvis's place) of the body's `frames`, about its pelvis."""
        placed, spot = {seg: frames[k] for seg, k in self.index.items()}, frames[self.index['pelvis']][1]
        self.stands = [cloth_world.frames(clear.segments, placed, spot) for clear in self.body.sewn.clear]
        return [garment.frames(placed, spot) for garment in self.garments], spot

    def each(self, moves):
        """Each garment's world stepped as its move of `moves` (from, to, seconds, steps) says, side by side."""
        with ThreadPoolExecutor(len(self.garments)) as pool:
            for job in [pool.submit(garment.stepped, *move) for garment, move in zip(self.garments, moves)]:
                job.result()

    def hang(self, angles, root):
        """The garments put as they hang at rest on the robot turned as `root` has it, moved to its pose `angles`, left to hang."""
        ends, _spot = self.about(self.body.frames_at({}, root))
        for garment, corners, end in zip(self.garments, self.body.sewn.hung, ends):
            garment.put(corners, end)
        furthest = max((LEVEL_DEG if joint == 't_pose' else abs(float(deg)) for joint, deg in angles.items()), default=0.0)
        count = cloth_world.steps(max(MOVED_S, furthest / TURNED_DEG_S))
        for k in range(count):
            now, _spot = self.about(self.body.frames_at(_part_way(angles, _soft((k + 1.0) / count)), root))
            self.each([(end, to, cloth_world.STEP_S, 1) for end, to in zip(ends, now)])
            ends = now
        self.each([(end, end, STILL_S, cloth_world.steps(STILL_S)) for end in ends])
        for garment in self.garments:
            garment.settled()

    def _carried(self, place, gone, t, now):
        """The garments pushed as the place's speed changed and stepped on to `t`, MOST steps at the most."""
        speed = (place - self.place) / gone
        push = self.speed - speed
        if math.hypot(*push) < PUSH_M_S:
            for garment in self.garments:
                garment.pushed(push)
        count = min(MOST, int((t - self.clock) / cloth_world.STEP_S + 1e-6))
        self.each([(start, end, gone, count) for start, end in zip(self.was, now)])
        self.speed, self.clock = speed, t if count == MOST else self.clock + count * cloth_world.STEP_S

    def moved(self, angles, root, frames, t, travel):
        """The garments stepped to the robot's `frames` at the world's time `t`, drawn `travel` (x, z) off where it stands."""
        now, spot = self.about(frames)
        place = spot + (travel[0], 0.0, travel[1])
        kind, at = self.last
        gone = t - float(at) if kind == MOVED else BEFORE
        if gone == 0.0:
            return
        if not 0.0 < gone <= GAP_S or not all(garment.whole() for garment in self.garments):
            self.hang(angles, root)
            self.speed, self.clock = 0.0, t
        else:
            self._carried(place, gone, t, now)
        self.last, self.was, self.place = (MOVED, t), now, place

    def hung(self, angles, root):
        """The garments as they hang on the robot still at `angles`, hung anew only where the still before was another."""
        pose = (tuple(sorted((joint, float(deg)) for joint, deg in angles.items())),
                () if root is None else tuple(float(value) for row in root[1] for value in row))
        if self.last != (HUNG, pose):
            self.hang(angles, root)
            self.last = HUNG, pose

    def laid(self, laid, pelvis):
        """`laid` (places, facings) of the body's corners, in place: its clothes' as they hang about `pelvis`, the jeans under the
        tee."""
        (places, facings), sewn = laid, self.body.sewn
        tee, jeans = (drawn.skins.laid(garment.corners(), clear.off(*stands))
                      for garment, drawn, clear, stands in zip(self.garments, sewn.drawn, sewn.clear, self.stands))
        for skin, (shares, fuller), span in zip((tee, sewn.tucked.under(tee, jeans)), self.drawn, self.spans):
            raster_cloth.drawn(shares, fuller, skin, pelvis, places[span], facings[span])
        return laid

    def apart(self, laid):
        """Each garment of the body's corners `laid` as a mesh of its own: (places, facings, uv, materials, triangles)."""
        return [(*(each[span] for each in (*laid, self.body.uv, self.body.materials)), triangles) for span, triangles in zip(self.spans, self.triangles)]


@functools.lru_cache(maxsize=None)
def on(body):
    """The `Worn` of the drawn `body`, hung where it is first asked for and kept with it: a drawing's one."""
    return Worn(body)


def worn(body, laid, stood, t, travel):
    """`laid` (places, facings: a pose of `body`'s) with its clothes as they hang at the world's time `t`, in place; at no
    time as they hang on a robot that stands still so. `stood` (angles, root, frames) is the pose."""
    clothes, (angles, root, frames) = on(body), stood
    if t is None:
        clothes.hung(angles, root)
    else:
        clothes.moved(angles, root, frames, float(t), travel)
    pelvis = frames[clothes.index['pelvis']][1]
    return clothes.laid(laid, pelvis - (0.0, body.floor(frames) if root is None else 0.0, 0.0))
