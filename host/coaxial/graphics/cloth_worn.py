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

from coaxial.graphics import cloth_drawn, cloth_jeans, cloth_shells, cloth_tee, cloth_world, clothed
from coaxial.graphics.cloth_cut import numpy
from coaxial.graphics.hoses import GAP_S
from coaxial.graphics.shapes import turn_about
from machine.body import figure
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
#: How far ahead along its way a limb is laid, steps: a contact gives by about what a limb moves in one.
LEAD = 1.0
#: The most a push may be, m/s: the pelvis of a robot set down elsewhere has not been thrown there.
PUSH_M_S = 1.5
#: What of the mechanism is drawn under the clothes, m: how far in from a sleeve's end an arm and from a trouser leg's a shin - a
#: hem is drawn up 150 mm sat down -; the waist, from so high in the pelvis's frame to so high in the torso's: a squat bares it.
SEEN_M = {'_upper_arm': 0.05, '_shank': 0.18, 'pelvis': -0.02, 'torso': 0.14}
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
    """The corners of `garment` once its robot's arms are let down from the cut's pose to `placed` and it hangs still."""
    count = cloth_world.steps(HUNG_S[0])
    was = garment.frames(_spread(placed, cut.spread))
    for k in range(count):
        share = _soft((k + 1.0) / count)
        now = garment.frames(_spread(placed, cut.spread * (1.0 - share)))
        garment.stepped(was, now, (1.0,))
        was = now
    garment.stepped(was, was, (1.0,) * cloth_world.steps(HUNG_S[1]))
    return garment.corners()


def _soft(share):
    """`share` of a move begun and ended at rest."""
    return share * share * (3.0 - 2.0 * share)


class Sewn:

    """The robot's garments as they are made, plain arrays: `cuts`, `shells`, `cut_at` each one's frames as cut, `hung` its
    corners at rest, `drawn` how it is drawn, `under` the jeans' corners held under the tee, `parts` the garments as the
    body's parts ('like_' and a segment), `of` {part: (garment, its corners' numbers among the drawn)}."""

    def __init__(self, parts, pose_fn):
        built = cloth_shells.Built(parts, pose_fn)
        self.shells = cloth_shells.shells(built)
        self.cuts = [cloth_tee.tee(built, self.shells), cloth_jeans.jeans(built, self.shells)]
        self.cut_at = [_spread(built.placed, cut.spread) for cut in self.cuts]
        self.hung = [_hung(cloth_world.Garment(cut, self.shells, at), cut, built.placed)
                     for cut, at in zip(self.cuts, self.cut_at)]
        self.drawn = [cloth_drawn.Drawn(cut) for cut in self.cuts]
        self.rest = {seg: built.placed[seg] for garment in cloth_world.MEETS.values() for seg in garment}
        tee, jeans = (drawn.laid(corners) for drawn, corners in zip(self.drawn, self.hung))
        self.under = cloth_drawn.tucked(self.drawn[1], self.drawn[0], (jeans, tee))
        raster_cloth.under(self.under, cloth_drawn.GAP_M, *tee, jeans[0])
        self.parts, self.of = [], {}
        for number, (drawn, (places, _facings)) in enumerate(zip(self.drawn, (tee, jeans))):
            self._parted(number, drawn, places, built.placed)

    def _parted(self, number, drawn, places, placed):
        """The garment `number` cut into the body's parts, a segment's each, its corners `places` in that segment's frame."""
        np = numpy()
        for seg in np.unique(drawn.parts).tolist():
            triangles = drawn.triangles[drawn.parts == seg]
            used, index = np.unique(triangles, return_inverse=True)
            turn, spot = placed[seg]
            uv = np.stack([self._share(seg, places[used], placed), np.ones(len(used))], 1)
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
        ends = {seg: row for row, seg in cut.hoops if seg.endswith(limb)}          # the last of a limb's rows is its end
        for seg, row in ends.items():
            turn, spot = sewn.rest[seg]
            out[seg] = (-far, float(((corners[row] - spot) @ turn)[:, 1].max()) + SEEN_M[limb])
    return out


def dressed(parts, pose_fn):
    """(`Sewn`, the parts): the built robot's `parts`, bare, in a tee and jeans cut to it: what they always cover is not drawn,
    a part that holds or poses another kept with nothing of its own."""
    np = numpy()
    sewn = Sewn(parts, pose_fn)
    over = {seg[0]: seg[1] for seg in figure.SEGMENTS}
    turned = {joint: seg[0] for seg in figure.SEGMENTS for joint, *_rest in seg[2]}
    up, shown, out = {part[0]: part[1] for part in parts}, _shown(sewn), []
    placed, frames = clothed.at_rest(parts, pose_fn=pose_fn)
    for part, frame in zip(parts, frames):
        corners, triangles, uv, inks = part[5]
        seg = clothed.rides(part, over, turned, up) if len(triangles) else None
        if seg in shown and frame is not None:
            turn, spot = placed[seg]
            height = ((corners @ frame[0].T + frame[1] - spot) @ turn)[:, 1]
            seen = (height > shown[seg][0]) & (height < shown[seg][1])
            used, index = np.unique(triangles[seen[triangles].any(axis=1)], return_inverse=True)
            part = (*part[:5], (corners[used], index.reshape(-1, 3), uv[used], inks[used]))
        if len(part[5][1]) or clothed.holds(part):
            out.append(part)
    return sewn, out + [(name, seg, (), offset, 0.0, mesh) for name, seg, offset, mesh in sewn.parts]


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
        self.weaves: list[Any] = []       # a garment's sums in the body's own order of corners, and where among the body's they lie
        self.spans: list[Any] = []
        order = []
        for number, drawn in enumerate(sewn.drawn):
            own = [(names.index(name), used) for name, (of, used) in sewn.of.items() if of == number]
            assert [k for k, _used in own] == list(range(own[0][0], own[0][0] + len(own))), 'a garment\'s parts lie apart'
            order.append(np.concatenate([used for _k, used in own]))
            self.weaves.append(cloth_drawn.as_rows(drawn.weave[order[-1]]))
            self.spans.append(slice(body.spans[own[0][0]][0], body.spans[own[-1][0]][1]))
        self.under = _reordered(sewn.under, order[1], order[0])
        self.t: Any = None                # the time of the frame before, its robot's frames, where its pelvis stood and its speed
        self.was: Any = None
        self.place: Any = 0.0
        self.speed: Any = 0.0
        self.clock: float = 0.0           # how far the garments' worlds have come
        self.still: Any = None            # the pose of the still last hung

    def about(self, frames):
        """([a garment's frames], the pelvis's place) of the body's `frames`, about its pelvis."""
        placed, spot = {seg: frames[k] for seg, k in self.index.items()}, frames[self.index['pelvis']][1]
        return [garment.frames(placed, spot) for garment in self.garments], spot

    def each(self, moves):
        """Each garment's world stepped as its move of `moves` (from, to, shares) says, side by side."""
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
            self.each([(end, to, (1.0,)) for end, to in zip(ends, now)])
            ends = now
        self.each([(end, end, (1.0,) * cloth_world.steps(STILL_S)) for end in ends])

    def moved(self, angles, root, frames, t, travel):
        """The garments stepped to the robot's `frames` at the world's time `t`, drawn `travel` (x, z) off where it stands."""
        now, spot = self.about(frames)
        place = spot + (travel[0], 0.0, travel[1])
        was = t + 1.0 if self.t is None else float(self.t)
        gone = t - was
        if gone == 0.0:
            return
        if not 0.0 < gone <= GAP_S or not all(garment.whole() for garment in self.garments):
            self.hang(angles, root)
            self.speed, self.clock = 0.0, t
        else:
            speed = (place - self.place) / gone
            push = self.speed - speed
            if math.hypot(*push) < PUSH_M_S:
                for garment in self.garments:
                    garment.pushed(push)
            count = min(MOST, int((t - self.clock) / cloth_world.STEP_S + 1e-6))
            first = t - count * cloth_world.STEP_S if count == MOST else self.clock
            shares = [(first + (k + 1.0 + LEAD) * cloth_world.STEP_S - was) / gone for k in range(count)]
            if count:
                self.each([(start, end, shares) for start, end in zip(self.was, now)])
            self.speed, self.clock = speed, first + count * cloth_world.STEP_S
        self.t, self.was, self.place, self.still = t, now, place, None

    def hung(self, angles, root):
        """The garments as they hang on the robot still at `angles`, hung anew only where the still before was another."""
        pose = (tuple(sorted((joint, float(deg)) for joint, deg in angles.items())),
                () if root is None else tuple(float(value) for row in root[1] for value in row))
        if pose != self.still:
            self.hang(angles, root)
            self.t, self.still = None, pose

    def laid(self, laid, pelvis):
        """`laid` (places, facings) of the body's corners, in place: its clothes' as they hang about `pelvis`, the jeans under the
        tee."""
        (places, facings), (tee, jeans) = laid, self.spans
        for garment, weave, span in zip(self.garments, self.weaves, self.spans):
            raster_cloth.woven(weave, garment.corners(), garment.cut.triangles, cloth_drawn.FULLER_M, pelvis,
                               places[span], facings[span])
        raster_cloth.under(self.under, cloth_drawn.GAP_M, places[tee], facings[tee], places[jeans])
        return laid


def _reordered(under, jeans, tee):
    """`under` (the jeans' corners, the tee's each lies under), the drawn corners' numbers, as places in the orders `jeans` and
    `tee` those are laid in: a corner two parts share is held in both."""
    np = numpy()
    over = np.full(int(jeans.max()) + 1, -1)
    over[under[0]] = under[1]
    first = np.empty(int(tee.max()) + 1, int)
    first[tee] = np.arange(len(tee))
    held = np.flatnonzero(over[jeans] >= 0)
    return held.astype(np.int32), first[over[jeans[held]]].astype(np.int32)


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
