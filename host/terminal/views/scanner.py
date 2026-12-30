"""Vision and object affordance scanner for the robot's stereo eyes and local Ollama model.

    scanner = VisionScanner()
    detected = scanner.scan(now, look)
    shown = scanner.seen(now)                  # what the robot's eyes' view holds, for its vision's panel
    cells = docked_vision(scanner, now, width, height)

Names what the robot's stereo visual field holds by its class (`machine.eyes.classes`: a wall, a window, a
door, a chair, a table, a bed, stairs, a slope) using local Ollama inference when available or deterministic spatial geometry, and compiles
affordance interaction shortcuts displayed beneath the robot's picture-in-picture viewport inset.
"""
import math
import threading
from contextlib import suppress

from machine.world import room
from machine.eyes import stereo, voxels, wholes
from terminal.views import scanner_plates


#: What F says by a support the robot sees (`gym.offers`): its verb, and the verb's name.
AFFORDANCES = {'chair': ('sit_chair', 'sit'), 'armchair': ('sit_chair', 'sit'),
               'stool': ('sit_chair', 'sit'), 'bench': ('sit_chair', 'sit'), 'sofa': ('sit_chair', 'sit'),
               'bed': ('lie_bed', 'lie down'), 'mattress': ('lie_floor', 'lie down'),
               'door': ('exit_door', 'go out')}
#: A box's turn where a thing has none: the robot's map's are upright. The robot's sight's reach, m. The
#: robot's vision's panel holds its eyes' view about its heading alone - ACROSS rad either
#: side (`stereo.FOVY_DEG` high, W / H as wide), out to its map's reach (`voxels.FAR_M`): held to the
#: page's own view's heading, 75 deg and anything of use within 1.2 m wherever, it named what no look of the
#: robot's own had shown.
UPRIGHT, SIGHT_M = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), 8.0
ACROSS = math.atan(math.tan(math.radians(stereo.FOVY_DEG / 2.0)) * stereo.W / stereo.H)
#: With no reach asked: a thing of use this near is named wherever it stands, m; another within this of a cone's middle,
#: deg, and no farther behind the robot than this, m.
USE_NEAR_M, CONE_HALF_DEG, BEHIND_M = 1.2, 75.0, 0.4
#: A remembered thing is gone where a seen one stands on it: one of no use this near across and no more than this over
#: its top, m, one of use this near, m; one seen again is the remembered of its verb this near, m.
OVER_M, OVER_UP_M, OVER_USE_M, SAME_M = 0.35, 0.15, 0.45, 0.55
#: How near a thing of use is told before all others, m.
FIRST_M = 3.4

_PROP_RULES = {
    'bed': lambda py, _sx, _sz, sc: 'mattress' if (py < 0.5 * room.BED[1] or sc == 'mattress') else 'bed',
    'stairs': lambda py, _sx, _sz, sc: 'stairs_down' if (py < 0.0 or sc == 'stairs_down') else 'stairs',
    'slope': lambda py, _sx, _sz, sc: (sc if sc in ('slope_down', 'cross_slope', 'asphalt')
                                       else ('slope_down' if py < -room.THICK else 'slope')),
}


def _in_cone(dx, dz, dist, kind, reach, cones):
    if reach is not None or (kind in AFFORDANCES and dist < USE_NEAR_M):
        return True
    return any(abs((math.atan2(dx, dz) - a + math.pi) % math.tau - math.pi) < math.radians(CONE_HALF_DEG)
               and (dx * math.sin(a) + dz * math.cos(a)) > -BEHIND_M for a in cones)


#: The states whose scans are kept: the frame's and the one its drawing shows (a frame or more behind, its boxes'):
#: one kept, the two asked in turn each frame emptied it, and the robot's things were scanned 6 times a frame.
SNAPS = 2


def _snap_key(now):
    src = now.get('things') or now.get('props')
    return (id(now), now.get('t'), now.get('scenario'), now.get('epoch'),
            tuple(now.get('where') or ()), now.get('heading'),
            id(src), len(src) if isinstance(src, (tuple, list)) else 0)


class VisionScanner:

    """Stereo camera vision scanner with local Ollama model integration; what the robot has told apart
    since its scene was laid kept (`identified`)."""

    def __init__(self):
        #: The local model's name asked once, by a thread of its own (`_check_ollama`): [the name, or None] once it is known.
        self._model: list | None = None
        self._laid, self._last_t, self._known, self._places, self._remembered = None, None, set(), [], []
        self._snaps, self._snap_refs, self._scans = [], {}, {}
        #: What `identified` told last: (the state, its things, what it is kept by, the things told), None before the first.
        self._told = None

    def warm(self):
        """Start the Ollama model probe ahead of the live render loop so imports never stall frame 1."""
        self._check_ollama()

    def model_name(self):
        """Return the name of the local Ollama model if connected, else 'local/stereo'."""
        self._check_ollama()
        return next(iter(self._model or ()), None) or 'stereo (sight)'

    def _check_ollama(self):
        if self._model is not None:
            return
        told = self._model = []

        def _probe():
            with suppress(Exception):
                from coaxial_ollama import decide
                told.append(decide.available(timeout=0.35))

        threading.Thread(target=_probe, daemon=True).start()

    def identified(self, now):
        """What the robot's eyes' view has shown (`seen`, or all stereo registry slots under `now['eyes']`)
        since its scene was laid - its scenario, the robot's epoch -, wherever the robot stands now within
        SIGHT_M, nearest first: a thing once seen is known and kept across transient stereo occlusions."""
        eyes = bool(now and now.get('eyes'))
        self._relaid(now, eyes)
        snap, src = (_snap_key(now), now.get('things') or now.get('props')) if now else (None, None)
        last = self._told
        if snap is not None and last is not None and last[0] is now and last[1] is src and last[2] == self._kept(snap):
            return list(last[3])
        all_near = self.scan(now, reach=SIGHT_M)
        has_things = eyes and bool(now.get('things'))
        out = self._told_apart(all_near if has_things else self.seen(now), all_near)
        if eyes and (has_things or self._remembered):
            out = self._with_remembered(now, out, all_near)
        self._told = now, src, self._kept(snap), out
        return list(out)

    def _told_apart(self, shown, all_near):
        """Those of `all_near` the robot knows, by their slots or where they stand, the things `shown` now known too."""
        for d in shown:
            self._known |= d.get('slots', {d['index']})
            if not _met(d, self._places):
                self._places.append((d['kind'], *_footprint(d)))
        out = []
        for d in all_near:
            slots = d.get('slots', {d['index']})
            if slots & self._known or _met(d, self._places):
                self._known |= slots
                out.append(d)
        return out

    def _relaid(self, now, eyes):
        """What the robot has told apart let go where its scene was laid anew, or its clock went back."""
        laid = (now.get('scenario'), now.get('epoch'), eyes) if now else None
        t = now.get('t') if now else None
        if laid != self._laid or (t is not None and self._last_t is not None and t < self._last_t):
            self._laid, self._known, self._places, self._remembered = laid, set(), [], []
            self._told = None
        self._last_t = t

    def _kept(self, snap):
        """What `identified` is kept by: the state's `snap`, how much the robot has told apart."""
        return snap, len(self._known), len(self._places), len(self._remembered)

    def _recalled(self, d):
        """The place among those remembered of the thing `d` seen again: of its verb, the nearest within SAME_M."""
        verb = d['affordances'][0][0]
        hits = [(math.hypot(d['pos'][0] - r['pos'][0], d['pos'][2] - r['pos'][2]), k)
                for k, r in enumerate(self._remembered) if r['affordances'][0][0] == verb]
        return min((h for h in hits if h[0] <= SAME_M), default=(None, None))[1]

    def _with_remembered(self, now, out, all_near):
        """Keep confirmed stereo affordance objects across transient occlusions or slot renumbering, retiring
        any entry whose slot or footprint is superseded by a non-affordance or different affordance class."""
        self._remembered = [r for r in self._remembered if not _superseded(r, all_near)]
        matched, told = {}, []
        for d in out:
            k = self._recalled(d) if d.get('affordances') else None
            if k is not None:
                prev = self._remembered[k]
                kind = 'chair' if (prev['kind'] == 'chair' and d['kind'] == 'stool') else d['kind']
                d = _joined(prev, d, kind) if k in matched else dict(d, kind=kind, label='%s (%.1fm)' % (kind, d['dist']))
                self._remembered[k] = d
            elif d.get('affordances'):
                k = len(self._remembered)
                self._remembered.append(dict(d))
            if k in matched:
                told[matched[k]] = d
                continue
            if k is not None:
                matched[k] = len(told)
            told.append(d)
        out = [dict(d) for d in told]
        extra = self._unseen(now, matched)
        return sorted(out + extra, key=_told_first) if extra else out

    def _unseen(self, now, matched):
        """The things remembered but those `matched`, within sight's reach of where the robot stands, none `shown`."""
        where, out = now.get('where') or (0.0, 0.0, 0.0), []
        gx, gz = float(where[0]), float(where[2])
        for k, r in enumerate(self._remembered):
            dist = math.hypot(r['near'][0] - gx, r['near'][2] - gz)
            if k not in matched and dist <= SIGHT_M:
                out.append(dict(r, dist=dist, label='%s (%.1fm)' % (r['kind'], dist), shown=False))
        return out

    def seen(self, now):
        """What the robot's eyes' view holds (`scan`'s within FAR_M, ACROSS of its heading): its vision's
        panel."""
        heading = float((now or {}).get('heading') or 0.0)
        return [d for d in self.scan(now, reach=voxels.FAR_M)
                if d.get('shown') or abs(math.remainder(
                    math.atan2(d['near'][0] - now['where'][0], d['near'][2] - now['where'][2]) - heading,
                    math.tau)) <= ACROSS]

    def _snapped(self, now, snap):
        """The scans kept (SNAPS states') but those of a state `snap` laid anew."""
        src = now.get('things') or now.get('props')
        ref = self._snap_refs.get(snap)
        if snap in self._snaps and ref is not None and ref[0] is now and ref[1] is src:
            return
        if snap in self._snaps:
            self._scans = {key: got for key, got in self._scans.items() if key[0] != snap}
        else:
            self._snaps = (self._snaps + [snap])[-SNAPS:]
            self._scans = {key: got for key, got in self._scans.items() if key[0] in self._snaps}
        self._snap_refs = {k: v for k, v in self._snap_refs.items() if k in self._snaps}
        self._snap_refs[snap] = (now, src)

    def scan(self, now, look=None, reach=None):
        """The robot's things in its sight, one a thing of its pieces - the robot's registry's, by what
        each is and the one thing each is of as its worker read them (`now['named']`, `now['groups']`,
        `wholes.read`), else the props by theirs, a scenario's variants by its rules (`_PROP_RULES`), a piece of
        furniture's and what the robot cannot tell none; and each building it is outside of, its index
        from -1 down -: within 75 deg of the robot's heading or the heading the view looks along (`look`, rad),
        SIGHT_M, or with `reach` every one that near, nearest first; a thing's distance and kind its nearest
        piece's, that piece's place `near`, the box round its pieces its `pos` and `extent` (half sizes along the
        world's axes), its lowest slot - a prop's place in the robot's state's - its `index`."""
        if not now:
            return []
        snap = _snap_key(now)
        self._snapped(now, snap)
        cached = self._scans.get((snap, look, reach))
        if cached is not None:
            return list(cached)
        things = list(now.get('things') or ())
        props = things or (now.get('props') or ())
        named, groups, built = ((now.get('named') or (), now.get('groups') or (), now.get('buildings') or ())
                                if things else wholes.read(props))
        where = now.get('where', (0.0, 0.0, 0.0))
        cones = [float(now.get('heading') or 0.0)] + ([look] if look is not None else [])
        sight_ = (where[0], where[2], reach, cones)
        found: list[dict] = [_one(ds, str(now.get('scenario', ''))) for ds in _pieces(
            props, named, groups, sight_, seen=bool(things)).values()] + _buildings(built, sight_)
        found.sort(key=_told_first)
        self._scans[(snap, look, reach)] = found
        return list(found)


def _told_first(thing):
    """What ranks a thing: those of use and near first, then the nearest."""
    return not bool(thing['affordances'] and thing['dist'] < FIRST_M), thing['dist']


def _superseded(r, near):
    """Whether one of the things `near` of another verb than the remembered `r`'s has its slot or stands on it."""
    verb, slots = r['affordances'][0][0], r.get('slots', frozenset())
    for n in near:
        n_verb = n['affordances'][0][0] if n.get('affordances') else None
        if n_verb == verb:
            continue
        if slots & n.get('slots', frozenset()):
            return True
        gap = math.hypot(r['pos'][0] - n['pos'][0], r['pos'][2] - n['pos'][2])
        if gap <= OVER_USE_M if n_verb is not None else (
                gap <= OVER_M and r['pos'][1] <= n['pos'][1] + n['extent'][1] + OVER_UP_M):
            return True
    return False


def _joined(prev, d, kind):
    """The thing `d` of `kind` and `prev`, the same one's other half: the box round the two, the nearer's distance."""
    lo = [min(prev['pos'][i] - prev['extent'][i], d['pos'][i] - d['extent'][i]) for i in range(3)]
    hi = [max(prev['pos'][i] + prev['extent'][i], d['pos'][i] + d['extent'][i]) for i in range(3)]
    dist = min(prev['dist'], d['dist'])
    return dict(d, kind=kind, pos=tuple(0.5 * (a + b) for a, b in zip(lo, hi)),
                extent=tuple(0.5 * (b - a) for a, b in zip(lo, hi)), dist=dist,
                near=prev['near'] if prev['dist'] <= d['dist'] else d['near'],
                slots=prev.get('slots', frozenset()) | d.get('slots', frozenset()), label='%s (%.1fm)' % (kind, dist))


def _pieces(props, named, groups, sight_, *, seen):
    """{the thing a prop is of: [its pieces]} of `props` in `sight_` (the robot's x and z, the reach or None, its cones),
    by what each is (`named`) and the thing it is of (`groups`); `seen` the robot's own eyes' registry: one its eyes'
    frame shows now is told wherever it stands."""
    out, (gx, gz, reach, cones) = {}, sight_
    frustum = seen and _framed(props)
    for at, prop in enumerate(props):
        if not isinstance(prop, (tuple, list)) or len(prop) < 3 or len(prop[1]) < 3:
            continue
        kind = named[at] if at < len(named) else None
        pos = tuple(map(float, prop[1][:3]))
        dx, dz = pos[0] - gx, pos[2] - gz
        dist = math.hypot(dx, dz)
        shown = frustum and len(prop) > 6 and float(prop[6]) == 0.0
        if kind is not None and dist <= (reach or SIGHT_M) and (shown or _in_cone(dx, dz, dist, kind, reach, cones)):
            out.setdefault(groups[at] if at < len(groups) else at, []).append(
                _piece(prop, at, pos, kind=kind, dist=dist, shown=shown, seen=seen))
    return out


def _framed(props):
    """Whether the robot's registry tells of its things when its eyes' frame last held each: one not now."""
    return any(isinstance(p, (tuple, list)) and len(p) > 6 and float(p[6]) > 0.0 for p in props)


def _piece(prop, at, pos, *, kind, dist, shown, seen):
    """One piece of a thing: the prop at its place `at`, its slot the robot's eyes' where `seen`, its half sizes along the
    world's axes as it is turned."""
    sz = prop[2] if hasattr(prop[2], '__len__') and len(prop[2]) >= 3 else (0.0, 0.0, 0.0)
    turn = prop[3] if len(prop) > 3 else UPRIGHT
    return {'kind': kind, 'index': prop[4] if seen and len(prop) > 4 else at, 'dist': dist, 'pos': pos,
            'extent': tuple(sum(abs(float(a)) * float(h) for a, h in zip(row, sz)) for row in turn), 'shown': shown}


def _buildings(built, sight_):
    """The buildings the robot is outside of (`now['buildings']`, `wholes.read`) in `sight_` (`_pieces`): a building's
    distance its shell's."""
    out, (gx, gz, reach, cones) = [], sight_
    for k, (kind, centre, half) in enumerate(built):
        dx, dz = float(centre[0]) - gx, float(centre[2]) - gz
        dist = math.hypot(max(abs(dx) - float(half[0]), 0.0), max(abs(dz) - float(half[2]), 0.0))
        if 0.0 < dist <= (reach or SIGHT_M) and _in_cone(dx, dz, dist, kind, reach, cones):
            out.append({'kind': kind, 'index': -1 - k, 'dist': dist, 'pos': tuple(centre), 'near': tuple(centre),
                        'extent': tuple(half), 'label': '%s (%.1fm)' % (kind, dist), 'affordances': []})
    return out


def _footprint(d):
    """((x0, z0), (x1, z1)): the thing `d`'s box over the floor."""
    return ((d['pos'][0] - d['extent'][0], d['pos'][2] - d['extent'][2]),
            (d['pos'][0] + d['extent'][0], d['pos'][2] + d['extent'][2]))


def _met(d, places):
    """Whether `d`'s footprint over the floor meets one of `places` [(kind, (x0, z0), (x1, z1))] of its kind."""
    lo, hi = _footprint(d)
    return any(k == d['kind'] and a[0] <= hi[0] and lo[0] <= b[0] and a[1] <= hi[1] and lo[1] <= b[1]
               for k, a, b in places)


def _named(raw, pos, ext, scen, pieces):
    """What a thing is whose nearest piece is a `raw`: by `_PROP_RULES` on the whole's box in the scenario `scen`, a seat
    too high to sit on a platform."""
    kind = _PROP_RULES[raw](pos[1], min(ext[0], ext[2]), max(ext[0], ext[2]), scen) if raw in _PROP_RULES else raw
    if kind not in ('chair', 'armchair', 'stool', 'bench', 'sofa'):
        return kind
    from machine.eyes import classes
    from machine.moves import seated
    seat_top = min(d['pos'][1] + d['extent'][1] for d in pieces)
    if seat_top > classes.LAP or not seated.reaches(seat_top):
        return 'platform'
    return kind


def _one(pieces, scen=''):
    """One thing of its `pieces` (`scan`'s, of one group): its nearest piece's kind (by `_PROP_RULES` on the
    whole's box), distance and label, that piece's place `near`, the box round them all its `pos` and `extent`,
    the lowest slot its `index`."""
    near = min(pieces, key=lambda d: d['dist'])
    lo = [min(d['pos'][k] - d['extent'][k] for d in pieces) for k in range(3)]
    hi = [max(d['pos'][k] + d['extent'][k] for d in pieces) for k in range(3)]
    pos = tuple(0.5 * (a + b) for a, b in zip(lo, hi))
    ext = tuple(0.5 * (b - a) for a, b in zip(lo, hi))
    kind = _named(near['kind'], pos, ext, scen, pieces)
    return dict(near, kind=kind, index=min(d['index'] for d in pieces), slots=frozenset(d['index'] for d in pieces),
                near=near['pos'], pos=pos, extent=ext, label='%s (%.1fm)' % (kind, near['dist']),
                affordances=[AFFORDANCES[kind]] if kind in AFFORDANCES else [],
                shown=any(d.get('shown') for d in pieces))


def affordance_plate(offered, top, left, width):
    """Render the framed affordance interaction plate beneath the picture-in-picture inset."""
    return scanner_plates.affordance_plate(offered, top, left, width)


def bus_plate(now, top, left, width):
    """Render the framed 10 Mbit/s RS485 Modbus RTU per-extremity SIL bus and 27-board status graphic."""
    return scanner_plates.bus_plate(now, top, left, width)


def docked_vision(scanner, now, width, height, offered=()):
    """Render the docked stereo eyes PiP, affordance plate, and 10 Mbit/s RS485 SIL bus graphic."""
    return scanner_plates.docked_vision(scanner, now, width, height, offered=offered)
