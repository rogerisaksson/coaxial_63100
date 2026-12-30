"""The robot's build as made: its tubes, guards and shells, what they hold, where its drives sit.

    build.SHELLS = 1.0        # the robot's segments as built (`machine.body.mjcf`, `figure.com`); 0 a woman's
    build.segments()          # {segment: (kg, centre, (ixx, iyy, izz, ixy, ixz, iyz))}, its frame
    build.mass()              # the robot's weight as built, kg
    build.riders()            # {segment: [(joint, kg, where, (ixx, iyy, izz))]}: the drives on it

A segment is built of its chassis (`structural.chassis`: its bones' and its frames' tubes), its printed frame's
pieces where the build has them weighed (PRINTS) and the guards over them (`guards.pieces`). A shell, a laminate WALL_M thick, closes only the robot's capsules no tube
frames (`figure.BODY`: its head's, its hands') - each capsule a thin cylinder and two caps - and its soles'
boxes (`figure.CONTACTS`); what a segment holds besides (HOLDS) is a point; a drive's assembly a cylinder of
its size about its joint's axis.
"""
import math

from machine.body import drives, guards, mechatronics, skeleton, structural
from machine.body.figure import BODY, SCALE, SEGMENTS, STAGES, contacts as undersides

#: The robot's body as made or as a woman's (de Leva's shares of `figure.MASS_KG`), 1 or 0.
SHELLS = 1.0
#: Whether a drive on a gimbal's stage (`drives.mount`: the hip's roll M, its pitch L) rides it,
#: turning with the leg's yaw and roll, or the segment that stage hangs from: 0.7 kg, 8 % more yaw.
STAGED = 1.0

#: The robot's build's (`mechatronics.robot`): its shells, what its segments hold, its limbs' quick-releases.
_BUILT = mechatronics.robot()

#: The laminate (its `[shell]`): its wall, m, and density, kg/m^3.
WALL_M, CF_KG_M3 = float(_BUILT['shell']['wall_m']), float(_BUILT['shell']['kg_m3'])

#: What a segment holds besides its shell and its drives (its `[holds]` and `[pack]`), (kg, where in its frame, m):
#: each where at the robot's figure's SCALE, its kg as it is; each battery pack synthesized from its cell count and
#: case.
_PACK = _BUILT.get('pack', {})
_PACK_KG = (round(_PACK['series'] * _PACK['parallel'] * _PACK['cell_kg'] + _PACK.get('case_kg', 0.0), 4)
            if 'cell_kg' in _PACK else 0.0)
_PACK_HOLDS = tuple((_PACK_KG, tuple(SCALE * float(m) for m in at)) for at in _PACK.get('mounts', ()))
HOLDS = {segment: tuple((float(kg), tuple(SCALE * float(m) for m in at)) for kg, *at in held)
         for segment, held in _BUILT['holds'].items()}
if _PACK_HOLDS:
    HOLDS['torso'] = _PACK_HOLDS + HOLDS.get('torso', ())
#: The ankle's leaf's own weight on the shank (its `[leaf]`'s `hold`): a laminate's; a printed cartridge's (its
#: `material` a print's) is weighed with the frame's other prints (PRINTS).
_LEAF = _BUILT.get('leaf', {})
if 'hold' in _LEAF and 'material' not in _LEAF:
    HOLDS['shank'] = HOLDS.get('shank', ()) + ((float(_LEAF['hold'][0]), tuple(SCALE * float(m) for m in _LEAF['hold'][1:])),)

#: Walking the robot drew 691 W at 0.76 m/s (work 197, copper 424, its boards 70) and 439 at 0.48 (96,
#: 273, 70): 253 Wh a km either way - on the two packs' 972 Wh used (90 %) 3.8 km, on one 1.9;
#: lying limp its 25 boards' 35 W, 28 h (the build before the gimbal hip).

#: The build's printed frame's pieces by the link each rides (`machine/body/prints/<build>.toml`, weighed off its
#: sketches by `tools/render/weighed.py`): [(kg, centre, 3x3 inertia about it)], that link's frame, a piece a side
#: on the right its left's mirror; a build without the file has none.
PRINTS: dict = {}
for _row in mechatronics.print_table().values():
    for _s in (1.0, -1.0)[:int(_row['sides'])]:
        (_x, _y, _z), (_xx, _yy, _zz, _xy, _xz, _yz) = _row['at'], _row['inertia']
        PRINTS.setdefault(_row['on'] if _s > 0.0 else _row['on'].replace('left_', 'right_', 1), []).append(
            (float(_row['kg']), (_s * _x, _y, _z), [[_xx, _s * _xy, _s * _xz], [_s * _xy, _yy, _yz], [_s * _xz, _yz, _zz]]))

#: Each limb's quick-release by its segment (its `[releases]`): its centre down the segment m, radius, length,
#: kg - none where the build tells it false.
RELEASES = {segment: (SCALE * row[0], SCALE * row[1], SCALE * row[2], float(row[3])) for segment, row in _BUILT['releases'].items() if row}


def _part(name):
    return name.split('_', 1)[1] if name.startswith(('left_', 'right_')) else name


def _seat(joint, k, name, parent, offset):
    """(the segment or stage, where in its frame) the `k`-th joint of the segment `name` has its drive: where
    `drives.mount` says, else on its axis - the first's on the `parent` at `offset`, a later one's at the segment's own."""
    where = drives.mount(joint)
    if where is None:
        return (parent, tuple(offset)) if k == 0 and parent is not None else (name, (0.0, 0.0, 0.0))
    rides, at = where[0], tuple(where[1])
    if rides in STAGES and not STAGED:
        hung = next(s for s in SEGMENTS if rides in [j for j, *_ in s[2]])
        rides, at = hung[1], tuple(a + o for a, o in zip(at, hung[3]))
    return rides, at


def riders():
    """{segment: [(joint, kg, where in its frame, its inertia's diagonal)]}: each drive's assembly
    where it sits - mounted where `drives.mount` says, else on its joint's axis, a segment's first
    joint's on the parent at the segment's place, a later one's at the segment's own - a cylinder
    of its size's diameter and length about that axis -, and its board (`drives.board`), a disc,
    with it or apart; one on a stage on what that hangs from unless STAGED."""
    out = {}
    for name, parent, joints, offset, *_ in SEGMENTS:
        for k, (joint, axis, _sign) in enumerate(joints):
            if drives.passive(joint):
                continue
            size, (rides, at) = drives.of(joint)[1], _seat(joint, k, name, parent, offset)
            kg, long = drives.mass(joint), drives.length(joint)
            about = kg * size.diameter ** 2 / 8.0
            across = kg * (3.0 * size.diameter ** 2 / 4.0 + long ** 2) / 12.0
            inertia = tuple(about if a == axis else across for a in 'xyz')
            out.setdefault(rides, []).append((joint, kg, at, inertia))
            board, place, b_kg, radius, faces = (drives.board(joint) or (rides, at) + size.board
                                                 + (axis,))
            flat = b_kg * radius ** 2 / 4.0
            out.setdefault(board, []).append((joint + '_board', b_kg, place, tuple(
                2.0 * flat if a == faces else flat for a in 'xyz')))
    return out


def _shells(part):
    """[(kg, centre, 3x3 inertia about it)] of `part`'s shell pieces: over its capsules where no tube
    frames it (`skeleton.HUNG`, `skeleton.TRUNK`), and its soles' boxes."""
    out = []
    for p, r, top, end in BODY:
        if p != part or part in skeleton.HUNG or part in skeleton.TRUNK:
            continue
        length = math.dist(top, end)
        mid = tuple((a + b) / 2.0 for a, b in zip(top, end))
        axis = (tuple((b - a) / length for a, b in zip(top, end)) if length > 1e-9
                else (0.0, 1.0, 0.0))
        tube, caps = (2.0 * math.pi * r * length * WALL_M * CF_KG_M3,
                      4.0 * math.pi * r * r * WALL_M * CF_KG_M3)
        along = tube * r * r + caps * 2.0 / 3.0 * r * r
        across = (tube * (r * r / 2.0 + length * length / 12.0)
                  + caps * (2.0 / 3.0 * r * r + length * length / 4.0))
        out.append((tube + caps, mid, [[across + (along - across) * axis[i] * axis[j]
                                        if i == j else (along - across) * axis[i] * axis[j]
                                        for j in range(3)] for i in range(3)]))
    for p, shape, size, at in undersides():
        if p == part and shape == 'box':
            x, y, z = (2.0 * h for h in size)
            kg = 2.0 * (x * y + y * z + x * z) * WALL_M * CF_KG_M3
            out.append((kg, tuple(at), [[kg * (y * y + z * z) / 6.0, 0.0, 0.0],
                                        [0.0, kg * (x * x + z * z) / 6.0, 0.0],
                                        [0.0, 0.0, kg * (x * x + y * y) / 6.0]]))
    return out


def segments(empty=()):
    """{segment: (kg, centre, (ixx, iyy, izz, ixy, ixz, iyz) about it)}, each in its own frame: its
    chassis, its guards, its shell, what it holds and the drives on it, and each stage a drive rides -
    laid once a wall and a drives' layout (`figure.com` asks every pass). The parts `empty` without what they hold."""
    key = (WALL_M, CF_KG_M3, tuple(sorted(drives.WAYS.items())), tuple(drives.JOINTS.items()),
           STAGED, tuple(empty))
    if key not in _LAID:
        _LAID[key] = _segments(empty)
    return _LAID[key]


_LAID = {}


def _pieces(name, framed, on, empty):
    """[(kg, where, 3x3 inertia about it)] of what the segment or stage `name` is: its shells, its frame `framed`, its
    guards, what it holds but where its part is `empty`, its release, and the drives and boards `on` it."""
    pieces = _shells(_part(name)) + framed + guards.pieces(name)
    side = -1.0 if name.startswith('right_') else 1.0                                             # a side's own is told of the left one
    pieces += [(kg, (side * x, y, z), [[0.0] * 3 for _ in range(3)]) for kg, (x, y, z) in HOLDS.get(_part(name), ()) if _part(name) not in empty]
    pieces += [(kg, (0.0, y, 0.0), [[0.0] * 3 for _ in range(3)])
               for y, _r, _l, kg in ([RELEASES[_part(name)]] if _part(name) in RELEASES else [])]
    return pieces + [(kg, at, [[i[k] if k == j else 0.0 for j in range(3)] for k in range(3)])
                     for _joint, kg, at, i in on]


def _summed(pieces):
    """(kg, centre, inertia about it, the diagonal then xy, xz, yz) of `pieces` taken as one."""
    kg = sum(p[0] for p in pieces)
    centre = tuple(sum(p[0] * p[1][k] for p in pieces) / kg for k in range(3))
    tensor = [[0.0] * 3 for _ in range(3)]
    for m, at, own in pieces:
        d = [at[k] - centre[k] for k in range(3)]
        dd = sum(v * v for v in d)
        for i in range(3):
            for j in range(3):
                tensor[i][j] += own[i][j] + m * ((dd if i == j else 0.0) - d[i] * d[j])
    return kg, centre, (tensor[0][0], tensor[1][1], tensor[2][2], tensor[0][1], tensor[0][2], tensor[1][2])


def _segments(empty):
    on = riders()
    names = [seg[0] for seg in SEGMENTS]
    laid = names + [k for k in on if k not in names]
    # A stage a drive rides (`drives.mount`) its drives' and its chassis' alone, in its own frame; a stage
    # none rides is its segment's.
    owner, framed = {j: seg[0] for seg in SEGMENTS for j, _a, _s in seg[2]}, {}
    for body, kg, at, own in structural.chassis() + [(body,) + piece for body, pieces in PRINTS.items() for piece in pieces]:
        framed.setdefault(body if body in laid else owner[body], []).append((kg, at, own))
    return {name: _summed(_pieces(name, framed.get(name, []), on.get(name, ()), empty)) for name in laid}


def mass():
    """The robot's weight as built, kg."""
    return sum(kg for kg, _c, _i in segments().values())
