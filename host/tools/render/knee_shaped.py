"""The knee's and the ankle's prints' cases: what holds each, and what bears on it.

    c = knee_shaped.levered(name, laid, at, pushes, h, share)      # a drive's lever's: the ankles', the trunk's (`trunk_shaped`)
    way, pin, most = knee_shaped.rod_push('ankle')                 # how an ankle's rod pushes its lever's pin, and how hard, N

The stator clamp hangs from the thigh's tube bonded in its socket and bears the knee's loads in its band; the multi-clamp stands on the shank's tube and bears them on the knee's output ring, and the calf's two rods
besides; the ankle's fork bears the leg's push and those rods on the cross's pin; a lever is held by its drive and pushed by its rod. `leg_shaped` has the rooms they are told in, and their voxels.
"""
import math

from tools.render import knee_loads as kl, leg_shaped as ls, topo


def _kneed(patch, turn, corner):
    """(the knee's loads on `patch`, a unit of each about the knee's middle, in the bed's frame, the leg straight; how much of each at once): its swing
    about the knee's axis x, its twist about the thigh's line y, its lateral bending about z (`knee_loads.loads`) and its forces at the margin, each
    alone, and the instants measured as the thigh has them."""
    import numpy as np
    from machine.body import mechatronics, structural
    from tools.render import met_loads
    ld = kl.loads('knee')
    force = structural.MARGIN * np.array(mechatronics.load_table().get('knee', {'force': (0.0, ld['axial'] / structural.MARGIN, 0.0)})['force'], float)
    return _gripped(met_loads.units(patch, turn, -corner)), met_loads.rows('thigh_knee', force, (ld['swing'], ld['torsion'], ld['lateral']))


def _gripped(units):
    """A joint's six loads less what its drive's ring holds by friction (`clamps.ALONG`), which comes in along its bore (`gripped.laid`)."""
    from tools.render import clamps
    return [[] if k in clamps.ALONG else parts for k, parts in enumerate(units)]


def _stator(name, h, share, place=topo.PLACES[0]):
    """The knee's stator clamp's case: held by the thigh's tube bonded in its socket, its band round the knee's motor and
    on round the gearbox's housing kept, the motor's housing mounted in it (`topo.housed`), the knee's loads on that
    housing - its stator's, the drive's torque and what the shank hands up through the drive's bearings."""
    import numpy as np
    from tools.render import knee_clamped as kc, leg_clamped as lc, socketed as so
    room, turn, corner, (x, y, z), _up = ls.room_of(name, h, place)
    ahead, lay, (m0, m1, can), thigh = lc.stated(), kc.laid(), kc.stack()[0], kc.stack()[3]
    (x0, _r0, _o0), (x1, _r1, out) = lay['stator'][0], lay['stator'][-1]
    c, s = math.cos(kc.tilt(ahead)), math.sin(kc.tilt(ahead))
    up, fore = c * y - s * z, s * y + c * z              # the socket upright, as it is drawn before the thigh's lean
    round_ = np.hypot(x - 1e3 * lay['bone'], fore - 1e3 * ahead)
    held = room & (up >= 1e3 * kc.seats(ahead)[0]) & (round_ <= 1e3 * so.bore_r(thigh) + ls.SKIN_H * h)
    band = room & (np.hypot(y, z) <= 1e3 * out + ls.SEAT_MM) & (x >= 1e3 * x0) & (x <= 1e3 * x1)
    motor = topo.housed(np.hypot(y, z), 1e3 * can, (x >= 1e3 * m0) & (x <= 1e3 * m1), room, h)
    grip = motor > 0.0 if motor.any() else band & (x >= 1e3 * m0) & (x <= 1e3 * (m1 - kc.IN_M))    # none stated: its band
    loads, rows = _kneed(grip, turn, corner)
    return dict(topo.case(name, room, held | band, held, loads, h, share, extruded=True, mounted=motor), rows=rows)


def rodded(lay):
    """([(the unit way of an ankle rod's push on its lever's pin, the pin, mm)] of the pitch drive's and the roll's, [[N a N mm of the ankle's pitch, of its
    roll] of each]): how the calf's two rods carry the ankle's moments: both push for the pitch, one against the other for the roll."""
    import numpy as np
    from machine.body import skeleton
    out, share = [], []
    for kind in ('ankle', 'ankle_roll'):
        _seg, hub, pin, _bend, ball = skeleton.rod('left_', kind)
        way, foot = np.subtract(pin, ball), 1e3 * np.subtract(ball, skeleton.rod('left_', kind)[0][3])      # the ball about the ankle, mm
        out.append((way / np.linalg.norm(way), 1e3 * (np.array((0.0, *lay['pitch'][1])) + np.subtract(pin, hub))))
        # known(half of either moment to each rod, by its arm about the ankle: what pushes the foot down pushes the pin up)
        share.append((0.5 / foot[2], -0.5 / foot[0]))
    return out, np.array(share)


def _link(name, h, share, place=topo.PLACES[0]):
    """The shank's clamp's case: held by the shank's tube bonded in its socket; the knee's loads as the shank has them on the knee's output ring, mounted in
    its ring (`topo.housed`), and the push of the calf's two rods, the pitch drive's on its motor's housing in its band, the roll's where the collar that
    holds that drive is screwed on the cage's rim. Each alone at its most and all as they came at one instant."""
    import numpy as np
    from machine.body import mechatronics, structural
    from tools.render import knee_clamped as kc, met_loads, sized, socketed as so
    room, turn, corner, (x, y, z), _up = ls.room_of(name, h, place)
    lay, (_g0, g1, ring), shank = kc.laid(), kc.stack()[1], kc.stack()[4]
    (cy, cz), (m0, m1, can), (c0, _c1, r_c, o_c) = lay['pitch'][1], lay['pitch'][0]['motor'], lay['cage']
    off, about = np.hypot(y - 1e3 * cy, z - 1e3 * cz), np.hypot(y, z)
    output = topo.housed(about, 1e3 * ring, (x >= 1e3 * lay['output'][0][0]) & (x <= 1e3 * g1), room, h)
    motor = topo.housed(off, 1e3 * can, (x >= 1e3 * m0) & (x <= 1e3 * m1), room, h)
    rim = room & (x <= 1e3 * c0 + ls.SKIN_H * h) & (x >= 1e3 * c0 - 1.0) & (off >= 1e3 * r_c - h) & (off <= 1e3 * o_c)
    held = room & (y <= 1e3 * kc.seats()[1]) & (np.hypot(x - 1e3 * lay['bone'], z - 1e3 * kc.shank_line()) <= 1e3 * so.bore_r(shank) + ls.SKIN_H * h)
    rods, arm = rodded(lay)
    (push, pin), (roll, far) = rods
    middle, side = 1e3 * np.array((0.5 * (m0 + m1), cy, cz)), np.array((0.0, 1.0, 1.0))
    # the pitch drive's rod pushes its housing aside in its band; what it turns that by and pushes it along by, friction holds (`clamps`)
    loads = _gripped(met_loads.units(output > 0.0, turn, -corner)) + [
        [(motor > 0.0, turn @ (side * push), turn @ (side * np.cross(pin - middle, push)), turn @ middle - corner)], [(rim, turn @ roll, np.zeros(3), turn @ far - corner)]]
    ld, row = kl.loads('knee'), mechatronics.load_table().get('knee', {'force': (0.0, kl.loads('knee')['axial'] / structural.MARGIN, 0.0)})
    alone = met_loads.rows('knee', structural.MARGIN * np.array(row['force'], float), (ld['swing'], ld['torsion'], ld['lateral']))
    met = met_loads.measured('knee')
    pushed = np.zeros((len(alone), 2))                   # the measured stand last, as they came
    if met.shape[1] > 6:
        pushed[len(alone) - len(met):] = 1e3 * structural.MARGIN * met[:, 6:8] @ arm.T
    most = sized.torque('ankle') / 1e3 / math.hypot(*np.subtract(rods[0][1][1:], 1e3 * np.array((cy, cz)))) * 1e3
    rows = np.concatenate([np.c_[alone, pushed], np.c_[np.zeros((2, 6)), most * np.array([[1.0, 1.0], [1.0, -1.0]])]])
    return dict(topo.case(name, room, held | rim, held, loads, h, share, extruded=True, mounted=output + motor), rows=rows)


def rod_push(kind):
    """(the unit way an ankle rod of the `kind` pushes its lever's pin, the pin (3,) mm, the most it pushes at the margin, N): its drive's most by its own arm, or what it was measured at."""
    import numpy as np
    from machine.body import skeleton, structural
    from tools.render import knee_clamped as kc, met_loads, sized
    rods, arm = rodded(kc.laid())
    at = ('ankle', 'ankle_roll').index(kind)
    way, pin = rods[at]
    hub = 1e3 * np.array(skeleton.rod('left_', kind)[1])
    pin = pin - 1e3 * np.array((0.0, *kc.laid()['pitch'][1])) + hub             # by the drive as the leg has it
    most, met = sized.torque(kind) / abs(np.cross(pin - hub, way)[0]), met_loads.measured('knee')
    pushed = 1e3 * structural.MARGIN * met[:, 6:8] @ arm.T if met.shape[1] > 6 else np.zeros((1, 2))
    return way, pin, max(float(most), float(np.abs(pushed[:, at]).max()))


def levered(name, laid, at, pushes, h, share, sheet=None):
    """A drive's lever's case (`levered.Lever` `at`), its room `laid` (room, turn, corner, the voxels' middles): held by that drive, its output ring in its bore, which hands it its torque by
    friction (`clamps`); its rod's `pushes` [(3,) N, where (3,) mm] on the carbon pin glued in its eye, each alone, either way; and the carbon `sheet` bonded on its face where it has one (which of some places
    (x, y, z) mm lie in it, how far out along x it goes, mm), the pin on through it."""
    import numpy as np
    from machine.body import structural
    from tools.render import cut_cells
    room, turn, corner, (x, y, z) = laid
    grips = sorted(float(at.ears.frame[0][0]) * row[0] for row in at.stations if row[1] == at.ears.bore)      # none of it beside a drive's still housing
    hub, x0, x1 = at.ears.frame[3], grips[0], grips[-1]
    ring = topo.housed(np.hypot(y - hub[1], z - hub[2]), at.ears.bore, (x >= x0) & (x <= x1), room, h)
    lies, out = sheet or (lambda x, _y, _z: np.zeros(x.shape, bool), at.faces[1])
    within = lambda x, y, z: (np.hypot(y - at.pin[0], z - at.pin[1]) < at.bore) & (x > at.faces[0]) & (x < out)
    pin_ = cut_cells.filling(within, (x, y, z), turn, h)
    carbon = 1e3 * (structural.ROD[0] * pin_ + structural.CARBON[0] * cut_cells.filling(lambda *at_: lies(*at_) & ~within(*at_), (x, y, z), turn, h))
    boss = room & (np.hypot(y - at.pin[0], z - at.pin[1]) <= at.boss)
    c = topo.case(name, room, boss, ring > 0.0, [[] for _push in pushes], h, share, extruded=True, mounted=ring + carbon)
    return dict(c, rows=np.concatenate([np.eye(len(pushes)), -np.eye(len(pushes))]), still=boss, inlaid=carbon, bonded=carbon > 0.0,
                slid={k: [(pin_ > 0.5, turn @ np.asarray(force, float), np.zeros(3), turn @ np.asarray(pin, float) - corner)] for k, (force, pin) in enumerate(pushes)})


def _levered(name, h, share, place=topo.PLACES[0]):
    """An ankle drive's lever's case (`levered`): its rod's most push."""
    from tools.render import ankle_levered as al
    kind = {'pitch lever': 'ankle', 'roll lever': 'ankle_roll'}[name]
    way, pin, most = rod_push(kind)
    return levered(name, ls.room_of(name, h, place)[:4], al.levered(kind), [(most * way, pin)], h, share)


def _forked(name, h, share, place=topo.PLACES[0]):
    """The ankle's fork's case: held by the shank's tube bonded in its socket; the leg's push and the calf's two rods' on the cross's pin, along x and z on all
    of the two bores, down the leg on their upper halves: what the fork stands on it presses, the rods with it, and never hangs from."""
    import numpy as np
    from machine.body import mechatronics, skeleton, structural
    from machine.body.figure import SHANK
    from tools.render import knee_clamped as kc, leg_clamped as lc, met_loads, socketed as so
    room, turn, corner, (x, y, z), _up = ls.room_of(name, h, place)
    (_stage, pin_r, _half), shank = skeleton.CROSS, kc.stack()[4]
    foot = 1e3 * (lc.under() + 1e-3 * lc.sized_yoke() + so.coned(shank))                     # where the tube's end stands
    bore = room & (np.hypot(y + 1e3 * SHANK, z) <= 1e3 * (pin_r + lc.BUSH_M) + ls.SKIN_H * h) & (np.abs(x) >= 1e3 * lc.ARM_X)
    held = room & (y >= foot) & (np.hypot(x - 1e3 * kc.laid()['bone'], z - 1e3 * kc.shank_line()) <= 1e3 * so.bore_r(shank) + ls.SKIN_H * h)
    axis, none = turn @ np.array((0.0, -1e3 * SHANK, 0.0)) - corner, np.zeros(3)
    loads = [[(patch, turn @ way, none, axis)] for way, patch in zip(np.eye(3), (bore, bore & (y > -1e3 * SHANK), bore))]
    row = mechatronics.load_table().get('knee', {'force': (0.0, kl.loads('knee')['axial'] / structural.MARGIN, 0.0)})
    alone = met_loads.rows('ankle', structural.MARGIN * np.array(row['force'], float), none)[:, :3]
    met, (rods, arm) = met_loads.measured('ankle'), rodded(kc.laid())
    if len(met):                                         # the measured stand last: with them what the rods push the foot off with
        alone[len(alone) - len(met):] = met[:, :3] + met[:, (3, 5)] @ arm.T @ np.array([way for way, _pin in rods])
    return dict(topo.case(name, room, held | bore, held, loads, h, share, extruded=False), rows=alone)


def _headed(name, h, share, place=topo.PLACES[0]):
    """An ankle's rod's head's case, its frame the rod's own (`necked`): the two steel pins through its lower cheeks as they are, held where they stand in the cartridge's block, the rod's most push and pull (`leaves.worst`) on
    the lever's pin between its fork's cheeks, that and its bushes steel too."""
    import numpy as np
    from machine.body import structural
    from tools.render import cut_cells, leaves, necked
    room, turn, corner, (x, y, z), _up = ls.room_of(name, h, place)
    pin, half, wide = 1e3 * leaves.frame(leaves.KINDS[0])[2], 1e3 * leaves.wide(), z[room].max()
    (outer, more), (inner, less) = necked.planes()[2:]
    low = lambda x_, y_, z_: np.any([np.hypot(x_ - back, y_ - up) <= 0.5 * necked.PIN_MM for back, up in necked.PINS], axis=0) & (np.abs(z_) <= wide)
    between = lambda y_, z_: (z_ < outer + more * y_) & (z_ > inner + less * y_)
    off = lambda x_, y_, z_: np.hypot(x_, y_ - pin + more * z_)                            # the pin is square to the fork's faces, as its bore is
    shaft = lambda x_, y_, z_: (off(x_, y_, z_) <= 1e3 * leaves.SHAFT_M) & between(y_, z_)
    bush = lambda x_, y_, z_: (off(x_, y_, z_) <= 1e3 * leaves.BUSH_R + necked.glue()) & ~between(y_, z_) & (np.abs(z_) <= wide)
    pins, on, bushes = (cut_cells.filling(one, (x, y, z), turn, h) for one in (low, shaft, bush))
    steel, held = 1e3 * structural.STEEL[0] * (pins + on + bushes), (pins > 0.5) & (np.abs(z) <= half)
    about = turn @ np.array((0.0, pin, 0.0)) - corner
    c = topo.case(name, room, room & (off(x, y, z) <= 1e3 * leaves.FORK_R), held, [[(on > 0.5, turn @ np.array((0.0, leaves.worst(), 0.0)), np.zeros(3), about)]], h, share, extruded=True, mounted=steel)
    return dict(c, rows=np.array([[1.0], [-1.0]]), inlaid=steel)


#: What makes each of these prints' case.
MADE = {'stator clamp': _stator, 'multi-clamp': _link, 'fork': _forked, 'pitch lever': _levered, 'roll lever': _levered, 'pitch leaf head': _headed, 'roll leaf head': _headed}
