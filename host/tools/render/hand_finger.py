"""A finger as CAD solids, mm: prints that need no support round a chain of stock wheels.

    parts()                          # {a part's name: its Part} in its lane's own axes (`machine.body.hand_form`)
    phalanx(name)                    # which of the three a part goes with
    bent(solid, n, turns)            # a solid of the nth as the joints stand folded, deg
    STOOD                            # {a print's name: which way is up on its bed}

The first phalanx is a tray - a wall, a floor to what is held and a roof - and a lid. The second is two cheeks with a floor and a roof between: at the middle
joint its ears lie within the first's, and a tray with such ears would hang over its bed. The tip is one print, stood on its end; the last wheel's far half lies
bonded in it, its teeth the key. A joint's pin goes through all four ears and the wheel between them, whose boss turns in the inner left one. The backs run on
over the joints, one under the other; the front is cut where a phalanx folds into the next.
"""
import math

from machine.body import hand_form as form
from tools.render import hand_drive, hand_shapes as hs, spur
from tools.render.cad_shapes import block, mm

#: A finger's outside across its lane; the room its wheels turn in, between the walls; where the first phalanx is split into its lid and its tray, mm.
LEFT, RIGHT, ROOM, SPLIT = 3.4, 16.4, (8.7, 13.3), 8.8
#: How deep a boss reaches into the left wall, and where its pin's end in it begins, mm.
BOSSED = 4.9
#: Half the phalanges' depth, the tip's at its joint and at its end, mm.
DEEP, TIP_DEEP = (8.6, 7.8), (7.0, 6.4)
#: The joints' ears: across the lane from and to, their radius, mm: a phalanx's outer two at its far joint, left and right, and the next one's inner two.
OUTER = {'middle': ((LEFT, 6.8, 6.5), (14.9, RIGHT, 6.8)), 'last': ((LEFT, 6.8, 6.5), (14.9, RIGHT, 6.5))}
INNER = {'middle': ((6.9, ROOM[0], 6.6), (ROOM[1], 14.8, 7.0)), 'last': ((6.9, ROOM[0], 4.6), (ROOM[1], 14.8, 4.6))}
#: The cap a phalanx carries back over its joint's wheel, under the roof before it: from and to off the axle; the roof's thickness; the air between them, mm.
CAP, ROOF, AIR = {'middle': (7.2, 8.2), 'last': (5.3, 6.3)}, 1.2, 0.3
#: From and to round a joint, deg off the way to the wrist: the roof's, the cap's at the middle joint and at the last; where the next phalanx's own back begins.
ROOFED, CAPPED, BACK_FROM = (12.0, 118.0), {'middle': (42.0, 135.0), 'last': (55.0, 135.0)}, 121.0
#: The room round a wheel's tips; round an ear beside another; a pin's play in what turns on it; what a cut stands past what it cuts, mm.
TIPS, BESIDE, PLAY, PAST = 0.35, 0.05, 0.05, 1.0
#: What a joint's two halves leave each other past the middle of the fold, mm; how far a tool reaches.
FOLD_AIR, FAR = 0.4, 40.0
#: The screws that hold a phalanx together, M2, off the knuckle and out of the axles' plane, mm; their bore, their head's bed, a nut's: across, deep.
SCREWS = {1: ((-18.0, 6.4), (-26.0, -6.4)), 2: ((-52.0, 5.2), (-58.0, 5.2), (-52.0, -5.2), (-58.0, -5.2))}
SCREW, SCREW_BORE, HEAD, HEAD_BED, NUT, NUT_BED = 2.0, 2.4, (3.8, 2.0), (4.3, 2.2), (4.0, 1.6), (4.1, 1.7)
#: Where the pads' rails lie, off the knuckle, mm.
RAILS = {1: (-15.5, -24.0), 2: (-56.7,), 3: (-79.0,)}
#: How far a joint's ears run on into their phalanx, mm; the first phalanx's knuckle's boss's bed from, and its room.
ROOTED, HUB_BED, HUB_ROOM = 2.0, 4.7, 0.3
#: The bands over the joints' backs: from and to across, their ends' round; their grooves' round and mouth; how deep under a back one lies, mm.
BAND, BAND_END, GROOVE, GROOVE_MOUTH, GROOVED = (5.8, 14.2), 2.2, 2.4, 1.5, 1.6
#: How thick each band is, mm: what pulls its joint straight as `machine.body.hand.OPENS` says.
BAND_THICK = {'middle': 1.1, 'last': 0.5}
#: Where a band's two ends lie, off the knuckle: over the middle joint, over the last.
BANDS = {'middle': (-29.5, -55.0), 'last': (-61.3, -76.5)}
#: The rims cut aslant, mm.
RIM = 0.6
#: What is up as a print stands on its bed.
UP, DOWN, ON_END, FACE_DOWN = (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)
STOOD = {'tray 1': DOWN, 'lid 1': UP, 'cheek 2 left': DOWN, 'cheek 2 right': UP, 'floor 2': UP, 'roof 2': UP, 'tip': ON_END}

KNUCKLE = (0.0, 0.0)
JOINTS = {'middle': (mm(form.FIRST[-1]), 0.0), 'last': (mm(form.SECOND[-1]), 0.0)}
FOLDS = dict(zip(JOINTS, form.TURNS[1:]))
END = JOINTS['last'][0] - mm(form.TIP_M)
#: Everything there is across a lane, for a tool.
WHOLE = (-FAR, FAR)
#: The tip's end's round's middle off its flat, a share of its radius: a round one's walls lean 45 deg there.
FLAT = math.cos(0.25 * math.pi)


def _tips(teeth, room=TIPS):
    """The diameter a wheel of `teeth` turns in, mm."""
    return 2.0 * (mm(form.tips(teeth)) + room)


def folded(joint, way):
    """What a phalanx leaves the other to fold into: all past the middle of the fold, on its `way` (1 the wrist's side of the joint)."""
    y, slope = JOINTS[joint][0], math.tan(math.radians(0.5 * FOLDS[joint]))
    return hs.stood(WHOLE, [(y, 0.0), (y + way * (slope * FAR + FOLD_AIR), FAR), (y - way * FAR, FAR), (y - way * FAR, 0.0)])


def _beyond(y, way):
    """All there is past `y` on `way`."""
    return block(WHOLE, tuple(sorted((y, y + way * 2.0 * FAR))), WHOLE)


def roof(joint):
    """How far off a joint's axle the roof over it goes, from and to."""
    foot = CAP[joint][1] + AIR
    return foot, foot + ROOF


def _ear(row, joint, far, way):
    """An ear on its axle, joined to its phalanx `far` on `way`; nothing of its arm in the other's fold."""
    x0, x1, r = row
    y, z = JOINTS[joint]
    return hs.more(hs.less(hs.link((x0, x1), (y, z), r, (y + way * far, z), r), folded(joint, way)), hs.bar((x0, x1), 2.0 * r, (y, z)))


def _screwed(n):
    """What the `n`th phalanx is cut for its screws: a bore, a head's bed on the left, a nut's on the right."""
    out = []
    for at in SCREWS[n]:
        out += [hs.bar(WHOLE, SCREW_BORE, at), hs.bar((LEFT - PAST, LEFT + HEAD_BED[1]), HEAD_BED[0], at), hs.hexed((RIGHT - NUT_BED[1], RIGHT + PAST), NUT_BED[0], at)]
    return out


def _pinned(axles, teeth, bore):
    """What walls are cut for wheels of `teeth` on `axles`: the room their tips turn in, their bosses' beds, their pins' bores."""
    across, out = mm(form.BOUGHT['wheels'][str(teeth)][1]), []
    for y in axles:
        out += [hs.bar(ROOM, _tips(teeth), (y, 0.0)), hs.bar((BOSSED, SPLIT), across + 0.5, (y, 0.0)), hs.bar(WHOLE, bore, (y, 0.0))]      # known(shape: a boss's room)
    return out


def _grooved(joint, which):
    """The groove a band's end is held in, in a back: a round bed and its mouth; a tray and its lid close about it."""
    y, z = band_at(joint, which)
    return hs.more(hs.bar(BAND, GROOVE, (y, z)), block(BAND, (y - 0.5 * GROOVE_MOUTH, y + 0.5 * GROOVE_MOUTH), (z - FAR, z)))


def band_at(joint, which):
    """Where a band's end lies: its middle, off the knuckle and out of the axles' plane."""
    y = BANDS[joint][which]
    deep = {('middle', 0): _back_one(y), ('middle', 1): DEEP[1], ('last', 0): DEEP[1], ('last', 1): tip_face(y)}[joint, which]
    return y, GROOVED - deep


def _back_one(y):
    """How far behind the axles' plane the first phalanx's back is at `y`: it rises to the roof over the middle joint."""
    foot, top = DEEP[0], roof('middle')[1]
    return foot + (top - foot) * (y - BACK_RISES) / (JOINTS['middle'][0] - BACK_RISES)


#: Where the first phalanx's back begins to rise, mm off the knuckle.
BACK_RISES = -6.0


def _first():
    """The first phalanx before it is split."""
    y, deep = JOINTS['middle'][0], DEEP[0]
    foot, top = roof('middle')
    body = hs.more(hs.link((LEFT, RIGHT), KNUCKLE, deep, (y, 0.0), deep), hs.stood((LEFT, RIGHT), [(BACK_RISES, 0.0), (BACK_RISES, -deep), (y, -top), (y, 0.0)]))
    body = body.faces('<X or >X').edges().chamfer(RIM)
    body = hs.less(body, _beyond(y, -1.0), hs.bar(WHOLE, 2.0 * foot, JOINTS['middle']), folded('middle', 1.0))
    body = hs.more(body, *(_ear(row, 'middle', foot + ROOTED, 1.0) for row in OUTER['middle']), hs.arched((LEFT, RIGHT), JOINTS['middle'], (foot, top), ROOFED))
    body = hs.less(body, *(hs.bar((x0 - 2.0 * BESIDE, x1 + 2.0 * BESIDE), 2.0 * (r + AIR), JOINTS['middle']) for x0, x1, r in INNER['middle']))
    hub = mm(form.BOUGHT['wheels'][str(form.HUB)][1])
    body = hs.less(body, hs.bar(ROOM, _tips(form.HUB, 2.0 * AIR), KNUCKLE), hs.bar((HUB_BED, SPLIT), hub + HUB_ROOM, KNUCKLE), hs.bar(WHOLE, mm(form.KNUCKLE_ROD_M) + 2.0 * PLAY, KNUCKLE),
                   hs.bar(ROOM, _tips(form.MIDDLE), JOINTS['middle']), hs.bar((BOSSED, ROOM[0]), _boss(form.MIDDLE), JOINTS['middle']), hs.bar(WHOLE, mm(form.PIN_M), JOINTS['middle']),
                   *_pinned(_axles(form.FIRST), form.IDLERS[0][0], mm(form.PIN_M)), *_screwed(1), _grooved('middle', 0))
    return hs.more(body, *(hs.rail((LEFT, RIGHT), (at, deep)) for at in RAILS[1]))


def _axles(run):
    """The idlers' axles of a phalanx, its joint's left out, mm."""
    return [mm(y) for y in run[:-1]]


def _boss(teeth):
    """The bed a wheel's boss turns in, its diameter, mm."""
    return mm(form.BOUGHT['wheels'][str(teeth)][1]) + HUB_ROOM


def _second():
    """The second phalanx before it is parted."""
    (y, _), (e, _), deep = JOINTS['middle'], JOINTS['last'], DEEP[1]
    under, over = roof('last')
    body = hs.link((LEFT, RIGHT), JOINTS['middle'], deep, JOINTS['last'], deep).faces('<X or >X').edges().chamfer(RIM)
    body = hs.less(body, _beyond(y, 1.0), hs.arched(WHOLE, JOINTS['middle'], (CAP['middle'][1], FAR), (0.0, BACK_FROM)), folded('middle', -1.0), _beyond(e, -1.0), folded('last', 1.0),
                   hs.bar((INNER['last'][0][0] - BESIDE, INNER['last'][1][1] + BESIDE), 2.0 * under, JOINTS['last']))
    (_, left, r_left), (right, _, r_right) = OUTER['middle']
    body = hs.less(body, hs.bar((-FAR, left + BESIDE), 2.0 * (r_left + AIR), JOINTS['middle']), hs.bar((right - BESIDE, FAR), 2.0 * (r_right + AIR), JOINTS['middle']))
    body = hs.more(body, *(_ear(row, 'middle', roof('middle')[1] + ROOTED, -1.0) for row in INNER['middle']), *(_ear(row, 'last', under + ROOTED, 1.0) for row in OUTER['last']))
    body = hs.more(body, hs.arched(ROOM, JOINTS['middle'], CAP['middle'], CAPPED['middle']), hs.arched((INNER['last'][0][0], INNER['last'][1][1]), JOINTS['last'], (under, over), ROOFED))
    pin = mm(form.PIN_M)
    body = hs.less(body, hs.bar(ROOM, _tips(form.MIDDLE), JOINTS['middle']), hs.bar((LEFT + PAST, ROOM[0]), _boss(form.MIDDLE), JOINTS['middle']), hs.bar(WHOLE, pin, JOINTS['middle']),
                   hs.bar(ROOM, _tips(form.LAST), JOINTS['last']), hs.bar((BOSSED, OUTER['last'][0][1] + BESIDE), _boss(form.LAST), JOINTS['last']), hs.bar(WHOLE, pin, JOINTS['last']),
                   *(hs.bar((x0 - BESIDE, x1 + BESIDE), 2.0 * (r + AIR), JOINTS['last']) for x0, x1, r in INNER['last']),
                   *_pinned(_axles(form.SECOND), form.IDLERS[1][0], mm(form.SMALL_PIN_M)), *_screwed(2), _grooved('middle', 1), _grooved('last', 0))
    return hs.more(body, *(hs.rail((LEFT, RIGHT), (at, deep)) for at in RAILS[2]))


def _round_end():
    """Where the round of the tip's end has its middle, off the knuckle, mm."""
    return END + FLAT * TIP_DEEP[1]


def tip_face(y):
    """How far out of the axles' plane the tip's face and its back are at `y`: they draw in toward its end."""
    (deep, small), e = TIP_DEEP, JOINTS['last'][0]
    lean = math.asin((deep - small) / (e - _round_end()))
    return (deep - (e - y) * math.sin(lean)) / math.cos(lean)


def tip_outline(x, grown=0.0):
    """The tip's outside, cut flat at its end."""
    deep, small = TIP_DEEP
    return hs.less(hs.link(x, JOINTS['last'], deep + grown, (_round_end(), 0.0), small + grown), _beyond(END - grown, -1.0))


def _tip():
    """The fingertip."""
    e = JOINTS['last'][0]
    body = tip_outline((LEFT, RIGHT)).faces('<X or >X').edges().chamfer(RIM)
    body = hs.less(body, _beyond(e, 1.0), hs.arched(WHOLE, JOINTS['last'], (CAP['last'][1], FAR), (0.0, BACK_FROM)), folded('last', -1.0))
    (_, left, r_left), (right, _, r_right) = OUTER['last']
    body = hs.less(body, hs.bar((-FAR, left + BESIDE), 2.0 * (r_left + AIR), JOINTS['last']), hs.bar((right - BESIDE, FAR), 2.0 * (r_right + AIR), JOINTS['last']))
    body = hs.more(body, *(_ear(row, 'last', roof('last')[1] + ROOTED, -1.0) for row in INNER['last']), hs.arched((INNER['last'][0][0], INNER['last'][1][1]), JOINTS['last'], CAP['last'], CAPPED['last']))
    body = hs.less(body, hs.bar(ROOM, _tips(form.LAST, 2.0 * BESIDE), JOINTS['last']), hs.bar((LEFT + PAST, ROOM[0]), mm(form.BOUGHT['wheels'][str(form.LAST)][1]) + 2.0 * PLAY, JOINTS['last']),
                   hs.bar(WHOLE, mm(form.PIN_M) + PLAY, JOINTS['last']), _grooved('last', 1))
    return hs.more(body, *(hs.rail((LEFT, RIGHT), (at, tip_face(at) - BESIDE)) for at in RAILS[3]))


def _within(body, x):
    """What of a phalanx lies from x[0] to x[1] across its lane."""
    return body.intersect(block(x, WHOLE, WHOLE).union(block(x, (-3.0 * FAR, 0.0), WHOLE)))


def prints():
    """{name: Part} of the finger's prints."""
    first, second = _first(), _second()
    inside, face, back = _within(second, ROOM), block(WHOLE, (-3.0 * FAR, FAR), (0.0, FAR)), block(WHOLE, (-3.0 * FAR, FAR), (-FAR, 0.0))
    said = {'tray 1': _within(first, (SPLIT, FAR)), 'lid 1': _within(first, (-FAR, SPLIT)), 'cheek 2 left': _within(second, (-FAR, ROOM[0])), 'cheek 2 right': _within(second, (ROOM[1], FAR)),
            'floor 2': inside.intersect(face), 'roof 2': inside.intersect(back), 'tip': _tip()}
    return {name: hs.Part(solid, hs.PRINT) for name, solid in said.items()}


def chain():
    """[(a wheel's name, its teeth, its axle off the knuckle, which phalanx's axles it stands among)], from the hub on: a joint's wheel ends one and begins the next."""
    rows = [('hub', form.HUB, 0.0, 1)] + [('idler 1%d' % k, form.IDLERS[0][k], y, 1) for k, y in enumerate(_axles(form.FIRST))] + [('middle wheel', form.MIDDLE, JOINTS['middle'][0], 1)]
    return rows + [('idler 2%d' % k, form.IDLERS[1][k], y, 2) for k, y in enumerate(_axles(form.SECOND))] + [('last wheel', form.LAST, JOINTS['last'][0], 2)]


def rolled(turns):
    """{a wheel's name: how far it has turned, deg, in the axes of the phalanx it goes with} as the joints stand folded by `turns`: the last wheel stands still in the
    tip, and each one before it rolls on the next's teeth."""
    rows, (knuckle, middle, last) = chain(), turns
    out, turned = {'last wheel': 0.0}, -last                                                        # in the second phalanx's axes the tip has turned with it
    for (name, teeth, *_), (_next, others, *_) in zip(rows[-2::-1], rows[:0:-1]):
        turned = -turned * others / teeth
        out[name] = turned
        if name == 'middle wheel':
            out[name] = turned - middle                                                             # it goes with the first phalanx, which the second has folded on
            turned = out[name]
        if name == 'hub':
            out[name] = turned - knuckle
    return out


def wheels():
    """{name: Part} of the finger's wheels, in mesh from the hub on, and of their pins."""
    face, out, rows, phase = mm(form.FACES_M), {}, chain(), 0.0
    for (_before, teeth, at, _n), (name, count, y, _m) in zip(rows, rows[1:]):
        phase = spur.meshed(phase, teeth, count, (at, 0.0), (y, 0.0))
        out[name] = hs.Part(hand_drive.wheel(count, face, (y, 0.0), phase), hs.STEEL)
    pins = [('pin 1%d' % k, form.PIN_M, y) for k, y in enumerate(_axles(form.FIRST))] + [('pin 2%d' % k, form.SMALL_PIN_M, y) for k, y in enumerate(_axles(form.SECOND))]
    pins += [('%s pin' % joint, form.PIN_M, y) for joint, (y, _z) in JOINTS.items()]
    out.update({name: hs.Part(hs.bar((LEFT, RIGHT), mm(across), (y, 0.0)), hs.STEEL) for name, across, y in pins})
    return out


def screws():
    """{name: Part} of the screws that hold the two phalanges together, and their nuts."""
    out, (head, high), (flats, thick) = {}, HEAD, NUT
    seat = LEFT + HEAD_BED[1]
    for n, places in SCREWS.items():
        for k, at in enumerate(places):
            out['screw %d%d' % (n, k)] = hs.Part(hs.more(hs.bar((seat - high, seat), head, at), hs.bar((seat, RIGHT - PLAY), SCREW, at)), hs.STEEL)
            out['nut %d%d' % (n, k)] = hs.Part(hs.hexed((RIGHT - NUT_BED[1], RIGHT - NUT_BED[1] + thick), flats, at, SCREW), hs.STEEL)
    return out


def parts():
    """{name: Part} of a finger, its pads and its bands aside (`hand_pads`)."""
    return {**prints(), **wheels(), **screws()}


#: Which phalanx a part goes with whose name does not tell it by its number.
WITH = {'tip': 3, 'last wheel': 3, 'middle wheel': 1, 'middle pin': 1, 'last pin': 2, 'tip pad': 3, 'middle band': 1, 'last band': 2}


def phalanx(name):
    """Which phalanx the part `name` goes with: 1, 2 or 3."""
    return WITH.get(name) or int(next(word for word in name.split() if word[0].isdigit())[0])


def bent(solid, n, turns, rolls=None):
    """`solid` of the `n`th phalanx as the knuckle, the middle joint and the last stand folded by `turns`, deg; a wheel first rolled on, (its axle, deg)."""
    places = (KNUCKLE, JOINTS['middle'], JOINTS['last'])
    if rolls:
        y, deg = rolls
        solid = solid.rotate((0.0, y, 0.0), (1.0, y, 0.0), deg)
    for (y, z), turn in reversed([*zip(places, turns)][:n]):
        solid = solid.rotate((0.0, y, z), (1.0, y, z), -turn) if turn else solid
    return solid
