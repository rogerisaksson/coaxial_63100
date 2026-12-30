"""What holds the 700 class helicopter's electronics and cables: prints, screws and brass inserts.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material)}
    floored(solid)           # the trough's floor sunk for the bridges' screws
    walled(solid)            # ... its left wall for the plug's clip's
    CLIPPED                  # which of the sides' screws holds the hose's clip as well, and how thick its foot is: (side, kind, z, up), mm

The boxes hang under the trough on two bridges, each two legs and a floor between those that reaches under the boxes either side: the screws come down
through the trough's floor, sunk flush under the pack. What runs on below goes through over the same floors. The plug stands in a clip beside the packs, one hand
pulls its upper half off; the hose's end is held by the rail's own screw.
"""
from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, fasteners, heli_frame, heli_wired

#: The bridges' legs: from and to along each, from and to out, how far their floors go past them either way along; the floors: from and to under the deck; where in a leg its
#: screw is, a share of its breadth, mm.
LEGS, FLOOR, IN_LEG = ((102.6, 109.2, 15.0, 26.0, 42.0, 14.0), (146.0, 152.6, 15.0, 26.0, 8.0, 0.0)), (-17.2, -14.7), 0.5
#: The slot in the first bridge's floor the servos' supply's leads come up through: from and to across and along, how round, mm.
SLOT, SLOT_ROUND = ((-8.6, -0.4), (96.5, 107.5)), 2.0
#: How round a bridge's inner corners are at the most, a share of its leg's breadth.
LEG_ROUND = 0.4
#: The controller: half its breadth and its height; its strap: its thickness, its legs' breadth, how broad it is along; mm.
CONTROLLER, STRAP, STRAP_LEG, STRAP_LONG = (19.0, 13.0), 2.4, 8.4, 9.0
#: ... its room beside the controller, how high its legs are out at their screws, mm.
STRAP_ROOM, STRAP_HIGH = 0.3, 9.0
#: How much of a bridge's lower corners is cut off, within the bubble's own, mm.
CUT = 3.5
#: The plug's clip: its wall, the plug's play, how far up the plug it holds from and to, how far it goes down on the trough's wall, how far its lips close; its screws up and off
#: the plug's middle along, mm.
CLIP, PLAY, HOLDS, DOWN, LIPS, CLIP_SCREWS = 2.4, 0.2, (-9.0, 0.0), 75.0, 1.6, (78.5, 6.0)
#: The hose's clip: its foot's thickness under the screw's head and round that, half its height and length, its ring's wall, how far it is open.
FOOT, FOOT_HIGH, FOOT_HALF, RING, OPEN = 1.4, 3.0, (7.0, 5.0), 2.4, 8.0
#: ... how far out of its middle that opening begins, a share of its radius; the screw's head's room, mm.
OPENS, HEAD_ROOM = 0.4, 0.3
CLIPPED = (-1.0, 'rail', *hs.mm(form.SCREWS['rail'][0]))


def _bridge(k):
    """A bridge, printed on its floor."""
    near, far, inner, outer, aft, ahead = LEGS[k]
    top = hs.mm(form.TRAY.foot)
    low, high = (top + v for v in FLOOR)
    line = [(-outer, low + CUT), (CUT - outer, low), (outer - CUT, low), (outer, low + CUT), (outer, top), (inner, top), (inner, high), (-inner, high), (-inner, top), (-outer, top)]
    out = hs.prism(line, 'z', near, far, min(hs.INNER, LEG_ROUND * (outer - inner)), 0.0).union(
        hs.prism([(CUT - outer, near - aft), (outer - CUT, near - aft), (outer - CUT, far + ahead), (CUT - outer, far + ahead)], 'y', low, high, 0.0, hs.OUTER))
    for x, z in _bridged(k):
        out = out.cut(fasteners.seat((x, top, z), (0.0, -1.0, 0.0), 3))
    (left, right), (back, on) = SLOT
    slot = hs.prism([(left, back), (right, back), (right, on), (left, on)], 'y', low - hs.THROUGH, high + hs.THROUGH, 0.0, SLOT_ROUND)
    return out if k else out.cut(slot)


def _bridged(k):
    near, far, inner, outer, _aft, _ahead = LEGS[k]
    return [(side * (inner + IN_LEG * (outer - inner)), 0.5 * (near + far)) for side in hs.SIDES]


def _strapped_at():
    """[(across, along)] of the controller's strap's screws in the walls' tie."""
    return [(side * (CONTROLLER[0] + STRAP_ROOM + 0.5 * STRAP_LEG), heli_wired.CONTROLLER_AT) for side in hs.SIDES]


def _tie():
    return heli_frame.WALL_FOOT + hs.mm(form.TRAY.thick)


def _strap():
    """The strap over the controller on the tie between the walls."""
    half, high = CONTROLLER
    foot, inner, middle = _tie(), half + STRAP_ROOM, heli_wired.CONTROLLER_AT
    outer, top = inner + STRAP_LEG, foot + high
    line = [(-outer, foot), (-inner, foot), (-inner, top), (inner, top), (inner, foot), (outer, foot), (outer, foot + STRAP_HIGH), (inner, top + STRAP), (-inner, top + STRAP), (-outer, foot + STRAP_HIGH)]
    out = hs.prism(line, 'z', middle - 0.5 * STRAP_LONG, middle + 0.5 * STRAP_LONG)
    for x, z in _strapped_at():
        out = out.cut(fasteners.seat((x, foot, z), (0.0, 1.0, 0.0), 3))
    return out


def _strap_screws():
    foot = _tie()
    return hs.joined(solid for x, z in _strapped_at() for solid in (fasteners.countersunk((x, heli_frame.WALL_FOOT, z), (0.0, 1.0, 0.0), 3, hs.mm(form.TRAY.thick) + 6.0), fasteners.insert((x, foot, z), (0.0, 1.0, 0.0), 3)))


def _floor():
    return hs.mm(form.TRAY.foot + form.TRAY.thick)


def floored(solid):
    for k in range(len(LEGS)):
        for x, z in _bridged(k):
            solid = solid.cut(fasteners.sunk((x, _floor(), z), (0.0, -1.0, 0.0), 3, hs.mm(form.TRAY.thick) + hs.THROUGH))
    for x, z in _strapped_at():
        solid = solid.cut(fasteners.sunk((x, heli_frame.WALL_FOOT, z), (0.0, 1.0, 0.0), 3, hs.mm(form.TRAY.thick) + hs.THROUGH))
    return solid


def _bridge_screws():
    foot = hs.mm(form.TRAY.foot)
    return hs.joined(solid for k in range(len(LEGS)) for x, z in _bridged(k) for solid in (
        fasteners.countersunk((x, _floor(), z), (0.0, -1.0, 0.0), 3, hs.mm(form.TRAY.thick) + 6.0), fasteners.insert((x, foot, z), (0.0, -1.0, 0.0), 3)))


def _clip_screws_at():
    up, off = CLIP_SCREWS
    return [(up, heli_wired.PLUG[2] + way * off) for way in hs.SIDES]


def walled(solid):
    inside = heli_frame.WALL - heli_frame.beside()
    for up, along in _clip_screws_at():
        solid = solid.cut(fasteners.sunk((inside, up, along), (-1.0, 0.0, 0.0), 3, heli_frame.WALL + hs.THROUGH))
    return solid


def _plug_clip():
    """The plug's clip: a plate up the trough's outside, two walls round the plug that close on it outside, under them 45 degrees."""
    (x, y, z), (across, _up, along) = heli_wired.PLUG, heli_wired.PLUG_SIZE
    half, long_, wall = 0.5 * (across + heli_wired.PLUG_LIP) + PLAY, 0.5 * (along + heli_wired.PLUG_LIP) + PLAY, -heli_frame.beside()
    low, high = (y + v for v in HOLDS)
    inner, outer = x + half, x - half
    plate = hs.block((wall, inner), (DOWN, high), (z - long_ - CLIP, z + long_ + CLIP))
    line = [(inner, low - (inner - outer) - CLIP), (outer - CLIP, low), (outer - CLIP, high), (inner, high)]
    out = plate
    for way in hs.SIDES:
        out = out.union(hs.prism(line, 'z', z + way * long_, z + way * (long_ + CLIP)))
        out = out.union(hs.prism([(outer, low + CLIP), (outer - CLIP, low), (outer - CLIP, high), (outer, high)], 'z', z + way * (long_ - LIPS), z + way * (long_ + CLIP)))
    for up, at in _clip_screws_at():
        boss = hs.bar((wall, up, at), (wall - fasteners.SUNK - fasteners.INSERT[3][1] - 1.5, up, at), fasteners.INSERT[3][0] + 2.0)
        out = out.union(boss).union(boss.translate((0.0, -1.0, 0.0)))
    for up, at in _clip_screws_at():
        out = out.cut(fasteners.seat((wall, up, at), (-1.0, 0.0, 0.0), 3, 0.0))
    return out


def _clip_screws():
    wall, inside = -heli_frame.beside(), heli_frame.WALL - heli_frame.beside()
    return hs.joined(solid for up, at in _clip_screws_at() for solid in (fasteners.countersunk((inside, up, at), (-1.0, 0.0, 0.0), 3, heli_frame.WALL + fasteners.BITES), fasteners.insert((wall, up, at), (-1.0, 0.0, 0.0), 3)))


def _hose_clip():
    """The hose's end's clip: a foot under a rail's screw's head, a ring open outward that the pipe is pressed into."""
    side, _kind, along, up = CLIPPED
    (x, y), r, out = heli_wired.RUN, heli_wired.HOSE + heli_wired.PIPE + 0.1, side * hs.mm(form.SIDE.outside)
    high, ends = FOOT_HALF[0], (along - FOOT_HALF[1], along + FOOT_HALF[1])
    solid = hs.block((out, out - FOOT_HIGH), (up - high, up + high), ends).union(hs.bar((x, y, ends[0]), (x, y, ends[1]), r + RING))
    solid = solid.cut(hs.bar((x, y, 0.0), (x, y, hs.ALL), r)).cut(hs.block((x - hs.ALL, x - OPENS * r), (y - 0.5 * OPEN, y + 0.5 * OPEN), (0.0, hs.ALL)))
    return solid.cut(hs.bar((0.0, up, along), (-hs.ALL, up, along), fasteners.PASSED[3])).cut(hs.bar((out - FOOT, up, along), (-hs.ALL, up, along), fasteners.CAP[3][0] + HEAD_ROOM))


PARTS = {**{'bridge %d' % k: (lambda k=k: _bridge(k), hs.PRINT, 'paht_cf') for k in range(len(LEGS))}, 'bridge screws': (_bridge_screws, hs.STEEL, 'steel'),
         'controller strap': (_strap, hs.PRINT, 'paht_cf'), 'controller strap screws': (_strap_screws, hs.STEEL, 'steel'),
         'plug clip': (_plug_clip, hs.PRINT, 'paht_cf'), 'plug clip screws': (_clip_screws, hs.STEEL, 'steel'), 'hose clip': (_hose_clip, hs.PRINT, 'paht_cf')}
