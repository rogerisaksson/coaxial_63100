"""The 700 class helicopter's frame as CAD solids: its printed sides, what they hold, boom, skids.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    boom_bar(inside)         # the boom's bar, `inside` mm within its outside

A side is the outline its loads shaped (`heli_plate`), stood as thick as it is printed, less the servo's window, the groove its horn and rod go
in and its screws; the left one is the right one's mirror.
"""

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, fasteners, gimbal_eyes, heli_screws

#: What a maker says his part weighs, kg: a pack of eight cells of 5 Ah, 100 C, and one of seven, 50 C; the straps.
EIGHT_KG, SEVEN_KG, STRAPS_KG = 0.962, 0.853, 0.012

#: Half a bow's breadth along, mm.
BROAD = 12.0
#: Half a bow, from a side's leg down to its skid and back under, [(out, up)] mm: the pad's about where the bow leaves the side, the foot's
#: about the skid's tube, (share of the way out, off that, up); the pad's screws' heads' room.
PAD = ((6.0, 12.0), (7.0, -8.0))
UNDER = ((0.0, -24.0), (0.0, -15.0))
PAD_IN, SHOULDER, ARMPIT = 0.4, (0.45, -15.0), (0.35, -25.0)
FOOT = ((-9.0, 3.2), (8.0, 2.4), (8.0, 0.8), (-8.0, 0.8))
HEADS = 9.0
#: A skid's tube's wall, mm; where its nose bends, shares of its way ahead and up.
SKID_WALL, NOSE_BEND = 1.0, (0.62, 0.35)
#: The deck: how far ahead of the packs it goes and out past their bays; its two walls, inside the sides, that the rails' screws go in: their thickness, their foot, their
#: play there; the boss's half breadth at a screw and how far in it goes; the eyes' mount's thickness, that they end at; from and to along, mm.
PAST, EAVE, WALL, WALL_FOOT, PLAY, BOSS, BOSS_IN, MOUNT = 5.0, 3.0, 3.5, 57.0, 0.1, 4.5, 6.6, 3.0
WALLED = hs.mm(form.TRAY.aft), hs.mm(form.EYES.z) + gimbal_eyes.WALLED[0] - MOUNT
#: ... ahead of the packs their upper edge goes down out of the eyes' way: from and to along at the deck and at their end, mm.
SLOPED = (-51.0, -32.0)
#: The deck's pockets under each pack: from and to off its after end, half their breadth; the walls' window: along, its upper and its lower corner behind and its point ahead, from and to up; the
#: tie between the walls' feet, that the controller stands on: from where that stands, to where it ends; how much of it is left along the walls behind that.
POCKETS, POCKET_HALF, WINDOW, TIED, TIE = ((8.0, 34.0), (48.0, 88.0), (112.0, 138.0)), 9.0, ((76.0, 84.0, 130.0), (78.0, 102.0)), (92.0, 142.0), 5.0
#: What the eyes' mount is screwed on at the walls' front ends: how far in, how deep along, its height and half its own, mm.
MOUNTED, MOUNT_DEEP, MOUNT_AT, MOUNT_HALF = 9.6, 9.0, 64.5, 5.0
#: How far out the tail's servo's seat is screwed under a boom's clamp, mm; how round a bow's corners are, those that go in and those that go out, and the one the
#: side's leg stands in.
SEAT_X, BOWED, LEG_ROUND = 4.0, (5.0, 1.2), 1.5
#: How far a side's screws go in past it, and what a kind of them holds outside it besides, the bows' pads, mm; which kinds go in brass inserts, the prints'.
INTO, UNDER_HEAD, INSERTED = 7.0, {'skid': 8.0}, ('upper', 'boom', 'rail', 'servo')
#: A pack's after end, where its cells are soldered to its leads: how long, how far within its sides; the straps round the packs: their thickness, from and to
#: along, mm.
SOLDERED, SOLDERED_IN, STRAP, STRAPS = 8.0, 3.0, 0.8, ((75.0, 92.5), (168.0, 186.0))
#: A bay: a pack's play in it either way, its lips' thickness and height; a pack's corners' round; a strap's room in the floor's slots, mm.
BAY_PLAY, LIP, LIP_HIGH, ROUND, STRAP_ROOM = 0.4, 2.0, 9.0, 4.0, 0.3
#: How high the bays' stop ahead is, mm: a bevel up to it all the way, that a pack's own round lower edge lies on.
STOP = 4.5
#: How far the web behind a rear servo's horn runs on into the side round it, mm.
WEBBED = 3.0


def _side():
    """The right side: the outline its loads shaped and the pockets through it, its window, its groove, its screws' holes."""
    from tools.render import heli_board, heli_plate
    inside, outside = hs.mm(form.SIDE.inside), hs.mm(form.SIDE.outside)
    aft, ahead, foot, floor = hs.mm(form.GROOVE)
    out = hs.slab(heli_plate.outline(), inside, outside).union(
        hs.slab([[hs.mm(p) for p in form.SIDE.outline]], inside, floor).intersect(hs.block((0.0, hs.ALL), (foot - WEBBED, hs.ALL), (aft - WEBBED, ahead + WEBBED))))
    pad = hs.slab([[hs.mm(p) for p in form.PAD.outline]], outside - hs.THROUGH, outside + hs.mm(form.PAD.thick))
    out = out.union(pad.intersect(hs.slab(heli_plate.outline(), inside, outside + hs.mm(form.PAD.thick))))
    out = out.cut(hs.slab([[hs.mm(p) for p in form.SIDE.window]], inside - hs.THROUGH, hs.ALL))
    out = out.cut(hs.block((floor, outside + hs.THROUGH), (foot, hs.ALL), (aft, ahead)))
    return heli_board.seated(heli_screws.screwed(out, inside - hs.THROUGH, outside + hs.mm(form.PAD.thick) + hs.THROUGH, form.SCREWS, fasteners.PASSED[3]))


def _mirrored(solid):
    return solid.mirror('YZ')



def boom_axis(z):
    """The place on the boom's axis at `z`, mm."""
    return 0.0, hs.mm(form.BOOM.y) + form.BOOM.slope * (hs.mm(form.BOOM.root) - z), z


def boom_bar(inside):
    """The boom's bar, `inside` mm within its outside."""
    return hs.bar(boom_axis(hs.mm(form.BOOM.root)), boom_axis(hs.mm(form.BOOM.end)), hs.mm(form.BOOM.r) - inside)


def _boom():
    """The tube, bored for the housing's pin."""
    from tools.render import heli_housing
    return boom_bar(0.0).cut(boom_bar(hs.mm(form.BOOM.wall))).cut(heli_housing.laid(heli_housing.pin()))


def _drawn(z):
    """What draws the boom's root in between the sides: a clamp, its ears up."""
    half, middle = 0.5 * hs.mm(z[1] - z[0]), 0.5 * hs.mm(z[0] + z[1])
    return fasteners.Clamp((0.0, hs.mm(form.BOOM.y), middle), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), hs.mm(form.CLAMP_HALF), (-half, half), (0.0,))


def _clamp(z):
    """A clamp of the boom's root between the sides: slit over the tube, two ears up from the slit drawn together by a screw in a brass insert."""
    side, y, half, clamp = hs.mm(form.SIDE.inside), hs.mm(form.BOOM.y), hs.mm(form.CLAMP_HALF), _drawn(z)
    aft, ahead = hs.mm(z)
    out = hs.prism([(-side, y - half), (side, y - half), (side, y + half), (-side, y + half)], 'z', aft, ahead, 0.0, hs.OUTER)
    out = fasteners.parted(out.union(fasteners.ears(clamp, half)).cut(boom_bar(0.0)), clamp, hs.mm(form.BOOM.r))
    out = out.cut(fasteners.seat((SEAT_X, y - half, clamp.at[2]), (0.0, 1.0, 0.0), 3))             # what holds the tail's servo's seat
    from tools.render import heli_hoods
    return heli_screws.seated(heli_hoods.posted(out, clamp.at[2]), side, ('boom',))


def _screws():
    """The sides' screws, their heads outside."""
    from tools.render import heli_held, heli_hoods
    side, out = hs.mm(form.SIDE.inside), []
    for kind, at in form.SCREWS.items():
        for z, y in at:
            under = hs.mm(form.SIDE.outside) + UNDER_HEAD.get(kind, 0.0) + heli_hoods.FOOT * float(kind in heli_hoods.FOOT_SCREWS and z > 0.0)
            for way in (1.0, -1.0):
                head = under + heli_held.FOOT * float((way, kind, hs.MM * z, hs.MM * y) == heli_held.CLIPPED)
                out.append(fasteners.capped((way * head, hs.MM * y, hs.MM * z), (-way, 0.0, 0.0), 3, head - side + INTO))
                out += [fasteners.insert((way * side, hs.MM * y, hs.MM * z), (-way, 0.0, 0.0), 3)] * int(kind in INSERTED)
    return hs.joined(out)


def _drawing():
    """The two clamps' screws and their inserts."""
    return hs.joined(solid for z in form.CLAMPS for solid in fasteners.drawing(_drawn(z)))


def _skid(side):
    """A skid: a tube along the ground, its nose turned up."""
    (out, r, aft, ahead), (up, nose), (along, rise) = hs.mm(form.SKIDS[:4]), hs.mm(form.SKIDS.nose), NOSE_BEND
    bend = (side * out, r + rise * (up - r), ahead + along * (nose - ahead))
    tube = hs.bent([(side * out, r, aft), (side * out, r, ahead), bend, (side * out, up, nose)], r)
    return tube.cut(hs.bar((side * out, r, aft - hs.THROUGH), (side * out, r, ahead), r - SKID_WALL))


def _bow(z):
    """A bow from one skid up under the sides to the other: a flat bar bent, a pad for its screws on each side."""
    (out, r), (x, y), z = hs.mm(form.SKIDS[:2]), hs.mm(form.BOWS.top), hs.mm(z)
    half = ([(x + a, y + b) for a, b in PAD] + [(x + SHOULDER[0] * (out - x), y + SHOULDER[1])] + [(out + a, b * r) for a, b in FOOT]
            + [(x + ARMPIT[0] * (out - x), y + ARMPIT[1])] + [(a, y + b) for a, b in UNDER]
            + [(x - PAD_IN, y + UNDER[1][1]), (x - PAD_IN, y + PAD[0][1])])
    bars = [hs.prism([(side * a, b) for a, b in half], 'z', z - BROAD, z + BROAD, *BOWED, hs.EDGE)
            .cut(hs.bar((side * out, r, z - 2.0 * BROAD), (side * out, r, z + 2.0 * BROAD), r)) for side in (-1.0, 1.0)]
    leg, foot = hs.mm(form.SIDE.outside), hs.mm(min(y for _z, y in form.SIDE.outline))
    for side in (-1.0, 1.0):                                                     # the leg's own room, its corner's round
        bars = [bar.cut(hs.block((side * hs.mm(form.SIDE.inside), side * leg), (foot, hs.ALL), (z - 2.0 * BROAD, z + 2.0 * BROAD)))
                .cut(hs.bar((side * leg, foot, z - 2.0 * BROAD), (side * leg, foot, z + 2.0 * BROAD), LEG_ROUND)) for bar in bars]
    out, under = heli_screws.screwed(hs.joined(bars), -x - HEADS, x + HEADS, ('skid',), fasteners.PASSED[3]), hs.mm(form.SIDE.outside) + UNDER_HEAD['skid']
    for along, up in form.SCREWS['skid']:                                        # a flat for each screw's head in the pad's slope
        for way in (1.0, -1.0):
            out = out.cut(hs.bar((way * under, hs.MM * up, hs.MM * along), (way * (under + HEADS), hs.MM * up, hs.MM * along), fasteners.CAP[3][0] + hs.AIR))
    return out


def packed():
    """How far out the packs' bays go, mm."""
    return 2.0 * hs.mm(form.PACK.half) + 1.5 * LIP + BAY_PLAY + BAY_PLAY


def beside():
    """How far out the walls go, mm."""
    return hs.mm(form.SIDE.inside) - PLAY


def decked():
    """How far out the deck goes, mm."""
    return packed() + EAVE


def _tray():
    """The deck: its floor, a lip either side of each pack and a stop ahead, two walls down inside the rails with a boss at each of their screws, the seats of the eyes' mount
    at their ends."""
    from tools.render import heli_held
    (half, long_, near_), (foot, thick, aft), wide = hs.mm((form.PACK.half, form.PACK.long, form.PACK.aft)), hs.mm(form.TRAY), beside()
    end, over, top = near_ + long_ + PAST, decked(), foot + thick
    line = [(-over, foot), (-wide, foot), (-wide, WALL_FOOT), (WALL - wide, WALL_FOOT), (WALL - wide, foot), (wide - WALL, foot), (wide - WALL, WALL_FOOT), (wide, WALL_FOOT), (wide, foot), (over, foot),
            (over, top), (-over, top)]
    (_x, eyes, ahead), (high, low) = hs.mm(form.EYES), SLOPED
    past = [(ahead + low, eyes + gimbal_eyes.WALLED[1]), (ahead + high, foot), (ahead + high, top + hs.THROUGH), (ahead, top + hs.THROUGH), (ahead, eyes + gimbal_eyes.WALLED[1])]
    out = hs.prism(line, 'z', *WALLED, hs.INNER, 0.0).cut(hs.prism(past, 'x', -hs.ALL, hs.ALL)).union(hs.block((-over, over), (foot, top), (aft, end)))
    lip = [(near_ + SOLDERED, top - hs.THROUGH), (near_ + SOLDERED, top), (near_ + SOLDERED + LIP_HIGH, top + LIP_HIGH), (end, top + LIP_HIGH), (end, top - hs.THROUGH)]
    for x in (packed() - LIP, -0.5 * LIP, -packed()):
        out = out.union(hs.prism(lip, 'x', x, x + LIP))                                             # up no faster than it goes ahead, for the print
    stop = hs.prism([(end, top - hs.THROUGH), (end, top + STOP), (end - LIP, top + STOP), (end - LIP - STOP, top), (end - LIP - STOP, top - hs.THROUGH)], 'x', -packed(), packed())
    out = out.union(stop).union(hs.block((-wide, wide), (WALL_FOOT, WALL_FOOT + thick), (WALLED[0], TIED[1])).cut(_tie_window(wide - WALL - TIE, WALL_FOOT + thick)))
    for side in (-1.0, 1.0):
        for z, y in form.SCREWS['rail']:
            out = out if hs.MM * z < WALLED[0] else out.union(hs.block((side * (wide - BOSS_IN), side * wide), (WALL_FOOT, hs.MM * y + BOSS), (hs.MM * z - BOSS, hs.MM * z + BOSS)))
        foot_ = [(side * (wide - MOUNTED), WALLED[1]), (side * wide, WALLED[1]), (side * wide, WALLED[1] - MOUNT_DEEP - MOUNTED), (side * (wide - MOUNTED), WALLED[1] - MOUNT_DEEP)]
        out = out.union(hs.prism(foot_, 'y', MOUNT_AT - MOUNT_HALF, MOUNT_AT + MOUNT_HALF))       # grown out of the wall no faster than it goes ahead
        out = out.cut(fasteners.seat((side * mount_out(), MOUNT_AT, WALLED[1]), (0.0, 0.0, -1.0), 3))
        ((a, b, c), (low, high)), half = WINDOW, 0.5 * (WINDOW[1][1] - WINDOW[1][0])
        line = [(a, high), (b, low), (c - half, low), (c, low + half), (c - half, high)]                # closed ahead to a point, for the print
        out = out.cut(hs.prism(line, 'x', side * (wide - 0.5 * WALL - 2.0), side * (wide + hs.THROUGH), 0.0, 3.0))
        for near, far in POCKETS:
            middle = side * (0.5 * LIP + BAY_PLAY + half)
            pocket = [(middle + way * POCKET_HALF, near_ + at) for way, at in ((-1.0, near), (1.0, near), (1.0, far - POCKET_HALF), (0.0, far), (-1.0, far - POCKET_HALF))]
            out = out.cut(hs.prism(pocket, 'y', foot - hs.THROUGH, top + hs.THROUGH, 0.0, hs.INNER))
    out = heli_held.walled(heli_held.floored(out.cut(_strapped(STRAP_ROOM))))
    return heli_screws.seated(out, hs.mm(form.SIDE.inside), ('rail',))


def _tie_window(half, top):
    """What is open behind the controller in the tie under `top`, `half` broad either way, closed ahead to a point, for the print: the tie grows out of the walls."""
    foot, aft, end = WALLED[0] - hs.THROUGH, TIED[0] - half, TIED[0]
    return hs.prism([(-half, foot), (half, foot), (half, aft), (0.0, end), (-half, aft)], 'y', WALL_FOOT - hs.THROUGH, top + hs.THROUGH)


def mount_out():
    """How far out the eyes' mount's screws stand, mm."""
    return beside() - 0.5 * MOUNTED


def pack_at(side):
    """Where a pack's middle is, out."""
    return side * (0.5 * LIP + BAY_PLAY + hs.mm(form.PACK.half))


def pack_up(side):
    """How high the pack on that side is, mm: the one of eight cells to the right, of seven to the left."""
    return hs.mm(form.PACK.up[int(side < 0.0)])


def _pack(side):
    """A pack in its bay: its cells under their shrink, the board they are soldered to at its after end, narrower."""
    (half, long_, aft), up = hs.mm((form.PACK.half, form.PACK.long, form.PACK.aft)), pack_up(side)
    low, middle = hs.mm(form.TRAY.foot + form.TRAY.thick), pack_at(side)
    cells = hs.block((middle - half, middle + half), (low, low + up), (aft + SOLDERED, aft + long_)).edges('|Z').fillet(ROUND).faces('>Z').edges().fillet(ROUND - 1.0)
    return cells.union(hs.block((middle + SOLDERED_IN - half, middle + half - SOLDERED_IN), (low + SOLDERED_IN, low + up - SOLDERED_IN), (aft, aft + SOLDERED + hs.THROUGH)))


def _strapped(more=0.0):
    """The two straps round the packs and through the deck, `more` mm broader every way: over the higher one to its inner edge, and down to the lower one's outer."""
    foot, thick, _tray_aft = hs.mm(form.TRAY)
    wide, inner, (high, low), out = packed(), 0.5 * LIP + BAY_PLAY, (foot + thick + pack_up(side) for side in (1.0, -1.0)), []
    for near, far in STRAPS:
        x, y = wide + STRAP + more, foot - STRAP - more
        ring = hs.prism([(-x, y), (x, y), (x, high + STRAP), (inner, high + STRAP), (-x, low + STRAP)], 'z', near - more, far + more)
        x = wide - more
        out.append(ring.cut(hs.prism([(-x, foot), (x, foot), (x, high), (inner, high), (-x, low)], 'z', near - hs.ALL, far + hs.ALL)))
    return hs.joined(out)


def _straps():
    return _strapped()


PARTS = {
    'side R': (_side, hs.CARBON, 'paht_cf'), 'side L': (lambda: _mirrored(_side()), hs.CARBON, 'paht_cf'), 'side screws': (_screws, hs.STEEL, 'steel'),
    'boom': (_boom, hs.CARBON, 'cf'), **{'boom clamp %d' % k: (lambda z=z: _clamp(z), hs.PRINT, 'paht_cf') for k, z in enumerate(form.CLAMPS)},
    'clamp screws': (_drawing, hs.STEEL, 'steel'),
    'tray': (_tray, hs.PRINT, 'paht_cf'),
    'pack R': (lambda: _pack(1.0), hs.CELLS, EIGHT_KG), 'pack L': (lambda: _pack(-1.0), hs.CELLS, SEVEN_KG), 'straps': (_straps, hs.WEAVE, STRAPS_KG),
    'skid R': (lambda: _skid(1.0), hs.CARBON, 'cf'), 'skid L': (lambda: _skid(-1.0), hs.CARBON, 'cf'),
    **{'bow %d' % k: (lambda z=z: _bow(z), hs.PRINT, 'paht_cf') for k, z in enumerate(form.BOWS.at)}}
