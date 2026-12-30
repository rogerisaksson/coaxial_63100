"""The 700 class helicopter's rotor as CAD solids: swashplate, rods, head, blades.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    rod(bearing)             # a servo's rod: (its foot on the horn, its head under the swashplate's ball), mm, laid ahead of the mast
    hub_bored()              # the hole of the bolt that holds the head on the mast

The swashplate's standing ring is held by the three servos' rods; its star turns in it with the mast and stands a ball under each blade's
arm, so that a blade's link runs steep. A blade is a loft of symmetric sections.
"""
import math

from machine.aircraft.heli_form import form, linkage
from machine.body import mechatronics
from tools.render import ball_links, cad_shapes as hs, fasteners, honeycombs
from tools.render.heli_crowns import AHEAD, BACK, starred

#: What a maker says a main blade weighs, kg, and the hub's two sleeves of acetal do.
BLADE_KG, SLEEVES_KG = float(mechatronics.crafts()['heli700']['blade_kg']), 0.0032
#: A servo's horn's thickness; how much of it is taken off about its ball, on the inner side, that goes by the frame's web, mm.
HORN_DEEP, HORN_THIN = 3.5, 1.2
#: The swashplate's standing ring's bore, a bearing's seat; its star's hub in that, and how far the hub goes down in the ring; how far within the ring's
#: faces the bearing lies; the ring's bosses about its balls' pins; the star's arms' radius, mm.
RING_BORE, STAR_HUB, STAR_DOWN, BEARING_IN, RING_BOSS, STAR_ARM = 18.5, 15.0, 8.0, 1.5, 4.0, hs.mm(linkage.STAR_ARM)
#: The ball the star tilts on, that slides on the mast: its radius, half its height, its play, its room on the mast, mm.
TILTS, TILTS_HALF, TILTS_PLAY, MAST_ROOM = 12.0, 7.5, 0.1, 0.05
#: The head's hub: half its breadth, height and length, its corners' round; the neck under it the mast's end is held in: its radius, how far down under the
#: spindle it goes, and how far under that the bolt across both is, mm.
HUB, HUB_ROUND, NECK_R, NECK_DOWN, BOLT_DOWN = form.Point(x=19.0, y=12.0, z=12.5), 5.0, 13.0, 26.0, 19.0
#: The spindle's half length and radius: a blade bends it by 100 N m, 590 MPa. The hard sleeves it sits in at either end of the hub: from and to, their radius.
SPINDLE, SPINDLE_R, SLEEVE, SLEEVE_R = 46.0, 6.0, (11.0, 19.0), 9.0
#: A grip on the spindle: from and to where it is round, its radius, its bore, how deep that is; from where it is square, half its square, how far that goes past
#: the blade's bolt; its bearings in that bore, from and to: two about the spindle, one that holds the blade's pull against a washer; that one's radius and
#: thickness, its screw's size and length; the blade's slot: from and to off the bolt, half its height; the bolt's radius, mm.
GRIP, GRIP_R, GRIP_BORE, BORED, SQUARE, SQUARE_HALF, PAST = (20.0, 56.0), 12.5, 9.0, 54.0, 50.0, 11.0, 8.0
BEARINGS, WASHER_R, WASHER, END_SCREW, END_LONG = ((21.0, 25.0), (30.0, 34.0), (40.5, 45.5)), 8.5, 1.5, 5, 25.0
SLOT, SLOT_HALF, BOLT = (-14.0, 9.0), 6.05, 2.5
#: How far the blade's bolt's thread goes on for its nut, mm.
NUT = 4.0
#: A grip's arm: out along the blade from and to, ahead of the spindle from and to, half its height, mm.
ARM, ARM_AHEAD, ARM_HALF = (41.5, 50.0), (9.0, 25.0), 4.5
#: A rod's head's room beside what its ball stands on, mm.
ROD_ROOM = 0.5
#: A main blade's sections off its bolt and off its tip: (how far, mm; its share of the chord; how far swept back, mm; how many times as thick).
ROOT = ((-9.0, 0.42, 0.0, 3.84), (12.0, 0.50, 0.0, 3.20), (40.0, 0.72, 0.0, 1.60), (80.0, 1.0, 0.0, 1.0))
TIP = ((-45.0, 0.89, 0.0, 1.0), (-14.0, 0.86, 4.0, 1.0), (0.0, 0.60, 12.0, 1.08))
#: How many steps a section's either side is told in, and where along its chord a blade turns.
STEPS, QUARTER = 14, 0.25


def _horn(bearing):
    """A servo's horn on its shaft, level, the ball at its tip."""
    tip, _head = rod(bearing)
    horn = hs.mm(form.SERVOS.horn)
    within = horn - 0.5 * HORN_DEEP
    out = ball_links.horn((0.0, tip[1], horn), (tip[0], tip[1], horn), AHEAD, HORN_DEEP)
    out = out.cut(hs.bar((tip[0], tip[1], within - hs.THROUGH), (tip[0], tip[1], within + HORN_THIN), ball_links.TIP_R + hs.THROUGH))
    return starred(out.union(ball_links.stud(tip, BACK, hs.mm(linkage.BALL_OUT))), bearing)


def rod(bearing):
    """A servo's rod laid ahead of the mast (`linkage.rod`): its two balls' places, mm."""
    return tuple(tuple(hs.mm(end)) for end in linkage.rod(bearing))


def _rod(bearing):
    """A servo's rod, at its place in the star."""
    foot, head = rod(bearing)
    return starred(ball_links.strung(foot, head, AHEAD, AHEAD), bearing)


def _ring():
    """The swashplate's standing ring on its three balls."""
    r, y, half, ball = hs.mm(form.SWASH[:4])
    out, balls = hs.disc(r, y - half, y, RING_BORE), y - 0.5 * half
    for bearing in form.SERVOS.bearings:
        boss = hs.bar((0.0, balls, r - RING_BOSS), (0.0, balls, ball - ball_links.HEAD_HALF - ROD_ROOM), RING_BOSS)
        out = out.union(starred(boss.union(ball_links.stud((0.0, balls, ball), BACK, RING_BOSS + ball_links.HEAD_HALF)), bearing))
    return out


def _star():
    """The star that turns in the ring, an arm and a ball for each blade."""
    y, half = hs.mm(form.SWASH.y), hs.mm(form.SWASH.half)
    star = hs.disc(STAR_HUB, y - STAR_DOWN, y + half)
    for side in (1.0, -1.0):
        at = hs.mm(linkage.star_ball(side))
        long = math.hypot(at[0], at[2])
        within = 1.0 - (ball_links.HEAD_HALF + ROD_ROOM) / long
        star = star.union(hs.bar((0.0, at[1], 0.0), (within * at[0], at[1], within * at[2]), STAR_ARM)).union(
            ball_links.stud(at, (-at[0], 0.0, -at[2]), ball_links.HEAD_HALF + STAR_ARM))
    return star.cut(hs.ball((0.0, y, 0.0), TILTS + TILTS_PLAY)).cut(hs.disc(TILTS - 2.0, 0.0, hs.ALL))


def _tilts():
    """The ball the star tilts on, sliding on the mast."""
    y = hs.mm(form.SWASH.y)
    return hs.ball((0.0, y, 0.0), TILTS).intersect(hs.disc(TILTS, y - TILTS_HALF, y + TILTS_HALF)).cut(hs.disc(hs.mm(form.MAST.r) + MAST_ROOM, 0.0, hs.ALL))


def _ring_bearing():
    """The bearing between the standing ring and the star."""
    y, half = hs.mm(form.SWASH.y), hs.mm(form.SWASH.half)
    return hs.disc(RING_BORE, y - half + BEARING_IN, y - BEARING_IN, STAR_HUB)


def _spindle():
    """The bar through the hub over the mast's end, the blades' grips on it."""
    y = hs.mm(form.DISC)
    out = hs.bar((-SPINDLE, y, 0.0), (SPINDLE, y, 0.0), SPINDLE_R)
    for side in (1.0, -1.0):
        out = out.cut(hs.bar((side * SPINDLE, y, 0.0), (side * SLEEVE[0], y, 0.0), 0.5 * END_SCREW))
    return out


def _hub():
    """The hub: a block about the spindle and its sleeves, a neck under it the mast's end goes up in."""
    y = hs.mm(form.DISC)
    out = hs.block((-HUB.x, HUB.x), (y - HUB.y, y + HUB.y), (-HUB.z, HUB.z)).edges('|Y').fillet(HUB_ROUND).union(hs.disc(NECK_R, y - NECK_DOWN, y - HUB.y + hs.THROUGH))
    out = out.cut(hs.disc(hs.mm(form.MAST.r), 0.0, hs.mm(form.MAST.top))).cut(hs.bar((-hs.ALL, y, 0.0), (hs.ALL, y, 0.0), SPINDLE_R))
    for side in (1.0, -1.0):
        out = out.cut(hs.bar((side * SLEEVE[0], y, 0.0), (side * hs.ALL, y, 0.0), SLEEVE_R))
    return out.cut(hub_bored())


def _sleeves():
    """The two sleeves of hard acetal the spindle sits in: all the give the head has."""
    return hs.joined(_ringed(side, *SLEEVE) for side in (1.0, -1.0))


def _ringed(side, near, far, r=SLEEVE_R):
    """A ring about the spindle, from and to out along it."""
    y = hs.mm(form.DISC)
    return hs.bar((side * near, y, 0.0), (side * far, y, 0.0), r).cut(hs.bar((-hs.ALL, y, 0.0), (hs.ALL, y, 0.0), SPINDLE_R))


def _borne(side):
    """A grip's bearings on the spindle, the washer that holds the blade's pull and its screw in the spindle's end."""
    y, out = hs.mm(form.DISC), [_ringed(side, near, far, GRIP_BORE) for near, far in BEARINGS]
    washer = hs.bar((side * SPINDLE, y, 0.0), (side * (SPINDLE + WASHER), y, 0.0), WASHER_R).cut(hs.bar((0.0, y, 0.0), (side * hs.ALL, y, 0.0), fasteners.PASSED[END_SCREW]))
    return hs.joined([*out, washer, fasteners.capped((side * (SPINDLE + WASHER), y, 0.0), (-side, 0.0, 0.0), END_SCREW, END_LONG)])


def _bolted():
    """How far out a main blade's bolt is."""
    return hs.mm(form.ROTOR - form.MAIN_BLADE.length)


def _grip(side):
    """A blade's grip: round on the spindle, square to the blade's slot."""
    y, bolt = hs.mm(form.DISC), _bolted()
    out = hs.bar((side * GRIP[0], y, 0.0), (side * GRIP[1], y, 0.0), GRIP_R)
    out = out.union(hs.block((side * SQUARE, side * (bolt + PAST)), (y - SQUARE_HALF, y + SQUARE_HALF), (-SQUARE_HALF, SQUARE_HALF)))
    out = out.cut(hs.block((side * (bolt + SLOT[0]), side * (bolt + SLOT[1])), (y - SLOT_HALF, y + SLOT_HALF), (-hs.ALL, hs.ALL)))
    out = out.cut(hs.bar((side * (GRIP[0] - hs.THROUGH), y, 0.0), (side * BORED, y, 0.0), GRIP_BORE))
    return out.cut(hs.bar((side * bolt, 0.0, 0.0), (side * bolt, hs.ALL, 0.0), BOLT))


def _blade_bolt(side):
    """The bolt a blade hangs on, its nut under the grip."""
    y, x = hs.mm(form.DISC), side * _bolted()
    out = fasteners.capped((x, y + SQUARE_HALF, 0.0), (0.0, -1.0, 0.0), 5, 2.0 * SQUARE_HALF + NUT)
    return out.union(fasteners.nut((x, y - SQUARE_HALF, 0.0), (0.0, -1.0, 0.0), 5))


def hub_bored():
    """The hole of the hub's bolt, through its neck and the mast."""
    y = hs.mm(form.DISC) - BOLT_DOWN
    return hs.bar((0.0, y, -NECK_R - hs.THROUGH), (0.0, y, NECK_R + hs.THROUGH), fasteners.PASSED[4])


def _hub_bolt():
    """The bolt that holds the hub on the mast, across both, its nut behind."""
    y = hs.mm(form.DISC) - BOLT_DOWN
    out = fasteners.capped((0.0, y, NECK_R), (0.0, 0.0, -1.0), 4, 2.0 * NECK_R + NUT)
    return out.union(fasteners.nut((0.0, y, -NECK_R), (0.0, 0.0, -1.0), 4))


def _arm(side):
    """A grip's arm, out ahead of its blade, and the ball it holds its link by, on its inner side."""
    y, at = hs.mm(form.DISC), hs.mm(linkage.arm_ball(side))
    out = hs.block((side * ARM[0], side * ARM[1]), (y - ARM_HALF, y + ARM_HALF), (side * ARM_AHEAD[0], side * ARM_AHEAD[1]))
    return out.union(ball_links.stud(at, (side, 0.0, 0.0), side * ARM[0] - side * at[0] + ball_links.HEAD_HALF)).cut(_grip(side))


def _link(side):
    """The link between a grip's arm and the star."""
    low = hs.mm(linkage.star_ball(side))
    return ball_links.strung(hs.mm(linkage.arm_ball(side)), low, (1.0, 0.0, 0.0), (low[0], 0.0, low[2]))


def foil(chord, thick):
    """A symmetric NACA section [(ahead, up)] mm, `thick` of its chord, its trailing edge a tenth of that blunt: known(NACA's four digits)."""
    def half(u):
        return 5.0 * thick * chord * (0.2969 * math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u ** 3 - 0.1015 * u ** 4)
    us = [0.5 * (1.0 - math.cos(math.pi * k / STEPS)) for k in range(STEPS + 1)]
    return [((QUARTER - u) * chord, half(u)) for u in us[::-1]] + [((QUARTER - u) * chord, -half(u)) for u in us[1:]]


def lofted(rings):
    """The solid through sections of corners, mm, by ruled faces (`honeycombs.cq_loft`)."""
    import cadquery as cq
    import numpy as np
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.array(rings) / hs.MM))


def _blade(side):
    """A main blade: thick at its bolt, one section along its span, its tip swept back."""
    chord, y, bolt, tip = hs.mm(form.MAIN_BLADE.chord), hs.mm(form.DISC), _bolted(), hs.mm(form.ROTOR)
    rings = [[(side * at, y + v, side * (u - back)) for u, v in foil(share * chord, times * form.MAIN_BLADE.thick)]
             for at, share, back, times in [(bolt + off, *more) for off, *more in ROOT] + [(tip + off, *more) for off, *more in TIP]]
    return lofted(rings).cut(hs.bar((side * bolt, 0.0, 0.0), (side * bolt, hs.ALL, 0.0), BOLT))


PARTS = {
    'swashplate': (_ring, hs.METAL, 'aluminium'), 'swash star': (_star, hs.STEEL, 'aluminium'), 'swash ball': (_tilts, hs.STEEL, 'steel'),
    'swash bearing': (_ring_bearing, hs.STEEL, 'steel'), 'hub': (_hub, hs.METAL, 'aluminium'),
    'spindle': (_spindle, hs.STEEL, 'steel'), 'hub bolt': (_hub_bolt, hs.STEEL, 'steel'), 'hub sleeves': (_sleeves, hs.BLADE, SLEEVES_KG),
    **{'horn %.0f' % at: (lambda at=at: _horn(at), hs.METAL, 'aluminium') for at in form.SERVOS.bearings},
    **{'rod %.0f' % at: (lambda at=at: _rod(at), hs.PRINT, 'aluminium') for at in form.SERVOS.bearings},
    **{'%s %s' % (name, word): (lambda make=make, side=side: make(side), ink, of) for word, side in (('R', 1.0), ('L', -1.0)) for name, make, ink, of in (
        ('grip', _grip, hs.METAL, 'aluminium'), ('arm', _arm, hs.METAL, 'aluminium'), ('link', _link, hs.PRINT, 'aluminium'),
        ('blade bolt', _blade_bolt, hs.STEEL, 'steel'), ('grip bearings', _borne, hs.STEEL, 'steel'), ('blade', _blade, hs.BLADE, BLADE_KG))}}
