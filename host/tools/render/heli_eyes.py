"""The 700 class helicopter's two eyes: the crafts' camera on its gimbal, on a wall in the nose.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}, looking straight ahead

The gimbal is every craft's (`gimbal_eyes`), its axes crossing ahead of the packs, amid the dome it looks out of. That dome is the bubble's (`heli_shells`), and the bubble goes off ahead over all
of it: nothing of the eyes hangs in it, no wire goes to it. They stand on a mount, a wall across the nose under all that turns, screwed on the ends of the deck's walls; the bubble lies round that on
a soft ring.
"""
import functools

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, craft_inks, fasteners, gimbal_eyes, heli_canopy, heli_frame, honeycombs

#: The mount: how thick it is; the soft ring round it; its holes for the air and the lead: how far aside and how far under the axes, their radius, mm.
PLATE, SOFT, HOLES, HOLE = heli_frame.MOUNT, 1.2, ((41.0, -30.0), (-41.0, -30.0), (-24.0, -42.0), (24.0, -42.0), (0.0, -44.0)), 5.0
#: What the makers' inks are, by the pieces' own (`gimbal_eyes.laid`); what the prints among them are printed of.
INKS = {'printed': hs.PRINT, 'black': hs.BLADE, 'steel': hs.STEEL, 'lens': craft_inks.LENS, 'lit': craft_inks.LIT, 'mask': (24, 92, 160), 'plug': (222, 222, 214), 'chip': (28, 28, 30)}
#: What is bought of them, kg, besides what the gimbal tells: a servo's horn, a handful of its screws; the camera's board is told with its lenses.
KG = {**gimbal_eyes.KG, **dict.fromkeys(('eye pan horn', 'eye tilt horn'), 0.0003), 'eye screws': 0.001, **dict.fromkeys(('eye board', 'eye plugs', 'eye chips', 'eye lenses', 'eye lit'), 0.0001)}
#: Where the eyes' lead leaves the pan's servo, off the axes: at its case's end, under its ear.
LEAD = (14.6, -35.3, 0.0)


def middle():
    """Where the eyes' two axes cross, the dome's middle, mm."""
    return hs.mm(form.EYES)


def at_middle(solid):
    """What is made about the crossing, there."""
    return solid.translate(tuple(middle()))


def _ringed(within, near, far):
    """The canopy's inside `within` mm in from its skin, from `near` to `far` along it, under all that turns."""
    import cadquery as cq
    import numpy as np
    z = np.array((near, far)) / hs.MM
    ring = heli_canopy.corners(z, within / hs.MM)
    whole = cq.Workplane('XY').add(honeycombs.cq_loft(np.concatenate([ring, np.broadcast_to(z[:, None, None], (*ring.shape[:2], 1))], 2)))
    return whole.intersect(hs.block((-hs.ALL, hs.ALL), (0.0, middle()[1] + gimbal_eyes.WALLED[1]), (0.0, hs.ALL)))


def led():
    """Where the eyes' lead comes out of the pan's servo."""
    return tuple(a + b for a, b in zip(middle(), LEAD))


def _screws_at():
    return [(side * heli_frame.mount_out(), heli_frame.MOUNT_AT) for side in hs.SIDES]


def _mount():
    """The mount: its wall, holes in that, the two ribs the pan's servo hangs its ears on; printed lying on its after side."""
    back, (_x, y, _z) = heli_frame.WALLED[1], middle()
    out = _ringed(hs.mm(form.EDGE) + SOFT, back, back + PLATE)
    for x, under in HOLES:
        out = out.cut(hs.bar((x, y + under, 0.0), (x, y + under, hs.ALL), HOLE))
    for x, up in _screws_at():
        out = out.cut(hs.bar((x, up, 0.0), (x, up, hs.ALL), fasteners.PASSED[3]))
    return out.union(at_middle(gimbal_eyes.ribs(gimbal_eyes.WALLED[0] - 0.5 * PLATE)))


def _soft():
    """The soft ring round the mount that the bubble lies on."""
    back, skin = heli_frame.WALLED[1], hs.mm(form.EDGE)
    return _ringed(skin, back, back + PLATE).cut(_ringed(skin + SOFT, back - hs.THROUGH, back + PLATE + hs.THROUGH))


def _held():
    """The mount's screws into the walls' ends, and their inserts."""
    back = heli_frame.WALLED[1]
    return hs.joined(solid for x, up in _screws_at() for solid in (fasteners.capped((x, up, back + PLATE), (0.0, 0.0, -1.0), 3, PLATE + fasteners.BITES), fasteners.insert((x, up, back), (0.0, 0.0, -1.0), 3)))


def _piece(name):
    """A piece of the crafts' eyes, in the nose."""
    return gimbal_eyes.laid(*middle()[1:])[name][2]


#: The crafts' eyes' pieces by name: their inks and what they weigh are told without the kernel.
PIECES = {'eye pan': 'black', 'eye pan horn': 'plug', 'eye tray': 'printed', 'eye tilt': 'black', 'eye tilt horn': 'plug', 'eye cradle': 'printed', 'eye mask': 'printed', 'eye lit': 'lit', 'eye screws': 'steel',
          'eye board': 'mask', 'eye plugs': 'plug', 'eye chips': 'chip', 'eye barrels': 'black', 'eye lenses': 'lens'}
PARTS = {'eye mount': (_mount, hs.PRINT, 'paht_cf'), 'eye ring': (_soft, hs.SOFT, 'tpu_68d'), 'mount screws': (_held, hs.STEEL, 'steel'),
         **{name: (functools.partial(_piece, name), INKS[ink], KG.get(name, 'paht_cf')) for name, ink in PIECES.items()}}
