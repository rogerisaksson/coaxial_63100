"""The stock robot's form: limbs, trunk, head, hair and clothes, a mesh each in its segment's frame."""
import functools
import math

from coaxial.graphics import drape, drums, sneaker
from coaxial.graphics.lit import CORE, MESH, PAINTED, PLATE, SKIN, paint
from coaxial.graphics.panels import SHELL
from coaxial.graphics.shapes import ellipsoid, limb, loft
from machine.body.figure import ANKLE_H, FOREARM, HAIR_AT, HEM_AT, SHANK, THIGH, UPPER_ARM

#: A segment's own origin.
Z0 = (0.0, 0.0, 0.0)
_SIDES = (('left', 1.0), ('right', -1.0))


@functools.lru_cache(None)
def lazy_np():
    """numpy, imported at its first use: behind the OpenBLAS cap."""
    from coaxial.model.blocks import numpy as np
    return np


DENIM, TEE = (70, 98, 150), (178, 30, 40)
#: The cloth over the skin, m: loose, fitted and baggy; the hem's radii, its rise and lean; the leg's rings down.
LOOSE_M, FIT_M, BAGGY_M, HEM_R = 0.02, 0.008, 0.02, (0.052, 0.058, 0.004)
HEM_UP, HEM_LEAN = 0.029, 0.26
JEANS_LEG = ((0.01, 0.068, 0.072, -0.006), (-0.1, 0.062, 0.068, -0.008), (-0.2, 0.056, 0.062, -0.008),
             (HEM_UP - SHANK - ANKLE_H + HEM_AT, HEM_R[0], HEM_R[1], -HEM_R[2], HEM_LEAN))

#: The pads over the thigh, m, the thigh's radii at its ends and its sculpting; the inner pad and the cheek, where and how
#: large.
PAD_FULL_M = 0.002
THIGH_R, SCULPT_M, THIGH_AHEAD = (0.09 + PAD_FULL_M, 0.08, 0.058 + PAD_FULL_M), 0.018, 0.0
THIGH_BEHIND = 0.04
INNER_AT, INNER_R = (-0.036, -0.11, -0.008), (0.022, 0.055, 0.032)
CHEEK_AT, CHEEK_R = (0.056, -0.072, -0.078), (0.06, 0.056, 0.045)


def _wear():
    """Tee, sleeves, and jeans shells.

    known(form: the cloth's rings and their ends, the segments' frames, m)."""
    tee, denim, b = paint(TEE, True), paint(DENIM, True), BAGGY_M - 0.012
    seat = [(-0.12, 0.095, 0.05, 0.1), (-0.1, 0.11, 0.06, 0.112), *_SEAT]
    out = [('cloth_tee', 'torso', Z0, loft(drape.fine('cloth_tee', _draped()), tee, poles=(HEM_Y - 0.01, 0.378))),
           ('cloth_seat', 'pelvis', Z0, loft(drape.fine('cloth_seat', (
               [_hung(*r) for r in seat] + [(0.11, 0.118, 0.084)])), denim, poles=(-0.135, 0.118)))]
    for side, x in _SIDES:
        out += [(f'cloth_{side}_bust', 'torso', (BUST_AT[0] * x, BUST_AT[1], BUST_AT[2] + b),
                 ellipsoid(Z0, tuple(r + LOOSE_M / 2.0 for r in BUST_R), tee, rows=8)),
                (f'cloth_{side}_inner', f'{side}_thigh', (INNER_AT[0] * x, INNER_AT[1], INNER_AT[2]),
                 ellipsoid(Z0, tuple(r + FIT_M for r in INNER_R), denim, rows=8)),
                (f'cloth_{side}_sleeve', f'{side}_upper_arm', Z0, loft(drape.fine(f'cloth_{side}_sleeve', (
                    [(0.022, 0.05, 0.052), (-0.01, 0.066, 0.063), (-0.07, 0.064, 0.06),
                     (-0.13, 0.06, 0.056)])), tee, poles=(0.05, -0.133))),
                (f'cloth_{side}_thigh', f'{side}_thigh', Z0,
                 limb(THIGH, THIGH_R[0] + FIT_M, THIGH_R[1] + FIT_M, THIGH_R[2] + LOOSE_M,
                      denim, bulge_at=0.22, out=x * SCULPT_M, ahead=THIGH_AHEAD, behind=THIGH_BEHIND)),
                (f'cloth_{side}_shin', f'{side}_shank', Z0, loft(drape.fine(f'cloth_{side}_shin', (
                    [(0.03, 0.068 + PAD_FULL_M, 0.068 + PAD_FULL_M),
                     (0.0, 0.074 + PAD_FULL_M, 0.074 + PAD_FULL_M), (-0.06, 0.073, 0.072),
                     (-HEM_AT, 0.07, 0.074)])), denim, poles=(0.045, -HEM_AT - 0.01))),
                (f'cloth_{side}_leg', f'{side}_shank', ((f'{side}_hem_x', 'x', 1), (f'{side}_hem_z', 'z', 1)),
                 (0.0, -HEM_AT, 0.0), loft(JEANS_LEG, denim, poles=(0.02, JEANS_LEG[-1][0] - 0.02)))]
    return out


#: The seat's rings of the jeans, m: height, half width, depths behind and ahead.
_SEAT = ((-0.07, 0.148, 0.084, 0.126), (-0.03, 0.18, 0.096, 0.157), (0.02, 0.178, 0.096, 0.159),
         (0.07, 0.146, 0.088, 0.116))
#: The torso's rings, (y, rx, rz): the tee hangs on them.
_TORSO = ((-0.045, 0.094, 0.066), (0.0, 0.098, 0.069), (0.047, 0.102, 0.072), (0.093, 0.112, 0.079),
          (0.149, 0.122, 0.082), (0.205, 0.126, 0.083), (0.26, 0.13, 0.078), (0.307, 0.132, 0.07),
          (0.344, 0.118, 0.062), (0.372, 0.086, 0.055), (0.39, 0.052, 0.046))
#: Waistband in torso frame, (y, rx, front, back); fitted tee EASE_M off body.
HEM_Y = -0.035
_HIPS = ((HEM_Y, 0.118, 0.084, 0.084), (-0.012, 0.118, 0.084, 0.084))
EASE_M = 0.008


def _hung(y, rx, front, back):
    return (y, rx, (front + back) / 2.0, (front - back) / 2.0)


def _draped():
    """Fitted tee rings: EASE_M off torso, over bust, hem over waistband.

    known(form: the folds' room under the bust and the neck's rings, m)."""
    bust = BUST_AT[2] + BUST_R[2] + LOOSE_M / 2.0
    out = [_hung(y, rx + EASE_M, front + EASE_M, back + EASE_M) for y, rx, front, back in _HIPS]
    for y, rx, rz in _TORSO[1:9]:
        front = bust if abs(y - BUST_AT[1]) <= BUST_R[1] else rz
        out.append(_hung(y, rx + EASE_M, max(front, out[-1][2] + out[-1][3] - 0.03) + EASE_M, rz + EASE_M))
    return out + [(0.37, 0.094, 0.062), (0.384, 0.066, 0.054)]


#: The head's centre over its joint, m, the colours of its parts, the parting's depth, m, and the balayage's power.
HEAD_Y = 0.095
HAIR, HAIR_ENDS, LIPS, EYES = (118, 80, 52), (222, 168, 100), (192, 112, 112), (46, 46, 58)
PART_M, BALAYAGE = 0.004, 1.2
#: The robot's ponytail: gathered at the occiput, hanging behind the neck.
HAIR_FALL = ((0.085, 0.030, 0.026, -0.082), (0.05, 0.030, 0.026, -0.094), (0.0, 0.028, 0.024, -0.098),
             (-0.06, 0.026, 0.022, -0.100), (-0.12, 0.020, 0.016, -0.102))
#: Skull radii and centre; hair cap HAIR_M over skull to hairline.
SKULL_R, SKULL_Z, HAIR_M, HAIRLINE = (0.07, 0.104, 0.09), 0.012, 0.02, 0.65
BUST_AT, BUST_R = (0.056, 0.208, 0.062), (0.062, 0.056, 0.052)
HUNG = (('hair_x', 'x', 1), ('hair_z', 'z', 1))


def _features():
    """The face's parts, the ears and the hair: known(form: each one's place on the head and its half axes, m)."""
    out = [('nose', 'head', Z0, ellipsoid((0.0, HEAD_Y - 0.004, 0.1), (0.011, 0.022, 0.016), SKIN, rows=6)),
           ('lips', 'head', Z0, ellipsoid((0.0, HEAD_Y - 0.048, 0.094), (0.02, 0.007, 0.01), paint(LIPS), rows=6)),
           ('hair', 'head', Z0, _cap()),
           ('hair_fall', 'head', HUNG, HAIR_AT, _hair(HAIR_FALL, 0.0, 0.03))]
    for side, x in _SIDES:
        out += [(f'{side}_ear', 'head', Z0,
                 ellipsoid((0.071 * x, HEAD_Y - 0.004, 0.006), (0.009, 0.028, 0.018), SKIN, rows=6)),
                (f'{side}_eye', 'head', Z0,
                 ellipsoid((0.029 * x, HEAD_Y + 0.016, 0.092), (0.013, 0.006, 0.006), paint(EYES), rows=6))]
    return out


def _cap():
    """Hair cap rings HAIR_M over skull from ear level to crown, clipped to hairline.

    known(form: its rings' heights, shares of the skull's, and its ends, m)."""
    rx, ry, rz = (r + HAIR_M for r in SKULL_R)
    rings = []
    for k in range(9):
        u = -0.2 + 1.15 * k / 8.0
        s = math.sqrt(max(0.0, 1.0 - u * u))
        s_line = math.sqrt(max(0.0, 1.0 - HAIRLINE * HAIRLINE))
        front = min(SKULL_Z + rz * s, (SKULL_Z + rz * s_line) * min(1.0, (u + 0.2) / (HAIRLINE + 0.2)))
        back = SKULL_Z - rz * s
        rings.append((HEAD_Y + u * ry, rx * s, (front - back) / 2.0, (front + back) / 2.0 - PART_M))
    return loft(rings, paint(HAIR), poles=(rings[0][0] - 0.02, HEAD_Y + ry + 0.004))


def _hair(rings, x, crown):
    ax, ay, az = HAIR_AT
    top, end = rings[0][0] - ay, rings[-1][0] - ay
    corners, triangles, uv, materials = loft(
        [(y - ay, rx, rz, z - az) for y, rx, rz, z in rings], lambda c: _balayage(c, top, end),
        poles=(top + crown, end - 0.01))
    corners[:, 0] += x - ax
    return corners, triangles, uv, materials


def _balayage(corners, top, end):
    np = lazy_np()
    u = np.clip((top - corners[:, 1]) / (top - end), 0.0, 1.0)[:, None] ** BALAYAGE
    rgb = (np.asarray(HAIR) * (1.0 - u) + np.asarray(HAIR_ENDS) * u).astype(int)
    return PAINTED | rgb[:, 0] << 16 | rgb[:, 1] << 8 | rgb[:, 2]


def _face(corners):
    """The head's materials, skin where its face is: known(form: where that starts and ends, m)."""
    np = lazy_np()
    y, z = corners[:, 1] - HEAD_Y, corners[:, 2] - 0.012
    return np.where((z > 0.028) & (y < 0.07) & (y > -0.12), SKIN, SHELL)


def _core(corners):
    """The torso's materials, the core's light between the breasts: known(form: where it shows, m)."""
    np = lazy_np()
    return np.where((corners[:, 1] > 0.03) & (corners[:, 1] < 0.10) & (corners[:, 2] > 0.035),
                    CORE, SHELL)


def figure_meshes():
    """({segment: mesh}, [(name, parent, offset, mesh), ...]) for the figure and extra parts.

    known(form: each part's rings, half axes and place, m)."""
    pelvis = loft([(-0.10, 0.06, 0.05), (-0.07, 0.135, 0.097, -0.0215),
                   (-0.03, 0.168, 0.115, -0.0275), (0.02, 0.166, 0.117, -0.0295), (0.07, 0.14, 0.092, -0.012),
                   (0.11, 0.114, 0.074), (0.13, 0.098, 0.068)], SHELL, poles=(-0.115, 0.14))
    torso = loft(list(_TORSO), _core, poles=(-0.055, 0.40))
    meshes = {'pelvis': pelvis, 'torso': torso,
              'neck': loft([(0.0, 0.055, 0.052), (0.035, 0.05, 0.048), (0.07, 0.05, 0.048)],
                           SKIN, poles=(-0.01, 0.075)),
              'head': ellipsoid((0.0, HEAD_Y, SKULL_Z), SKULL_R, _face, rows=12)}
    extra = [('jaw', 'head', Z0, ellipsoid((0.0, 0.042, 0.03), (0.047, 0.048, 0.056), SKIN))] + _features()
    for side, x in _SIDES:
        for tag, par, (ax, ay, az), rad, mat in (
                ('bust', 'torso', BUST_AT, BUST_R, SHELL), ('cheek', 'pelvis', CHEEK_AT, CHEEK_R, SHELL),
                ('inner', f'{side}_thigh', INNER_AT, INNER_R, SHELL)):
            extra.append((f'{side}_{tag}', par, (ax * x, ay, az), ellipsoid(Z0, rad, mat, rows=8)))
        meshes.update({
            f'{side}_upper_arm': limb(UPPER_ARM, 0.04, 0.038, 0.040 + PAD_FULL_M, MESH, flat=0.95),
            f'{side}_forearm': limb(FOREARM, 0.040 + PAD_FULL_M, 0.028, 0.02, MESH, flat=0.9),
            f'{side}_hand': ellipsoid((0.0, -0.043, 0.004), (0.014, 0.047, 0.032), SHELL, rows=8),
            f'{side}_fingers': ellipsoid((0.0, -0.035, 0.0), (0.011, 0.042, 0.028), SHELL, rows=8),
            f'{side}_thigh': limb(THIGH, THIGH_R[0], THIGH_R[1], THIGH_R[2], MESH, bulge_at=0.22,
                                  out=x * SCULPT_M, ahead=THIGH_AHEAD, behind=THIGH_BEHIND),
            f'{side}_shank': limb(SHANK, 0.06 + PAD_FULL_M, 0.062, 0.034, PLATE, bulge_at=0.3, ahead=0.008),
            **sneaker.feet(side)})
        extra += sneaker.soles(side)
    return meshes, extra + drums.stages() + drums.covers() + _wear()
