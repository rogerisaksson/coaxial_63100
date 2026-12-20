"""A bought unit's fit as the library states it: its drums, its mount, its joint's parts' mass.

    body, hub = fits.drums(row, long_m)     # ((radius, length) m of its still body, of its joint's hub)
    wall, wind = fits.hung(row)             # the front wall it hangs in m; rad it winds there at its momentary torque
    kg = fits.mass(row, hub)                # what the joint is fitted with, at its least sizes

A unit bought with a nose (`gearboxes.toml`: `nose_m`) stands still in its housing and bears none of its joint's
loads. The unit's body hangs in the housing's front wall by its own screws (`mount`), each through a bush of hard
elastomer: no rigid seat, the torque through the bushes, a wall as thick as their strain asks and as keeps the
unit from winding more than its gearbox's own play at its momentary torque (`bushes.mounted`).
The fit's figures are `materials.toml`'s (`[bushes]`, the print's least wall, a thread's bore); the drums and the
mass the solver's (`drivetrain.nosed`, `drivetrain.fitted`).
"""
import math

from machine.body import mechatronics
from machine.solver import bushes, drivetrain

_MAT = mechatronics.materials()
_TOLD = _MAT['bushes']
#: The step a wall is thickened by, m; the thread a keeper's ties are (`[fasteners]`).
STEP_M, TIE = 0.0005, 'M4'
#: The fit's figures, m: the unit's play, the print's least wall, the elastomer's layer, the journal's band, the
#: bush's wall, a face's least width, the disc on the unit's flange.
FIT: tuple[float, float, float, float, float, float, float] = (
    float(_TOLD['play_m']), float(_MAT['print_wall_m']), float(_TOLD['pad_m']), float(_TOLD['band_m']),
    float(_TOLD['wall_m']), float(_TOLD['least_m']), float(_TOLD['disc_m']))
#: The elastomer's modulus, Pa, and the strain it bears on end; kg/m3 of the print, the bush, the elastomer, steel
#: and the disc's aluminium.
SOFT, STRAIN = 1e6 * float(_TOLD['elastomer'][0]), float(_TOLD['elastomer'][1])
DENSE: tuple[float, float, float, float, float] = (
    float(_MAT['paht_cf_kg_m3']), float(_TOLD['kg_m3']), float(_TOLD['elastomer'][2]), float(_MAT['steel_kg_m3']),
    float(_MAT['aluminium_kg_m3']))


def hung(row):
    """(the front wall a unit hangs in m, how far it winds there rad at its momentary torque): the gearbox row's
    `mount` screws through elastomer bushes in that wall, the wall no thinner than a print's least - a row that
    states no mount in that least wall, unwound."""
    if 'mount' not in row:
        return FIT[1], 0.0
    count, circle, thread = row['mount']
    spot = (float(row['shock_nm']), int(count), 0.5 * float(circle), 1e-3 * float(_MAT['fasteners'][thread][0]), SOFT)
    wall = bushes.mounted(*spot, STRAIN, math.radians(float(row['backlash_deg'])), pad=FIT[2], least=FIT[1], step=STEP_M)
    return wall, bushes.wound(*spot, FIT[2], wall)


def drums(row, long_m):
    """((radius, length) m of the unit's still body, of its joint's hub) - `row` its gearbox's, `long_m` its
    whole length, motor and gearbox (`drivetrain.nosed`)."""
    return drivetrain.nosed(row['diameter_m'], long_m, row['nose_m'], hung(row)[0], FIT)


def mass(row, hub):
    """The mass, kg, of what the unit's joint is fitted with at its least sizes (`drivetrain.fitted`)."""
    return drivetrain.fitted(row['nose_m'], hub, FIT, 1e-3 * float(_MAT['fasteners'][TIE][0]), DENSE)
