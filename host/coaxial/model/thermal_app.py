"""What a board is mounted in, over the still air's network: thermal_app.c's, mirrored.

thermal_app.c's tables in its order, by its rule. Ballpark, every figure - thermal_app.c has each one's
reason - until a test cycle runs in the application.
"""
import copy
import math

from coaxial.model.thermal import EDGE_MOUNT_FIRST, PATCHES

#: thermal_app_t, in order: still air, a rotor's wash, a sealed housing, a fan's sink, a cold plate, PAO, transformer oil, a joint's holder; the board's own heatsink on it in a wash, in still air.
APPLICATIONS = ('still', 'airstream', 'enclosure', 'fan_sink', 'cold_plate', 'immersion_pao',
                'immersion_oil', 'joint', 'air_sink', 'still_sink')
STILL = APPLICATIONS[0]
#: A mounting and itself with the board's own heatsink on its power stage.
SINKED = {'still': 'still_sink', 'airstream': 'air_sink'}

#: Per application: the laminate's air path over the still air's and its forced gain per
#: sqrt(krpm); a leg's switches into their patch, K/W, 0 the still air's, its shunts' over the still air's, the hot swap's
#: into its own and that on into the W leg's, up the plate's blocks, 0 the still air's; each leg's patch
#: and the other rim patches onto the body, K/W, 0 open; the body's (the stator's) air path
#: over the still air's, the J/K it gains and its forced gain; the bell's air path.
LAMINATE_AIR = (1.0, 1.0, 3.0, 1.0, 1.0, 0.06, 0.08, 1.0, 1.0, 1.0)
LAMINATE_FORCED = (0.3, 1.9, 0.0, 0.3, 0.3, 0.2, 0.2, 0.3, 1.9, 0.3)
LEG_INTO = (0.0, 0.0, 4.0, 3.0, 2.0, 0.0, 0.0, 2.8, 5.1, 5.1)
SHUNTS_OF = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.475, 0.475, 0.475)
HOTSWAP_INTO = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.8, 5.8, 5.8)
RIGHT_INTO = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.3, 5.3, 5.3)
LEG_MOUNT = (0.0, 0.0, 2.0, 1.5, 1.0, 0.0, 0.0, 2.0, 0.0, 0.0)
RIM_MOUNT = (0.0, 0.0, 20.0, 20.0, 20.0, 0.0, 0.0, 20.0, 0.0, 0.0)
BODY_AIR = (1.0, 1.0, 0.6, 0.25, 0.03, 0.1, 0.12, 0.8, 1.0, 1.0)
BODY_CAPACITY = (0.0, 0.0, 270.0, 180.0, 100.0, 0.0, 0.0, 250.0, 0.0, 0.0)
BODY_FORCED = (0.5, 1.5, 0.0, 0.0, 0.0, 0.2, 0.2, 0.5, 1.5, 0.5)
BELL_AIR = (1.0, 1.0, 1.0, 1.0, 1.0, 0.1, 0.12, 1.0, 1.0, 1.0)
#: A rotor's wash over its speed, m/s per krpm, where the wash is the air; 0 where it is not.
WASH_M_S_PER_KRPM = (0.0, 4.32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4.32, 0.0)
#: The power stage's finned plate (`board_sink.py`), a joint's in still air and a craft's at a hover's wash; the hot swap's edge into its patch, and that patch's from the W leg's.
LEG_PATCH_AIR = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.40, 0.31, 0.40)
LEG_PATCH_CAP = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 22.0, 22.0, 22.0)
LEG_BRIDGE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 8.6, 8.6, 8.6)
EDGE_SHUNT_FIRST, EDGE_HOTSWAP, EDGE_LEG_BRIDGE_FIRST, EDGE_W_TO_RIGHT = 3, 9, 10, 13

#: The host's word on the airspeed holds this long, wall s (THERMAL_AIRSPEED_HOLD_MS), and
#: goes to this at the most, m/s (THERMAL_AIRSPEED_MAX_MM_S).
AIRSPEED_HOLD_S, AIRSPEED_MAX_M_S = 1.0, 100.0


def air_rpm(app, speed_rpm, airspeed_m_s):
    """The rotor speed whose wash alone is the air over the board - `thermal_air_rpm`."""
    wash = WASH_M_S_PER_KRPM[APPLICATIONS.index(app)]
    if wash <= 0.0 or airspeed_m_s <= 0.0:
        return speed_rpm
    return math.hypot(speed_rpm, 1000.0 * airspeed_m_s / wash)


def sinked(app):
    """Whether the board's own heatsink is on it in `app`."""
    return LEG_PATCH_CAP[APPLICATIONS.index(app)] > 0.0


def unsinked(app: str) -> str:
    """What `app` is without the board's own heatsink; itself where it has no such twin."""
    return next((off for off, on in SINKED.items() if on == app), app)


def sink_turned(app: str | None) -> str | None:
    """`app` with the board's own heatsink put on or taken off; None where it has no such twin."""
    bare = app and unsinked(app)
    return SINKED.get(app or '') or (bare if bare != app else None)


def _leg_patches_cooled(out, k):
    """The legs' patches with application `k`'s air over them and what it adds to their capacity, by their areas."""
    leg_share = sum(out['area_share'][p] for p in PATCHES[:3])
    for p in PATCHES[:3]:
        out['to_ambient'][p] *= LEG_PATCH_AIR[k]
        if LEG_PATCH_CAP[k] > 0.0 and leg_share > 0.0:
            out['capacity'][p] += LEG_PATCH_CAP[k] * (out['area_share'][p] / leg_share)


def applied(cfg, app):
    """`cfg`, the still air's network, as `app` has it: a copy - `thermal_application`."""
    k = APPLICATIONS.index(app)
    out = copy.deepcopy(cfg)
    if k == 0:
        return out
    for name, share in out['area_share'].items():
        if share > 0.0:
            out['to_ambient'][name] *= LAMINATE_AIR[k]
            out['forced'][name] = LAMINATE_FORCED[k]
    out['board_to_ambient'] *= LAMINATE_AIR[k]
    for leg in range(3):
        if LEG_INTO[k] > 0.0:
            out['edges'][leg] = LEG_INTO[k]
        out['edges'][EDGE_SHUNT_FIRST + leg] *= SHUNTS_OF[k]
        out['edges'][EDGE_MOUNT_FIRST + leg] = LEG_MOUNT[k]
        out['edges'][EDGE_MOUNT_FIRST + 3 + leg] = RIM_MOUNT[k]
    if HOTSWAP_INTO[k] > 0.0:
        out['edges'][EDGE_HOTSWAP], out['edges'][EDGE_W_TO_RIGHT] = HOTSWAP_INTO[k], RIGHT_INTO[k]
    if LEG_PATCH_AIR[k] != 1.0 or LEG_PATCH_CAP[k] > 0.0:
        _leg_patches_cooled(out, k)
    if LEG_BRIDGE[k] > 0.0:
        out['edges'][EDGE_LEG_BRIDGE_FIRST] = LEG_BRIDGE[k]
        out['edges'][EDGE_LEG_BRIDGE_FIRST + 1] = LEG_BRIDGE[k]
    out['to_ambient']['stator'] *= BODY_AIR[k]
    out['capacity']['stator'] += BODY_CAPACITY[k]
    out['forced']['stator'] = BODY_FORCED[k]
    out['to_ambient']['rotor'] *= BELL_AIR[k]
    return out
