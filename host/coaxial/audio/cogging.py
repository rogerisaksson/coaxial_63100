"""A motor's cogging as a sound: as loud at a crawl as at speed, heard from its first turn.

    pa, falls_hz = cogging.cogs(slots, pole_pairs, can_m2, can_m, c)     # Pa peak at 1 m at a crawl, the Hz over which that falls
"""
import math

from coaxial.audio import acoustics

#: NASA's motor (`acoustics.MOTOR_DB`): its cogging's tone, Hz; its cogs a turn, the least common multiple of slots and poles; its can's radius, m.
MEASURED_HZ, MEASURED_COGS, MEASURED_CAN_M = 7560.0, 84, 0.014
#: Under this many amps its board has let it go (sound_law.c's SD_COGS_A).
HELD_A = 0.1


def falls_hz(across_m, c):
    """The Hz over which a can `across_m` m wide sounds the less the higher."""
    return c / (math.pi * across_m)


def cogs(slots, pole_pairs, can_m2, can_m, c):
    """(a motor's cogging at 1 m, Pa peak, at a crawl, the Hz over which that falls).
    known(form: a small body a force shakes, and a large one)"""
    measured = math.sqrt(2.0) * acoustics.pa(acoustics.MOTOR_DB) * acoustics.MOTOR_M * acoustics.MOTOR_ORDERS[-1][1]
    whole = measured * math.hypot(1.0, MEASURED_HZ / falls_hz(2.0 * MEASURED_CAN_M, c))
    return whole * can_m2 / acoustics.MOTOR_CAN_M2 * MEASURED_COGS / math.lcm(int(slots), int(2 * pole_pairs)), falls_hz(can_m, c)
