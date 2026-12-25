"""The robot's rise off a thing, when it has ended: its rest begun and its legs' melt let go.

    risen.rise_until(g)             # an active rise stunt's end, s on the robot's clock; 0.0 with none
    risen.in_stunt_transient(g)     # whether a stunt's row, a joint program or a rise not ended holds the robot

Read by the robot's gaits (`gaits.queue_post_rise`: a key told in a rise laid at its end), its governor and its
cocoon (`cocoon.clear_of_rise`: the thing risen from the robot's own till then).
"""
from machine.law import latent, se2
from machine.process import sprung

STUNT_TRANSIENT = ('approach', 'lower', 'seated_', 'sit_edge', 'recline', 'bed_rest_',
                   'scoot', 'sit_up', 'swing_out', 'plant', 'lean', 'thrust',
                   'kneel', 'tip', 'wake', 'get_up', 'push_arms', 'half_kneel', 'cushion', 'descent',
                   'crouch_load', 'propulsion', 'flight_tuck', 'seat_land', 'step_off', 'drop', 'absorb')
_STUNT_EXACT = frozenset(p for p in STUNT_TRANSIENT if not p.endswith('_'))
_STUNT_PREFIX = tuple(p if p.endswith('_') else p + '_' for p in STUNT_TRANSIENT)


def rise_until(g):
    """An active rise stunt's end, 0.0 with none: the rest next after a row of the rise's own (a spin after it ends
    on a rest 60 s on) and, its legs' melt kept (`melt.step`), that rest's blend and the melt's let-go over it more
    - told to walk as its bed's rise's rest began, 0.8 of its melt kept, the robot fell 9 of 9."""
    ae, rises, cur, kept = g.get('active_entry'), se2.RISE_OF, sprung.doing(g), g.get('melt', 0.0)
    if ae not in rises.values() or (cur == 'rest' and kept <= 0.0):
        return 0.0
    if cur == 'rest':
        blend = float(g['st'][latent.BLEND])
        return max(g['t'], float(g['st'][latent.T0]) + blend) + kept * blend
    if not (cur == 'stand' or cur in rises or cur in _STUNT_EXACT or cur.startswith(_STUNT_PREFIX)):
        return 0.0
    w = min((w for w, n in g.get('labels', ()) if n == 'rest' and w > g['t']), default=0.0)
    lerp = g['tab'][abs(g['tab'][:, latent.AT] - w) < 1e-4, latent.LERP] if kept > 0.0 else ()
    return w + sum(float(v) for v in lerp[:1]) * (1.0 + kept)


def in_stunt_transient(g):
    """Whether the robot is in a transient stunt phase or joint program (neither standing nor settled at
    rest)."""
    if g.get('played') is not None or rise_until(g) > g['t']:
        return True
    cur = sprung.doing(g)
    return cur in _STUNT_EXACT or cur.startswith(_STUNT_PREFIX)
