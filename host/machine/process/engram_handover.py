"""A live slot handed over from one engram to another: pose, drives' state and phase as they stood.

    told = engram_handover.handed(g, g['played'], slot)     # g['played'] is `slot`; the jumps it made, deg and deg/s
"""


def _part_rates(move_obj, state, cmd):
    """Signed instantaneous slew rates (deg/s) for active non-HELD joints at the phase and the near side of `state`."""
    import numpy as np
    from machine.moves import anatomy as an, phases, sensed as py_sensed
    tb = getattr(move_obj, 'tables', None)
    phase_idx, side = int(state[py_sensed.PHASE]), int(state[py_sensed.SIDE])
    if tb is None or not (0 <= phase_idx < len(tb.names)):
        return None
    x = cmd[phases.JOINT]
    part = phases.PART[side]
    how = tb.how[phase_idx, part]
    goal = an.aimed(how, tb.goal[phase_idx, part] * phases.SIGN[side], x)
    rates = tb.rates[phase_idx, part]
    active = (how == an.RATE) | (how == an.LEAST)
    diff = goal - x
    return np.where(active & (np.abs(diff) > tb.numbers.tol), np.sign(diff) * rates, 0.0)


def _taken_over(g, prev_slot, new_slot, start):
    """`new_slot`'s buffers as `prev_slot`'s stood at pose `start` (deg): its drives' targets, feeds and limits where both
    move the same joints, else held where they are at the clamp."""
    import numpy as np
    new_slot['pose'][:] = start
    new_slot['cmd'][:] = start
    if np.array_equal(prev_slot['joints'], new_slot['joints']):
        new_slot['target'][:] = prev_slot['target']
        new_slot['feed'][:] = prev_slot['feed']
        new_slot['limit'][:] = prev_slot['limit']
    else:
        new_slot['target'][:] = np.radians(start[new_slot['joints']])
        new_slot['feed'][:] = 0.0
        new_slot['limit'][:] = g['clamp'][new_slot['joints']]
    new_slot['gains'] = None if prev_slot.get('gains') is None else prev_slot['gains'].copy()
    new_slot['enter_t0'] = prev_slot.get('enter_t0')
    new_slot['when'] = prev_slot.get('when')
    new_slot['at'] = prev_slot.get('at')
    new_slot['last'] = prev_slot.get('last', g['t'])
    new_slot['state'][:] = new_slot['move'].laid(start, g['t'])


def _phased(new_slot, prev_state, prev_tb, new_tb):
    """(the phase the move was in, the one `new_slot` goes on in, whether it is that very one): by its name, else as far
    along its phases; (None, None, False) where either has none."""
    from machine.moves import sensed as py_sensed
    if prev_state is None or min(len(prev_state), len(new_slot['state'])) <= py_sensed.WAY:
        return None, None, False
    new_slot['state'][py_sensed.WAY] = prev_state[py_sensed.WAY]
    new_slot['state'][py_sensed.COUNT] = prev_state[py_sensed.COUNT]
    if prev_tb is None or new_tb is None:
        return None, None, False
    p_idx = int(prev_state[py_sensed.PHASE])
    if not 0 <= p_idx < len(prev_tb.names):
        return None, None, False
    before = prev_tb.names[p_idx]
    if before in new_tb.names:
        n_idx = new_tb.names.index(before)
    elif p_idx >= prev_tb.done:
        n_idx = new_tb.done
    else:
        n_idx = min(new_tb.done - 1, int(round(p_idx * new_tb.done / max(1, prev_tb.done))))
    new_slot['state'][py_sensed.PHASE] = float(n_idx)
    return before, new_tb.names[n_idx], before in new_tb.names


def _rate_jump(prev_slot, prev_state, start, new_slot, np, rate_jump):
    """How far the parts' rates jump from the move left to the one taken up, deg/s."""
    r0 = _part_rates(prev_slot['move'], prev_state, start)
    r1 = _part_rates(new_slot['move'], new_slot['state'], start)
    if r0 is not None and r1 is not None:
        rate_jump = float(np.max(np.abs(r1 - r0)))
    return rate_jump


def handed(g, prev_slot, new_slot):
    """Perform bumpless C0 handover with phase preservation and genuine discontinuity telemetry."""
    import numpy as np
    from machine.senses import edge
    start = np.asarray(prev_slot['cmd'], float).copy()
    prev_state = None if prev_slot.get('state') is None else np.asarray(prev_slot['state'], float).copy()
    prev_tb = getattr(prev_slot.get('move'), 'tables', None)
    new_tb = getattr(new_slot.get('move'), 'tables', None)
    _taken_over(g, prev_slot, new_slot, start)
    phase_before, phase_after, phase_preserved = _phased(new_slot, prev_state, prev_tb, new_tb)
    g['played'] = new_slot
    cmd_jump = float(np.max(np.abs(new_slot['cmd'] - start)))
    track_err = float(np.max(np.abs(new_slot['cmd'] - np.degrees(g['sense'][edge.Q]))))
    rate_jump = 0.0
    if prev_state is not None and prev_tb is not None and new_tb is not None:
        rate_jump = _rate_jump(prev_slot, prev_state, start, new_slot, np, rate_jump)
    return {
        'pose_jump_deg': cmd_jump, 'tracking_err_deg': track_err, 'rate_jump_deg_s': rate_jump,
        'phase_before': phase_before, 'phase_after': phase_after, 'phase_preserved': phase_preserved,
    }
