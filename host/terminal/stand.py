"""The front page's stand: the board, the robot's standing, the quad hovering, torn one into the next.

    view = stand.fresh(now)                       # the turntable's state
    stand.idle(view, now, dt)                     # a frame of its own motion
    stand.grab(view, keys, moved, now)            # the hand on it
    art = stand.turntable(view, width, height)    # what it shows now
    threading.Thread(target=stand.warm).start()   # its solids, off the frame loop
"""
import math
import threading
import time

from terminal.ui import glitch

#: Degrees of yaw per second for the idle tumble, with slower sways
#: about the other two axes riding on top - all three turn, none of them
#: fast enough to read as spinning.
TURN_DPS = 30.0
#: The sways about the board's x and y: how far their rates reach beside the turn's 1.0, how fast each goes to and fro,
#: rad/s, and how far into its stroke y's opens, rad.
SWAY_X, SWAY_Y, SWAY_X_RADPS, SWAY_Y_RADPS, SWAY_Y_AT = 0.35, 0.25, 0.5, 0.83, 1.3


#: The turntable's zoom: it opens at SWELL_FROM, fills to SWELL_LO over
#: SWELL_IN seconds, then breathes between SWELL_LO and SWELL_HI while
#: it turns. Grabbed - a drag turns it, the wheel zooms it - it holds
#: still; released, the tumble and the breath resume from where it was
#: left: the pose is state, and the breath re-seats its phase on the
#: zoom it finds.
SWELL_FROM, SWELL_IN = 0.25, 2.5
SWELL_LO, SWELL_HI = 0.75, 1.20
SWELL_PERIOD = 11.0
#: Seconds after the last touch before the idle motion takes over again.
HOLD = 0.6


def seat(zoom):
    """The breath's phase whose zoom is nearest `zoom`, on the rising
    side, so it climbs first from wherever the hand let go."""
    mid = (SWELL_LO + SWELL_HI) / 2.0
    half = (SWELL_HI - SWELL_LO) / 2.0
    return math.asin(max(-1.0, min(1.0, (zoom - mid) / half)))


def _swell(view, now):
    """The fill, eased out: fast at first, settling at SWELL_LO."""
    t = (now - view['opened']) / SWELL_IN
    view['zoom'] = SWELL_FROM + (SWELL_LO - SWELL_FROM) * (
        1.0 - (1.0 - t) ** 3)


def _breathe(view, dt):
    """The breath: the zoom rides a sine between SWELL_LO and SWELL_HI,
    seated where the swell or the hand left it."""
    if view['phase'] is None:
        view['phase'] = seat(view['zoom'])
    view['phase'] += dt * 2.0 * math.pi / SWELL_PERIOD
    mid = (SWELL_LO + SWELL_HI) / 2.0
    half = (SWELL_HI - SWELL_LO) / 2.0
    want = mid + half * math.sin(view['phase'])
    # Toward the envelope rather than onto it: a zoom the wheel left outside
    # the band glides back instead of snapping.
    view['zoom'] += (want - view['zoom']) * min(1.0, 4.0 * dt)


def fresh(now):
    """The turntable's state, opened `now`: its pose and zoom persist across a grab, so the
    idle motion carries on from wherever the hand left it."""
    return {'pose': (0.0, 0.0, 0.0, 1.0), 'zoom': SWELL_FROM, 'phase': None, 'opened': now,
            'touched': -1e9, 'spun': 0.0, 'carry': (0.0, 0.0)}


def idle(view, now, dt):
    """One frame of the turntable on its own: tumble, and breathe."""
    from terminal.views.show_render import turn

    if now - view['touched'] < HOLD:
        return
    if view['phase'] is None and now - view['opened'] < SWELL_IN:
        _swell(view, now)
    else:
        _breathe(view, dt)
    wobble = view['spun'] = view['spun'] + dt
    turn(view, (SWAY_X * math.sin(wobble * SWAY_X_RADPS),
                SWAY_Y * math.sin(wobble * SWAY_Y_RADPS + SWAY_Y_AT), 1.0),
         TURN_DPS * dt)


def grab(view, keys, moved, now):
    """The hand on the turntable: wheel zoom, and a left-drag turn
    (show_render's `carry`) that pauses the idle motion while it lasts."""
    from terminal.views.show_render import carry

    if moved:
        view['zoom'] = max(0.25, min(4.0, view['zoom'] * (1.0 + moved)))
        view['touched'], view['phase'] = now, None
    dx, dy = keys.dragged()
    if dx or dy:
        view['touched'], view['phase'] = now, None
    carry(view, dx, dy)


#: The stand shows the board BOARD_S, then the robot's standing ROBOT_S (`figure.stand`), then the
#: quad QUAD_S, in a hover and once over its nose, each torn into
#: the next over TORN_S (`terminal.ui.glitch`) - where a card lights them: on the CPU a frame
#: of the robot took 280 ms, on the card 6.
BOARD_S, ROBOT_S, QUAD_S, TORN_S = 14.0, 9.0, 9.0, 0.5
#: How often the snow and the slides of a tear are thrown anew, Hz.
TORN_HZ = 30

#: The quad on the stand: its lean, degrees, round once in LEAN_S; its roll, begun ROLL_AT s
#: into its act and made in ROLL_S.
LEAN_DEG, LEAN_S, ROLL_AT, ROLL_S = 10.0, 5.0, 3.5, 2.0
#: Looked down on this much, degrees, this reach of it framed, m; its cans and boards as warm
#: as a flight has them, C.
LOOK_DEG, REACH_M, CAN_C, BOARD_C = 32.0, 0.62, 55.0, 45.0


_UNSET = object()
TLS = threading.local()


def turntable(view, width=52, height=18):
    """The board on the stand, at the pose and zoom the view holds - lit as the render demo
    lights it: camera straight down the axis, no horizon - and in turn the robot, standing, and the
    quad, hovering.
    """
    with LOCK:
        if not STAGE['ready']:
            return ''
        lit_ref = STAGE.get('lit')
        crew_ref = STAGE.get('crew')
    TLS.refs = (lit_ref, crew_ref)
    try:
        elapsed = time.monotonic() - view['opened']
        acts, half = ((BOARD_S, draw), (ROBOT_S, robot), (QUAD_S, _quad)), TORN_S / 2.0
        if lit_ref is None or elapsed < half:
            return draw(view, width, height)
        into, act = elapsed % sum(seconds for seconds, _draws in acts), 0
        while into >= acts[act][0]:
            into, act = into - acts[act][0], act + 1
        seconds, draws = acts[act]
        if half <= into < seconds - half:
            return draws(view, width, height)
        # torn in from the act before, or out to the one after
        old, new, k = ((acts[act - 1][1], draws, 0.5 + into / TORN_S) if into < half else
                       (draws, acts[(act + 1) % len(acts)][1], (into - seconds + half) / TORN_S))
        return '\n'.join(glitch.torn(old(view, width, height).split('\n'),
                                     new(view, width, height).split('\n'), k, int(elapsed * TORN_HZ)))
    finally:
        TLS.refs = None


def robot(view, width, height, lit=_UNSET):
    """The robot's standing on the stand, turning as the board turns."""
    from coaxial.graphics import gynoid, likeness
    from machine.body import figure
    refs = getattr(TLS, 'refs', None)
    use_lit = (refs[0] if refs is not None else STAGE.get('lit')) if lit is _UNSET else lit
    return '\n'.join(gynoid.render(figure.stand(), width, height,
                                    yaw=(view['spun'] * TURN_DPS) % 360.0, lit=use_lit,
                                    like=likeness.FOUND, own_head=True, built=True,
                                    root=((0.0, figure.standing(), 0.0), figure.IDENT)))


def _quad(view, width, height, lit=_UNSET):
    """The quad on the stand, alone: in a hover, leant round as an orbit leans it, and once over
    its nose; seen turning as the board turns."""
    from coaxial.graphics import quadcopter
    from machine.aircraft import aerobatics, quad
    from machine.body.figure import mul, rx, rz
    refs = getattr(TLS, 'refs', None)
    use_lit = (refs[0] if refs is not None else STAGE.get('lit')) if lit is _UNSET else lit
    t = time.monotonic() - view['opened']
    into = t % (BOARD_S + ROBOT_S + QUAD_S) - BOARD_S - ROBOT_S
    lean, round_ = math.radians(LEAN_DEG), math.tau * t / LEAN_S
    roll = math.tau * aerobatics.ease((into - ROLL_AT) / ROLL_S)
    turn = mul(mul(rz(lean * math.cos(round_)), rx(lean * math.sin(round_))), rz(roll))
    hover = quad.speed_for(quad.MASS_KG * quad.GRAVITY / 4.0)
    return '\n'.join(quadcopter.render(
        {'turn': turn, 'at': (0.0, 0.0, 0.0)}, [(hover * t, hover, CAN_C, BOARD_C)] * 4, width,
        height, yaw=(view['spun'] * TURN_DPS) % 360.0, pitch=LOOK_DEG, reach=REACH_M,
        lit=use_lit, world=False))


def draw(view, width, height, crew=_UNSET):
    from coaxial.graphics import wireframe

    refs = getattr(TLS, 'refs', None)
    use_crew = (refs[1] if refs is not None else STAGE.get('crew')) if crew is _UNSET else crew
    return wireframe.render(view['pose'], width, height, zoom=view['zoom'],
                            horizon=False, tip=0.0, lift=0.5,
                            least=wireframe.CREW_LEAST, crew=use_crew)


_STAND_ACTS = (draw, robot, _quad)


#: The turntable's solids build off the frame loop: the page is up in the
#: import's 0.3 s and the board arrives when the parse and two decimations
#: are done; drawn inline, the first frame waited 2.0 s, the parse twice.
STAGE: dict = {'ready': False}
LOCK = threading.RLock()


#: How long the board is left alone on the stand before the robot and the quad are warmed, s: short of BOARD_S, so a page
#: picked from the menu opens at once.
ALONE_S = 10.0
#: The compiles under way are waited for, so many looks COMPILES_POLL_S s apart, SMOKE_POLL_S where none can stop the stand.
COMPILES_LOOKS, COMPILES_POLL_S, SMOKE_POLL_S = 60, 0.5, 0.05


def _stopped():
    with LOCK:
        ev = STAGE.get('stop')
    return ev is not None and ev.is_set()


def _wait_stop(seconds: float) -> bool:
    with LOCK:
        ev = STAGE.get('stop')
    if ev is None:
        return False
    return bool(ev.wait(seconds))


def _claimed(stop):
    """The stand taken to be warmed, `stop` the event that ends the warming: (its generation, whether its board is up);
    None where all of it is warm or another thread is at it."""
    with LOCK:
        STAGE['stop'] = stop
        if (STAGE['ready'] and STAGE.get('acts_ready')) or STAGE.get('warming'):
            return None
        STAGE['warming'] = True
        return STAGE.get('gen', 0), STAGE['ready']


def _put_up(key, made, gen, flag):
    """`made` on the stage as `key`, its `flag` up, and the one before it closed; `made` itself closed where the stand
    was closed since `gen`."""
    with LOCK:
        if STAGE.get('gen', 0) != gen:
            stale = made
        else:
            was = STAGE.get(key)
            STAGE[key] = made
            STAGE[flag] = True
            stale = was if was is not made else None
    if stale is not None:
        stale.close()


def _board_warmed(gen):
    """The board drawn once, small, and up with its crew: whether nothing stopped the warming on the way."""
    if _stopped():
        return False
    draw({'pose': (0.0, 0.0, 0.0, 1.0), 'zoom': SWELL_FROM}, 8, 4, crew=None)
    if _stopped():
        return False
    # On the card where one answers: 64 ms a frame at 52x18 on the CPU.
    from coaxial.graphics import gpu, shading
    _put_up('crew', gpu.card_crew(art=shading._face()), gen, 'ready')
    return True


def _compiles_over():
    """The compiles under way waited for, COMPILES_LOOKS looks at the most: whether nothing stopped the warming."""
    from terminal import compiling
    for _ in range(COMPILES_LOOKS):
        if not compiling.STATE:
            break
        with LOCK:
            has_ev = STAGE.get('stop') is not None
        if has_ev:
            if _wait_stop(COMPILES_POLL_S):
                return False
        else:
            time.sleep(SMOKE_POLL_S)
    return True


def _acts_on(lit):
    """The robot and the quad drawn once, small, on `lit`: whether nothing stopped the warming, `lit` closed where
    something did."""
    try:
        for act in (robot, _quad):
            if _stopped():
                lit.close()
                return False
            act({'opened': time.monotonic(), 'spun': 0.0}, 8, 4, lit=lit)
    except BaseException:
        lit.close()
        raise
    return True


def _acts_warmed(gen):
    """The robot and the quad drawn once and up on the card, where one answers and the robot's meshes are made."""
    from coaxial.graphics import card, gpu, head_coax
    if not head_coax.robot_meshes_current():
        return
    found, lit = card.adapter(), None
    if found is not None:
        if _stopped():
            return
        lit = gpu.LitRaster(found=found)
        if not _acts_on(lit):
            return
    _put_up('lit', lit, gen, 'acts_ready')


def warm(stop=None):
    """The stand's solids built, then robot and quad warmed unless `stop` signals leaving the menu."""
    claim = _claimed(stop)
    if claim is None:
        return
    gen, board_up = claim
    try:
        if (board_up or _board_warmed(gen)) and not _wait_stop(ALONE_S) and _compiles_over():
            _acts_warmed(gen)
    except BaseException:
        with LOCK:
            if STAGE.get('gen', 0) == gen:
                STAGE['ready'] = True
        raise
    finally:
        with LOCK:
            STAGE['warming'] = False


def release_lit():
    """Release the stand's 16x FSAA `LitRaster` when entering a page while keeping the board `crew` instant."""
    with LOCK:
        STAGE['acts_ready'] = False
        lit = STAGE.pop('lit', None)
    if lit is not None:
        lit.close()


def close():
    """Release GPU resources cached on the front page stand."""
    with LOCK:
        STAGE['gen'] = STAGE.get('gen', 0) + 1
        STAGE['ready'] = False
        STAGE['acts_ready'] = False
        items = [STAGE.pop(key, None) for key in ('crew', 'lit')]
    for item in items:
        if item is not None:
            item.close()
