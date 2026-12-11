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
    turn(view, (0.35 * math.sin(wobble * 0.5),
                0.25 * math.sin(wobble * 0.83 + 1.3), 1.0),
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

#: The quad on the stand: its lean, degrees, round once in LEAN_S; its roll, begun ROLL_AT s
#: into its act and made in ROLL_S.
LEAN_DEG, LEAN_S, ROLL_AT, ROLL_S = 10.0, 5.0, 3.5, 2.0
#: Looked down on this much, degrees, this reach of it framed, m; its cans and boards as warm
#: as a flight has them, C.
LOOK_DEG, REACH_M, CAN_C, BOARD_C = 32.0, 0.62, 55.0, 45.0


_UNSET = object()
_TLS = threading.local()


def turntable(view, width=52, height=18):
    """The board on the stand, at the pose and zoom the view holds - lit as the render demo
    lights it: camera straight down the axis, no horizon - and in turn the robot, standing, and the
    quad, hovering.
    """
    with _LOCK:
        if not _STAGE['ready']:
            return ''
        lit_ref = _STAGE.get('lit')
        crew_ref = _STAGE.get('crew')
    _TLS.refs = (lit_ref, crew_ref)
    try:
        elapsed = time.monotonic() - view['opened']
        acts, half = ((BOARD_S, _draw), (ROBOT_S, _robot), (QUAD_S, _quad)), TORN_S / 2.0
        if lit_ref is None or elapsed < half:
            return _draw(view, width, height)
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
                                     new(view, width, height).split('\n'), k, int(elapsed * 30)))
    finally:
        _TLS.refs = None


def _robot(view, width, height, lit=_UNSET):
    """The robot's standing on the stand, turning as the board turns."""
    from coaxial.graphics import gynoid, likeness
    from machine.body import figure
    refs = getattr(_TLS, 'refs', None)
    use_lit = (refs[0] if refs is not None else _STAGE.get('lit')) if lit is _UNSET else lit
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
    refs = getattr(_TLS, 'refs', None)
    use_lit = (refs[0] if refs is not None else _STAGE.get('lit')) if lit is _UNSET else lit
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


def _draw(view, width, height, crew=_UNSET):
    from coaxial.graphics import wireframe

    refs = getattr(_TLS, 'refs', None)
    use_crew = (refs[1] if refs is not None else _STAGE.get('crew')) if crew is _UNSET else crew
    return wireframe.render(view['pose'], width, height, zoom=view['zoom'],
                            horizon=False, tip=0.0, lift=0.5,
                            least=wireframe.CREW_LEAST, crew=use_crew)


_STAND_ACTS = (_draw, _robot, _quad)


#: The turntable's solids build off the frame loop: the page is up in the
#: import's 0.3 s and the board arrives when the parse and two decimations
#: are done; drawn inline, the first frame waited 2.0 s, the parse twice.
_STAGE: dict = {'ready': False}
_LOCK = threading.RLock()


def _stopped():
    with _LOCK:
        ev = _STAGE.get('stop')
    return ev is not None and ev.is_set()


def _wait_stop(seconds: float) -> bool:
    with _LOCK:
        ev = _STAGE.get('stop')
    if ev is None:
        return False
    return bool(ev.wait(seconds))


def warm(stop=None):
    """The stand's solids built, then robot and quad warmed unless `stop` signals leaving the menu."""
    with _LOCK:
        _STAGE['stop'] = stop
        if (_STAGE['ready'] and _STAGE.get('acts_ready')) or _STAGE.get('warming'):
            return
        _STAGE['warming'] = True
        gen = _STAGE.get('gen', 0)
        board_done = _STAGE['ready']
    crew = lit = None
    try:
        if not board_done:
            if _stopped():
                return
            _draw({'pose': (0.0, 0.0, 0.0, 1.0), 'zoom': SWELL_FROM}, 8, 4, crew=None)
            if _stopped():
                return
            # On the card where one answers: 64 ms a frame at 52x18 on the CPU.
            from coaxial.graphics import card, gpu, shading
            crew = gpu.card_crew(art=shading._face())
            stale_c = None
            with _LOCK:
                if _STAGE.get('gen', 0) != gen:
                    stale_c = crew
                else:
                    old_c = _STAGE.get('crew')
                    _STAGE['crew'] = crew
                    _STAGE['ready'] = True
                    stale_c = old_c if old_c is not crew else None
                crew = None
            if stale_c is not None:
                stale_c.close()
        # Board stays on screen for BOARD_S (14 s); wait 10 s before heavy robot/quad mesh warmup so menu picks stay instant.
        if _wait_stop(10.0):
            return
        from terminal import compiling
        for _ in range(60):
            if not compiling.STATE:
                break
            with _LOCK:
                has_ev = _STAGE.get('stop') is not None
            if has_ev:
                if _wait_stop(0.5):
                    return
            else:
                time.sleep(0.05)
        from coaxial.graphics import card, gpu, head_coax
        if not head_coax.robot_meshes_current():
            return
        found = card.adapter()
        if found is not None:
            if _stopped():
                return
            lit = gpu.LitRaster(found=found)
            if _stopped():
                lit.close()
                lit = None
                return
            _robot({'opened': time.monotonic(), 'spun': 0.0}, 8, 4, lit=lit)
            if _stopped():
                lit.close()
                lit = None
                return
            _quad({'opened': time.monotonic(), 'spun': 0.0}, 8, 4, lit=lit)
        stale_l = None
        with _LOCK:
            if _STAGE.get('gen', 0) != gen:
                stale_l = lit
            else:
                old_l = _STAGE.get('lit')
                _STAGE['lit'] = lit
                _STAGE['acts_ready'] = True
                stale_l = old_l if old_l is not lit else None
            lit = None
        if stale_l is not None:
            stale_l.close()
    except BaseException:
        for item in (crew, lit):
            if item is not None:
                item.close()
        with _LOCK:
            if _STAGE.get('gen', 0) == gen:
                _STAGE['ready'] = True
        raise
    finally:
        with _LOCK:
            _STAGE['warming'] = False


def release_lit():
    """Release the stand's 16x FSAA `LitRaster` when entering a page while keeping the board `crew` instant."""
    with _LOCK:
        _STAGE['acts_ready'] = False
        lit = _STAGE.pop('lit', None)
    if lit is not None:
        lit.close()


def close():
    """Release GPU resources cached on the front page stand."""
    with _LOCK:
        _STAGE['gen'] = _STAGE.get('gen', 0) + 1
        _STAGE['ready'] = False
        _STAGE['acts_ready'] = False
        items = [_STAGE.pop(key, None) for key in ('crew', 'lit')]
    for item in items:
        if item is not None:
            item.close()
