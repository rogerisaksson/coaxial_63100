"""Shared 3D Braille craft rendering and swept-rotor ring helpers across all four aircraft."""
import functools
import math

from coaxial.graphics import (avionics, avionics_retro, engine, foc_panel, gpu_motion,
                              inset as gfx_inset, onboard, rc_tx, reticle, retro_meters, scenery, shapes)
from coaxial.graphics.fsaa import raster_mesh
from coaxial.graphics.lit import braille, project
from coaxial.graphics.lit_cells import brought_up, exposed
from machine.aircraft import gimbal, grounds
from tools.cores import raster_retro as c_retro

#: Every craft's eye, its distance in reaches framed.
SIGHT = 3.75

#: Speed below which a propeller shows its blades (rad/s), swept rim dot spacing, and rim ink.
BLADES_RAD_S, RIM_EVERY = 20.0, 2
RIM_INK = (120, 132, 150)
_WORKER_CUT = [None]
#: The dots round a swept disc's rim.
RING_N = 96
#: How much of what lies behind it a craft's hull covers where it is seen through.
SHEER = 0.30
#: The pack's voltage, V, where none is told.
PACK_V = 58.0
#: The film's holes beside the gimbal's picture: how fast they run, Hz, hovering and for each m/s more.
FILM_HZ, FILM_OF_MS = 1.8, 0.55
#: The thermal camera's grade, raster_retro.c's flir_grade's: the heat over the room's at which it is at its hottest, C; a
#: colour's warmth by its red over its blue and over its green; a pixel's heat: every one's, its light's share and what
#: that gains at the hottest, its warmth's and what that gains.
FLIR_SPAN_C, WARM_RB, WARM_RG = 65.0, 0.95, 0.35
HEAT, HEAT_LIGHT, HEAT_LIGHT_HOT, HEAT_WARM, HEAT_WARM_HOT = 0.14, 0.36, 0.16, 0.65, 0.55
#: ... what it dims the scenery by and lifts it to, a channel each.
FLIR_DIM, FLIR_LIFT = (0.20, 0.20, 0.38), (10.0, 12.0, 44.0)
#: ... and its palette's four stretches of that heat: where the second to the fourth start and how long each is, and a
#: channel's bytes at the coldest and what each stretch takes it up or down by.
FLIR_AT1, FLIR_AT2, FLIR_AT3, FLIR_LONG, FLIR_LONG2, FLIR_LONG3 = 0.28, 0.56, 0.82, 0.28, 0.26, 0.18
RED_COLD, RED0, RED1, RED2, RED3 = 12.0, 48.0, 136.0, 54.0, 5.0
GREEN_COLD, GREEN0, GREEN1, GREEN2, GREEN3 = 14.0, 10.0, 18.0, 128.0, 80.0
BLUE_COLD, BLUE0, BLUE1, BLUE2, BLUE3 = 52.0, 78.0, 38.0, 68.0, 206.0


#: The fields a craft's inset holds at the least.
TOLD = 11
#: What it holds past those where it ends before them, group by group: whether its VU, its
#: bus strip and its thermal grade are on, the pack's voltage and the drives' peak; the boards' peak (None: the drives');
#: the worst share of the safe area; whether its transmitter is on; that one's sticks; the drives' watts, rated and top.
UNTOLD = ((False, False, False, PACK_V, avionics_retro.ROOM_C), (None,), (0.0,), (False,), (None,), (None, 0.0, 0.0))


#: How far off a distance two eyes tell may be, a share of it, for it to be told: a tenth, some 80 m out.
UNSURE = 0.1


def _fields(raw):
    """The inset's fields `raw`, each group it ends before as UNTOLD has it, its drives a dict each."""
    out, at = list(raw[:TOLD]), TOLD
    for group in UNTOLD:
        out += raw[at:at + len(group)] if len(raw) >= at + len(group) else group
        at += len(group)
    out[5] = [{'angle': a, 'w': w, 'amps': am} for a, w, am in raw[5] or ()]
    out[16] = out[15] if out[16] is None else out[16]
    return out


def _cut_to(cut):
    """Every instrument's history forgotten where the scene's `cut` is another."""
    if _WORKER_CUT[0] != cut:
        _WORKER_CUT[0] = cut
        onboard.reset_blur()
        foc_panel.reset_wave()
        avionics.reset_radar_trail()
        retro_meters.reset_meters()
        rc_tx.reset_tx()


def _gimbal(pose, aim, gate, line_, field, clock, *, over, width, height, seat):
    """The nose camera's picture, docked, from how it sits in the frame, its `seat` (`gimbal.Seat`): two eyes tell of themselves how far off the gate is, or the ground amid their sight."""
    eye, vel = gimbal.lens(pose['at'], pose['turn'], seat.mount), pose.get('vel')
    place = gimbal.middle(eye, aim) if gate is None else field.GATES[gate % len(field.GATES)][:3]
    told = None if place is None else gimbal.ranged(eye, aim, place, seat)
    dist = None if place is None or gate is None or seat.paired else math.dist(eye, place)
    spd = math.hypot(float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else 0.0
    rf_s = onboard.rf_level(pose, over=over)
    title, note = avionics_retro.gimbal_chrome(gate, dist, clock, onboard.FIELD_DEG, rf_stress=rf_s, told=told if told and told[1] < UNSURE * told[0] else None)
    return gfx_inset.docked(
        onboard.picture(eye, aim, gate, line_, field, vel=vel, clock=clock, rf_stress=rf_s),
        width, height, title, note, sprockets=True, phase=float(clock) * (FILM_HZ + FILM_OF_MS * spd))


def _meters(out, pose, watts, rated_w, top_w, *, width, height, clock):
    """Every drive's stage together, as the pack gives it, against their top on I_WEP, into `out`; over it the speeds over
    the ground and up (y up)."""
    if watts is None or top_w <= 0.0:
        return
    vu = retro_meters.vu_meter(
        max(0.0, watts) / top_w, width, height, clock=clock, title='VU PWR',
        told=lambda peak: retro_meters.watts_said(watts, rated_w, peak * top_w), channel='craft',
        redline=rated_w / top_w, taken=out)
    out.update(vu)
    vel, acc = (pose.get(k) for k in ('vel', 'acc'))
    kmh, trend = retro_meters.over_ground((0.0, 0.0) if vel is None else (float(vel[0]), float(vel[2])),
                                          (0.0, 0.0) if acc is None else (float(acc[0]), float(acc[2])))
    gs = retro_meters.ground_speed(kmh, trend, width, height, above=min((r for r, _c in vu), default=None),
                                   taken=out)
    out.update(gs)
    if gs:
        out.update(retro_meters.vertical_speed(0.0 if vel is None else float(vel[1]), width, height,
                                               above=min(r for r, _c in gs), taken=out))


def resolve_inset(spec, pose, yaw, pitch, width, height, gate, *, line_, field, clock, seat=gimbal.SHARED):
    """Expand compact `_craft_inset` worker descriptor off the UI thread, or pass regular dicts through; the craft's camera seated as `seat`."""
    if not isinstance(spec, dict) or '_craft_inset' not in spec:
        return spec, False, avionics_retro.ROOM_C
    (aim, c_on, f_on, r_on, h_on, rotors, labels, i_max, i_wep, rec_cells, cut, vu_on, hex_on, flir_on, volts, peak_c,
     board_c, worst_soa, tx_on, tx_sticks, watts, rated_w, top_w) = _fields(spec['_craft_inset'])
    _cut_to(cut)
    fld, out = field or grounds, {}
    over = max((abs(r['amps']) for r in rotors), default=0.0) > i_max
    if c_on:
        out.update(_gimbal(pose, aim, gate, line_, fld, clock, over=over, width=width, height=height, seat=seat))
    if f_on:
        out.update(foc_panel.docked(rotors, labels, width, height, i_max=i_max, clock=clock, taken=out, i_wep=i_wep))
    if r_on:
        out.update(avionics.gate_radar(pose['at'], yaw, width, height, gate, fld, clock, taken=out))
    if vu_on:
        _meters(out, pose, watts, rated_w, top_w, width=width, height=height, clock=clock)
    if tx_on:
        out.update(rc_tx.docked(tx_sticks, width, height, clock=clock, taken=out))
    if h_on:
        out.update(avionics_retro.pitch_ladder(pose, shapes.view(yaw, pitch), width, height, gate=gate, taken=out))
    if hex_on:
        out.update(retro_meters.hex_bus_strip(pose, rotors, volts, float(board_c), width, height, clock, over=over, taken=out,
                                              worst_soa=float(worst_soa)))
    if flir_on:
        out.update(retro_meters.flir_badge(peak_c, width, height, taken=out))
    out.update(rec_cells or {})
    return out, bool(flir_on), float(peak_c)


def _spaced(sx, sy, sw, w_px, h):
    """(px, py): the dots a RIM_EVERY apart along the closed ring of screen points (`sx`, `sy`, `sw` their nearness), on
    the frame; None where too little of it is seen."""
    from coaxial.model.blocks import numpy as np
    x1, y1 = np.roll(sx, -1), np.roll(sy, -1)
    seg = (sw > 0.0) & (np.roll(sw, -1) > 0.0)
    ds = np.where(seg, np.hypot(x1 - sx, y1 - sy), 0.0)
    total = float(ds.sum())
    if not math.isfinite(total) or total < 1.0:
        return None
    max_dots, raw_n = max(1, w_px * h), total / RIM_EVERY
    n = max_dots if (not math.isfinite(raw_n) or raw_n >= max_dots) else max(1, int(round(raw_n)))
    knots, ask = np.r_[0.0, np.cumsum(ds)], np.arange(n) * (total / n)
    k = np.clip(np.searchsorted(knots, ask, side='right') - 1, 0, len(sx) - 1)
    valid = seg[k] & (ds[k] > 1e-9)
    k, ask = k[valid], ask[valid]
    t = (ask - knots[k]) / ds[k]
    fx = sx[k] + (x1[k] - sx[k]) * t
    fy = sy[k] + (y1[k] - sy[k]) * t
    fin = np.isfinite(fx) & np.isfinite(fy) & (fx >= -0.5) & (fx < w_px) & (fy >= -0.5) & (fy < h)
    return np.rint(fx[fin]).astype(np.int32), np.rint(fy[fin]).astype(np.int32)


def _dotted_py(px, py, rim):
    """`raster_braille`'s rim_dots without C: each dot (`px`, `py`) onto `rim` where none stands beside it."""
    h, w_px = rim.shape
    ok = (px >= 0) & (px < w_px) & (py >= 0) & (py < h)
    for y, x in zip(py[ok].tolist(), px[ok].tolist()):
        if not (rim[y, x] or (y > 0 and rim[y - 1, x]) or (y + 1 < h and rim[y + 1, x])
                or (x > 0 and rim[y, x - 1]) or (x + 1 < w_px and rim[y, x + 1])):
            rim[y, x] = True


def swept_rings(pose, rings_and_rotors, m, cam, centre):
    """[(dots, ink)]: each fast rotor's swept ring `(ring, spot)` dotted evenly along screen arc."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import raster_braille as c_braille
    turn, at = np.asarray(pose['turn'], float), np.asarray(pose['at'], float)
    rim = np.zeros((cam['height'], cam['width']), bool)
    fast = [(ring, spot) for (ring, spot), (_angle, w, *_heat) in rings_and_rotors if abs(w) >= BLADES_RAD_S]
    if fast and len({len(rg) for rg, _sp in fast}) == 1 and c_braille.swept_rings(
            np.asarray([rg for rg, _sp in fast], float), np.asarray([sp for _rg, sp in fast], float),
            turn, at, m, cam, centre, rim_every=RIM_EVERY, rim=rim):
        return [(rim, RIM_INK)]
    for ring, spot in fast:
        hub = at + turn @ np.asarray(spot, float)
        dots = _spaced(*project(ring @ turn.T + hub, m, cam, centre), cam['width'], cam['height'])
        if dots is not None and not c_braille.rim_dots(*dots, rim):
            _dotted_py(*dots, rim)
    return [(rim, RIM_INK)]


def _graded(depth, rgb, peak_c):
    """What is drawn (`depth` over 0) in the thermal camera's palette, the craft's hottest `peak_c` C: the retro core's
    grade, laid here where that is not loaded."""
    if c_retro.flir_grade(depth, rgb, peak_c, avionics_retro.ROOM_C):
        return
    from coaxial.model.blocks import numpy as np
    cov = depth > 0.0
    r0, g0, b0 = (rgb[..., k].astype(float) / 255.0 for k in range(3))
    lum = 0.299 * r0 + 0.587 * g0 + 0.114 * b0
    hot = min(1.0, max(0.0, (peak_c - avionics_retro.ROOM_C) / FLIR_SPAN_C))
    warm = np.maximum(0.0, (r0 - b0) * WARM_RB + (r0 - g0) * WARM_RG)
    h_v = np.clip(HEAT + HEAT_LIGHT * lum + warm * (HEAT_WARM + HEAT_WARM_HOT * hot) + HEAT_LIGHT_HOT * hot * lum, 0.0, 1.0)
    t0 = np.clip(h_v / FLIR_LONG, 0.0, 1.0)
    t1 = np.clip((h_v - FLIR_AT1) / FLIR_LONG, 0.0, 1.0)
    t2 = np.clip((h_v - FLIR_AT2) / FLIR_LONG2, 0.0, 1.0)
    t3 = np.clip((h_v - FLIR_AT3) / FLIR_LONG3, 0.0, 1.0)
    for k, toned in enumerate((RED_COLD + RED0 * t0 + RED1 * t1 + RED2 * t2 + RED3 * t3,
                               GREEN_COLD + GREEN0 * t0 + GREEN1 * t1 + GREEN2 * t2 + GREEN3 * t3,
                               BLUE_COLD + BLUE0 * t0 - BLUE1 * t1 - BLUE2 * t2 + BLUE3 * t3)):
        rgb[cov, k] = np.clip(toned + 0.5, 0, 255).astype(np.uint8)[cov]


def _scenery(m, fine, centre, gate, line_, field, flir_on):
    """The props of what stands about the craft, dimmed to the thermal camera's blue under its grade, else in inks
    `exposed` and quantised to sixteen a channel."""
    from coaxial.model.blocks import numpy as np
    stood = scenery.props(m, fine, centre, gate, line_, *(() if field is None else (field,)))
    if flir_on:
        return [(d, np.clip(c * FLIR_DIM + FLIR_LIFT, 0.0, 255.0)) for d, c in stood]
    return [(d, exposed(c, 4)) for d, c in stood]


def _warmest(peak_c, rotors):
    """The heat a craft's thermal picture is graded to, C: what its inset tells, its rotors' own where that is no more than
    the room's."""
    if peak_c > avionics_retro.ROOM_C or not rotors:
        return peak_c
    return max((float(v) for r in rotors for v in r[2:5] if v is not None), default=avionics_retro.ROOM_C)


def _meshed(posed_fn, see, clear, raster, clocked):
    """(depth, colour) of a craft as the layer `see` shows it: `posed_fn` its mesh a layer, `raster` that drawn, blurred by the clock it is told. 'sheer': its airframe and its pack,
    and the craft whole laid over them by SHEER; and over whatever is whole the layer of it that is `clear`."""
    from tools.cores import raster_under
    posed = posed_fn('shell' if see == 'sheer' else see)
    blurred = posed[5] if len(posed) > 5 else None

    def drawn(mesh, clock=None):
        """(depth, colour) of a posed mesh."""
        return raster(mesh, clock, blurred)
    got = raster_under.seen(SHEER, drawn(posed_fn('pack')), [drawn(posed)]) if see == 'sheer' else drawn(posed, clocked)
    if clear is None or see not in ('shell', 'sheer'):
        return got
    return raster_under.seen(clear[1], got, [drawn(posed_fn(clear[0]))])


def render_craft(pose, rotors, width, height, yaw, pitch, reach, *, sight, base_reach, centre,
                 colour, lit, world, gate, thrusts, line_, inset, see, lens,
                 posed_fn, discs_fn, arrows_fn, course_mod=None, wind=None, clock=0.0, clear=None, seat=gimbal.SHARED):
    """Shared 3D braille craft renderer across quad, helicopter, ornithopter and aerobat; `clear`, (the layer of it that is
    transparent, what share of what lies behind it covers), laid over the rest; `seat`, how its camera sits in its frame (`gimbal.Seat`)."""
    from coaxial.model.blocks import numpy as np
    m = shapes.view(yaw, pitch)
    fine = engine.fine(engine.camera(width, height, reach, distance=sight * reach, zoom=lens))
    at = np.asarray(pose['at'], float)
    centre = at if centre is None else np.asarray(centre, float)
    craft_vel, (m_prev, c_prev, world_shutter) = (
        gpu_motion.step_motion(pose, fine, m, centre, yaw, clock, gate)
        if world else (None, (m, centre, 0.0)))
    far = float(np.linalg.norm(at - centre)) + base_reach

    def raster(mesh, clocked, blurred):
        """(depth, colour) of a posed mesh; where its posing tells one the indices its motion blur draws: its own frame, a part
        moving past what a frame samples drawn sharp as a rotor past BLADES_RAD_S is drawn as its ring."""
        positions, normals, uv, materials, index = mesh[:5]
        return raster_mesh(positions, normals, uv, materials, index, m, fine, centre=tuple(centre), reach=far, card=lit, clock=clocked, blurred=blurred)
    depth, rgb = _meshed(functools.partial(posed_fn, pose, rotors, False), see, clear, raster, clock if world else None)
    own = ([] if see == 'bare' else discs_fn(pose, rotors, m, fine, centre)) + (
        arrows_fn(pose, thrusts, m, fine, centre) if thrusts is not None else [])
    inset, flir_on, peak_c = resolve_inset(inset, pose, yaw, pitch, width, height, gate, line_=line_, field=course_mod, clock=clock, seat=seat)
    if flir_on:
        _graded(depth, rgb, _warmest(peak_c, rotors))
    if not world:
        return braille(depth, rgb, np.zeros(depth.shape), width, height, colour, inset,
                       props=own, world=False)
    floor = np.rint(scenery.ground(m, fine, centre) * 12.0) * (1.0 / 12.0)
    stood = _scenery(m, fine, centre, gate, line_, course_mod, flir_on)
    wb = gpu_motion.world_blur_for(lit)
    blur_props = (wb.render(m, centre, m_prev, c_prev, fine, width, height,
                            gate=gate, line_=line_, field=course_mod,
                            shutter=world_shutter, craft_vel=craft_vel, lit=lit,
                            blocked_cells=gpu_motion.mask_vacated(depth, floor, stood),
                            mesh_blur=True, blocked_mesh=gpu_motion.mask_vacated(depth))
                  if wb is not None else [])
    ret_back, ret_front, merged_inset = reticle.overlays(
        pose, m, fine, centre, width, height, reach, gate=gate, field=course_mod,
        wind=wind, clock=clock, inset=inset)
    return braille(depth, rgb, floor, width, height, colour, merged_inset,
                   props=ret_back + brought_up(blur_props) + stood + ret_front + own)
