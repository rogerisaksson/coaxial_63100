"""Shared 3D Braille craft rendering and swept-rotor ring helpers across all four aircraft."""
import math

from coaxial.graphics import avionics, avionics_retro, engine, foc_panel, gpu_motion, inset as gfx_inset, onboard, reticle, scenery, shapes
from coaxial.graphics.fsaa import raster_mesh
from coaxial.graphics.lit import braille, project
from machine.aircraft import gimbal, grounds

#: Speed below which a propeller shows its blades (rad/s), swept rim dot spacing, and rim ink.
BLADES_RAD_S, RIM_EVERY = 20.0, 2
RIM_INK = (120, 132, 150)
_WORKER_CUT = [None]


def _resolve_inset(spec, pose, yaw, pitch, width, height, gate, line_, field, clock):
    """Expand compact `_craft_inset` worker descriptor off the UI thread, or pass regular dicts through."""
    if not isinstance(spec, dict) or '_craft_inset' not in spec:
        return spec
    aim, c_on, f_on, r_on, h_on, r_lite, labels, i_max, i_wep, rec_cells, cut = spec['_craft_inset']
    if _WORKER_CUT[0] != cut:
        _WORKER_CUT[0] = cut
        onboard.reset_blur()
        foc_panel.reset_wave()
    fld = field or grounds
    out = {}
    if c_on:
        eye = gimbal.lens(pose['at'], pose['turn'])
        dist = None if gate is None else math.dist(eye, fld.GATES[gate % len(fld.GATES)][:3])
        title, note = avionics_retro.gimbal_chrome(gate, dist, clock, onboard.FIELD_DEG)
        out.update(gfx_inset.docked(onboard.picture(eye, aim, gate, line_, fld, vel=pose.get('vel'), clock=clock),
                                    width, height, title, note))
    if f_on and r_lite:
        rotors = [{'angle': a, 'w': w, 'amps': am} for a, w, am in r_lite]
        out.update(foc_panel.docked(rotors, labels, width, height, i_max=i_max, clock=clock, taken=out, i_wep=i_wep))
    if r_on:
        out.update(avionics.gate_radar(pose['at'], yaw, width, height, gate, fld, clock, taken=out))
    if h_on:
        out.update(avionics_retro.pitch_ladder(pose, shapes.view(yaw, pitch), width, height, gate=gate, taken=out))
    if rec_cells:
        out.update(rec_cells)
    return out


def swept_rings(pose, rings_and_rotors, m, cam, centre):
    """[(dots, ink)]: each fast rotor's swept ring `(ring, spot)` dotted evenly along screen arc."""
    from coaxial.model.blocks import numpy as np
    from tools.cores import raster_braille as c_braille
    turn, at = np.asarray(pose['turn'], float), np.asarray(pose['at'], float)
    h, w_px = cam['height'], cam['width']
    rim = np.zeros((h, w_px), bool)
    fast = [(ring, spot) for (ring, spot), (_angle, w, *_heat) in rings_and_rotors if abs(w) >= BLADES_RAD_S]
    if not fast:
        return [(rim, RIM_INK)]
    n0 = len(fast[0][0])
    if all(len(rg) == n0 for rg, _sp in fast) and c_braille.swept_rings(
            np.asarray([rg for rg, _sp in fast], float), np.asarray([sp for _rg, sp in fast], float),
            turn, at, m, cam, centre, RIM_EVERY, rim):
        return [(rim, RIM_INK)]
    for ring, spot in fast:
        hub = at + turn @ np.asarray(spot, float)
        sx, sy, sw = project(ring @ turn.T + hub, m, cam, centre)
        x1, y1, w1 = np.roll(sx, -1), np.roll(sy, -1), np.roll(sw, -1)
        seg = (sw > 0.0) & (w1 > 0.0)
        if not seg.any():
            continue
        ds = np.where(seg, np.hypot(x1 - sx, y1 - sy), 0.0)
        total = float(ds.sum())
        if not math.isfinite(total) or total < 1.0:
            continue
        max_dots = max(1, w_px * h)
        raw_n = total / RIM_EVERY
        n = max_dots if (not math.isfinite(raw_n) or raw_n >= max_dots) else max(1, int(round(raw_n)))
        knots, ask = np.r_[0.0, np.cumsum(ds)], np.arange(n) * (total / n)
        k = np.clip(np.searchsorted(knots, ask, side='right') - 1, 0, len(sx) - 1)
        valid = seg[k] & (ds[k] > 1e-9)
        k, ask = k[valid], ask[valid]
        t = (ask - knots[k]) / ds[k]
        fx = sx[k] + (x1[k] - sx[k]) * t
        fy = sy[k] + (y1[k] - sy[k]) * t
        fin = np.isfinite(fx) & np.isfinite(fy) & (fx >= -0.5) & (fx < w_px) & (fy >= -0.5) & (fy < h)
        px = np.rint(fx[fin]).astype(np.int32)
        py = np.rint(fy[fin]).astype(np.int32)
        if not c_braille.rim_dots(px, py, rim):
            ok = (px >= 0) & (px < w_px) & (py >= 0) & (py < h)
            for y, x in zip(py[ok].tolist(), px[ok].tolist()):
                if not (rim[y, x] or (y > 0 and rim[y - 1, x]) or (y + 1 < h and rim[y + 1, x])
                        or (x > 0 and rim[y, x - 1]) or (x + 1 < w_px and rim[y, x + 1])):
                    rim[y, x] = True
    return [(rim, RIM_INK)]


def render_craft(pose, rotors, width, height, yaw, pitch, reach, sight, base_reach, centre,
                 colour, lit, world, gate, thrusts, line_, inset, see, lens,
                 posed_fn, discs_fn, arrows_fn, course_mod=None, wind=None, clock=0.0):
    """Shared 3D braille craft renderer across quad, helicopter, ornithopter and aerobat."""
    from coaxial.model.blocks import numpy as np
    m = shapes.view(yaw, pitch)
    fine = engine.fine(engine.camera(width, height, reach, distance=sight * reach, zoom=lens))
    at = np.asarray(pose['at'], float)
    centre = at if centre is None else np.asarray(centre, float)
    positions, normals, uv, materials, index = posed_fn(pose, rotors, False, see)
    craft_vel, (m_prev, c_prev, world_shutter) = (
        gpu_motion.step_motion(pose, fine, m, centre, yaw, clock, gate)
        if world else (None, (m, centre, 0.0)))
    depth, rgb = raster_mesh(positions, normals, uv, materials, index, m, fine,
                             tuple(centre), float(np.linalg.norm(at - centre)) + base_reach, lit,
                             clock=clock if world else None)
    own = ([] if see == 'bare' else discs_fn(pose, rotors, m, fine, centre)) + (
        arrows_fn(pose, thrusts, m, fine, centre) if thrusts is not None else [])
    inset = _resolve_inset(inset, pose, yaw, pitch, width, height, gate, line_, course_mod, clock)
    if not world:
        return braille(depth, rgb, np.zeros(depth.shape), width, height, colour, inset,
                       props=own)
    floor = np.rint(scenery.ground(m, fine, centre) * 12.0) * (1.0 / 12.0)
    scenery_props = (scenery.props(m, fine, centre, gate, line_) if course_mod is None
                     else scenery.props(m, fine, centre, gate, line_, course_mod))
    scenery_props = [(d, (c.astype(int) & 0xF0).astype(float)) for d, c in scenery_props]
    wb = gpu_motion.world_blur_for(lit)
    blur_props = (wb.render(m, centre, m_prev, c_prev, fine, width, height,
                            gate=gate, line_=line_, field=course_mod,
                            shutter=world_shutter, craft_vel=craft_vel, lit=lit,
                            blocked_cells=gpu_motion.mask_vacated(depth, floor, scenery_props),
                            mesh_blur=True, blocked_mesh=gpu_motion.mask_vacated(depth))
                  if wb is not None else [])
    ret_back, ret_front, merged_inset = reticle.overlays(
        pose, m, fine, centre, width, height, reach, gate=gate, field=course_mod,
        wind=wind, clock=clock, inset=inset)
    return braille(depth, rgb, floor, width, height, colour, merged_inset,
                   props=ret_back + blur_props + scenery_props + ret_front + own)
