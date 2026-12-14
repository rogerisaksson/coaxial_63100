"""Centred 3D hardware topology and NAT/EMU/SIM signal-path showcase for the front-page menu.

Orchestrates the 3D Braille holotable (`terminal.menu_scene3d`): Host PC/GPU -> active tier
bridge -> N RS485 bus rails -> reduced 3D machine -> graphical Coaxial 63100 node medallions.
"""
import math

from rich.text import Text

from terminal import menu_scene3d as s3d
from terminal.menu_nodes import Plan

#: Box-drawing hairline separator (single-cell fast path).
_H: str = '\u2500'
#: Craft pages that fly on MuJoCo rotors/wings/props.
_CRAFT_PAGES: frozenset[str] = frozenset(('quad', 'helicopter', 'ornithopter', 'aerobat'))


def _tier_palette(plan: Plan) -> tuple[str, str, str, str]:
    """`(main, dim, pulse, badge)` theme styles and header tag for `plan`'s active tier."""
    if plan.total == 0:
        return 'label', 'frame.hud', 'name', 'HOST / LOCAL'
    if plan.mode == 'EMU':
        if plan.emu and plan.sim:
            return 'node.emu', 'node.emu.dim', 'node.emu.pulse', 'EMU+SIM / HYBRID BUS'
        if plan.emu:
            return 'node.emu', 'node.emu.dim', 'node.emu.pulse', 'EMU / RENODE ARM M7'
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'EMU->SIM / FALLBACK'
    if plan.mode == 'NAT':
        if plan.nat:
            return 'node.nat', 'node.nat.dim', 'node.nat.pulse', 'NAT / USB-RS485 LIVE'
        return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'NAT->SIM / NO BOARD'
    return 'node.sim', 'node.sim.dim', 'node.sim.pulse', 'SIM / NATIVE C11 SIL'


def _bus_desc(plan: Plan) -> str:
    """Short RS485 bus description for the bottom signal-chain summary."""
    if plan.name == 'humanoid':
        return '5x10M RS485'
    if plan.name == 'quad':
        return '4xBUS RS485'
    if plan.name == 'ornithopter':
        return '2xBUS RS485'
    return 'RS485 10M' if plan.nat else 'RS485 MODBUS'


def _chain_caption(plan: Plan, width: int) -> Text:
    """Centred end-to-end chain naming PC/GPU -> tier engine -> RS485 -> Coaxial nodes -> actuators."""
    main, _dim, _pulse, _badge = _tier_palette(plan)
    parts: list[tuple[str, str]] = [('PC/GPU', 'name')]
    if plan.total == 0:
        parts.extend([(' -> ', 'frame.hud'), ('HOST TOPOLOGY & DOCS (0 MCU)', 'label')])
    else:
        parts.append((' -> ', 'frame.hud'))
        if plan.mode == 'EMU' and plan.emu and plan.sim:
            parts.extend([('%d RENODE (%s)' % (plan.renodes, '+'.join(plan.buses)), 'node.emu'),
                          (' + ', 'label'), ('%d SIL' % plan.sim, 'node.sim')])
        elif plan.mode == 'EMU' and plan.emu:
            parts.append(('RENODE %dx M7' % plan.renodes, 'node.emu'))
        elif plan.mode == 'NAT' and plan.nat:
            parts.append(('USB-RS485 LIVE', 'node.nat'))
        elif plan.mode == 'NAT':
            parts.append(('NO BOARD -> SIL', 'node.sim'))
        else:
            parts.append(('NATIVE C11 SIL', 'node.sim'))
        parts.extend([(' -> ', 'frame.hud'), (_bus_desc(plan), main), (' -> ', 'frame.hud'),
                      ('%dx COAXIAL 63100' % plan.total, 'name'), (' -> ', 'frame.hud')])
        tail = ('20x BLDC SERVOS' if plan.name == 'humanoid'
                else '63100 MOTORS' if plan.name in _CRAFT_PAGES
                else '3-PH BLDC MOTOR')
        parts.append((tail, 'value'))
    plain_len = sum(len(t) for t, _s in parts)
    pad = max(0, (width - plain_len) // 2)
    out = Text(' ' * pad, no_wrap=True, overflow='ellipsis')
    for text, sty in parts:
        out.append(text, style=sty)
    return out


def compact_line(plan: Plan, width: int, now: float = 0.0) -> Text:
    """One-line centred fallback signal path when terminal height cannot fit the 3D canvas."""
    _ = now
    return _chain_caption(plan, max(24, int(width)))


def _draw_humanoid_tree(c: s3d.Braille3D, plan: Plan, bridge_out: tuple[float, float],
                        now: float) -> None:
    """Route the 5-bus RS485 tree cleanly into the reclining 3D humanoid and out to 20 Coaxial nodes."""
    w, h = float(c.w_px), float(c.h_px)
    emu_buses = frozenset(plan.buses)
    hum_cx, hum_cy = w * 0.51, h * 0.45
    hum_scale = min(w * 0.165, h * 0.62)
    anchors = s3d.draw_reclining_humanoid(c, hum_cx, hum_cy, hum_scale, emu_buses, now)

    # Clean 5-bus feeder trunk from Tier Bridge into the reclining robot (no wires crossing over torso).
    bx, by = bridge_out
    in_x, in_y = anchors['IN']
    trunk_dim = 'node.emu.dim' if plan.emu else 'node.sim.dim'
    trunk_pulse = 'node.emu.pulse' if plan.emu else 'node.sim.pulse'
    c.trace([(bx, by), (w * 0.36, by), (in_x, in_y)], trunk_dim, trunk_pulse, 3, now, phase_off=0.10)
    if plan.emu and plan.sim:
        c.trace([(bx, by + 3.0), (w * 0.36, by + 3.0), (in_x, in_y + 2.0)],
                'node.sim.dim', 'node.sim.pulse', 3, now, phase_off=0.55)

    # Right-hand 5x4 graphical Coaxial board medallion tree (`LA, LL, AX, RL, RA`) fanned cleanly outward.
    fan_x = w * 0.68
    node_x0, node_x1 = w * 0.72, w * 0.92
    step_x = (node_x1 - node_x0) / 3.0
    compact = c.h_cells < 8
    y_top = h * (0.10 if compact else 0.14)
    y_bot = h * (0.88 if compact else 0.76)
    step_y = (y_bot - y_top) / 4.0
    node_r = max(1.4, min(2.8, step_x * 0.34, step_y * 0.36))

    for idx, bus in enumerate(s3d.ROBOT_TREE_BUSES):
        on_emu = bus in emu_buses
        b_main = 'node.emu' if on_emu else 'node.sim'
        b_dim = 'node.emu.dim' if on_emu else 'node.sim.dim'
        b_pulse = 'node.emu.pulse' if on_emu else 'node.sim.pulse'
        ny = y_top + idx * step_y
        ax, ay = anchors[bus]
        # Clean outward RS485 limb branch: robot limb hub -> tree elbow -> 4 chained Coaxial board rings.
        c.trace([(ax, ay), (fan_x, ny), (node_x0 - node_r - 0.8, ny)],
                b_dim, b_pulse, 3, now, phase_off=idx * 0.19)
        for u in range(4):
            nx = node_x0 + u * step_x
            if u > 0:
                px = node_x0 + (u - 1) * step_x + node_r + 0.5
                c.line(px, ny, nx - node_r - 0.5, ny, b_dim, 3)
            c.coaxial_node(nx, ny, node_r, b_main, b_dim, b_pulse, 6, now, idx=idx * 4 + u)
        lbl_col = min(c.w_cells - 2, int((node_x1 + node_r) / 2.0) + 2)
        lbl_row = max(0, min(c.h_cells - (1 if compact else 2), int(ny / 4.0)))
        c.stamp(lbl_col, lbl_row, bus, b_main)


def _draw_nodes_right(c: s3d.Braille3D, plan: Plan, bridge_out: tuple[float, float],
                      main: str, dim: str, pulse: str, now: float) -> None:
    """Draw the 3D craft/board/atlas centrepiece and its graphical Coaxial node symbols."""
    w, h = float(c.w_px), float(c.h_px)
    mid_cx, mid_cy = w * 0.56, h * 0.45
    mid_scale = min(w * 0.135, h * 0.40)
    bx, by = bridge_out
    node_x = w * 0.85

    if plan.name == 'quad':
        hubs = s3d.draw_quad_3d(c, mid_cx, mid_cy, mid_scale, main, dim, pulse, now)
        c.trace([(bx, by), (w * 0.40, mid_cy), (mid_cx - 6.0, mid_cy)], dim, pulse, 3, now, phase_off=0.12)
        r = max(2.2, min(3.4, h * 0.070))
        y_top, y_bot = h * 0.16, h * 0.74
        for k, (hx, hy) in enumerate(hubs):
            ny = y_top + k * ((y_bot - y_top) / 3.0)
            nx = node_x + (r * 1.4 if k % 2 else -r * 1.4)
            c.trace([(hx, hy), (w * 0.71, ny), (nx - r - 1.0, ny)], dim, pulse, 3, now, phase_off=k * 0.23)
            c.coaxial_node(nx, ny, r, main, dim, pulse, 6, now, idx=k)
            c.stamp(min(c.w_cells - 2, int((nx + r) / 2.0) + 2), max(0, min(c.h_cells - 2, int(ny / 4.0))),
                    'R%d' % (k + 1), main)
        return

    if plan.name == 'ornithopter':
        hubs = s3d.draw_ornithopter_3d(c, mid_cx, mid_cy, mid_scale, main, dim, pulse, now)
        r = max(3.2, min(4.8, h * 0.105))
        for k, ((hx, hy), ny, tag) in enumerate(zip(hubs, (h * 0.28, h * 0.62), ('FORE', 'AFT'))):
            c.trace([(bx, by), (w * 0.38, ny), (hx, hy), (node_x - r - 1.5, ny)],
                    dim, pulse, 3, now, phase_off=k * 0.45)
            c.coaxial_node(node_x, ny, r, main, dim, pulse, 6, now, idx=k)
            c.stamp(max(0, int((node_x - r) / 2.0) - 5), max(0, int(ny / 4.0)), tag, main)
        return

    if plan.name == 'helicopter':
        hx, hy = s3d.draw_helicopter_3d(c, mid_cx, mid_cy, mid_scale, main, dim, pulse, now)
    elif plan.name == 'aerobat':
        hx, hy = s3d.draw_aerobat_3d(c, mid_cx, mid_cy, mid_scale, main, dim, pulse, now)
    elif plan.total == 0:
        hx, hy = s3d.draw_atlas_3d(c, mid_cx, mid_cy, mid_scale, now)
        c.trace([(bx, by), (hx - 6.0, hy)], 'frame.hud', 'name', 3, now, active=False)
        return
    else:
        hx, hy = s3d.draw_board_3d(c, mid_cx, mid_cy, mid_scale, main, dim, pulse, now)

    r = max(4.2, min(6.6, h * 0.16, w * 0.06))
    c.trace([(bx, by), (w * 0.41, mid_cy), (hx, hy), (node_x - r - 1.5, mid_cy)],
            dim, pulse, 3, now, phase_off=0.25)
    c.coaxial_node(node_x, mid_cy, r, main, dim, pulse, 6, now, idx=0)
    if c.h_cells >= 7:
        c.stamp(max(0, int(node_x / 2.0) - 3), max(0, min(c.h_cells - 2, int((mid_cy + r) / 4.0) + 1)),
                '63100', main)


def _stage_labels(c: s3d.Braille3D, plan: Plan, main: str) -> None:
    """Stamp crisp centred 3D stage callouts along the bottom rail of the holotable."""
    row = c.h_cells - 1
    w = c.w_cells
    tier_lbl = ('HOST LOCAL' if plan.total == 0
                else 'RENODE+SIL' if plan.emu and plan.sim
                else 'RENODE M7' if plan.emu
                else 'USB-RS485' if plan.nat
                else 'NATIVE SIL')
    dev_lbl = ('HUMANOID 3D' if plan.name == 'humanoid'
               else plan.name.upper() + ' 3D' if plan.name in _CRAFT_PAGES
               else 'ATLAS 3D' if plan.total == 0
               else 'COAXIAL 63100')
    node_lbl = ('0 MCU' if plan.total == 0
                else '%d NODES' % plan.total if plan.total > 1
                else '1 NODE')
    specs = (
        (0.11, 'PC / GPU', 'name'),
        (0.28, tier_lbl, main),
        (0.55, dev_lbl, 'value' if plan.total else 'label'),
        (0.85, node_lbl, main),
    )
    for frac, text, sty in specs:
        col = max(0, min(w - len(text), int(w * frac - len(text) * 0.5)))
        c.stamp(col, row, text, sty)


def _draw_holotable(c: s3d.Braille3D) -> None:
    """Subtle receding 3D perspective blueprint floor grid anchoring the holotable."""
    w, h = float(c.w_px), float(c.h_px)
    y_top, y_bot = h * 0.56, h * 0.91
    for frac in (0.0, 0.38, 0.72, 1.0):
        y = y_top + (y_bot - y_top) * frac
        inset = (1.0 - frac) * w * 0.14
        c.line(inset, y, w - inset, y, 'frame', 1, stride=3)
    for k in range(-3, 4):
        u = 0.5 + k * 0.13
        c.line(w * (0.14 + 0.72 * u), y_top, w * (0.02 + 0.96 * u), y_bot, 'frame', 1, stride=4)


def _draw_pc_gpu(c: s3d.Braille3D, cx: float, cy: float, scale: float, now: float) -> tuple[float, float]:
    """Draw a 3D isometric Host PC / Embedded Controller chassis with spinning GPU fan; return port `(x, y)`."""
    view = s3d.View3D(cx, cy, scale, yaw=-0.52 + 0.08 * math.sin(now * 0.5), pitch=0.34, dist=6.5)
    c.box3((0.0, 0.0, 0.0), 0.72, 0.85, 0.48, view, 'frame.hud', 'name', 4)
    c.box3((0.02, -0.18, 0.0), 0.56, 0.12, 0.36, view, 'frame.hud', 'value', 5)
    c.ring3((0.18, -0.18, 0.37), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            0.22, view, 'value', 6, segs=14, spin=now * 4.0, spokes=3)
    lx, ly, _lz = view.project(-0.45, 0.52, 0.48)
    c.dot2(lx, ly, 'node.emu.pulse', 7)
    rx, ry, _rz = view.project(0.72, -0.05, 0.0)
    return rx, ry


def _draw_tier_bridge(c: s3d.Braille3D, cx: float, cy: float, scale: float, plan: Plan,
                      main: str, dim: str, pulse: str, now: float) -> tuple[tuple[float, float], tuple[float, float]]:
    """Draw the 3D NAT / EMU / SIM tier link hardware core; return `(in_pt, out_pt)`."""
    view = s3d.View3D(cx, cy, scale, yaw=0.42 + 0.12 * math.sin(now * 0.7), pitch=0.30, dist=6.0)
    if plan.total == 0:
        c.box3((0.0, 0.0, 0.0), 0.48, 0.36, 0.38, view, 'frame', 'frame.hud', 4)
    elif plan.mode == 'EMU' and plan.emu and plan.sim:
        c.box3((0.0, 0.36, 0.0), 0.54, 0.28, 0.42, view, 'node.emu.dim', 'node.emu', 5)
        c.box3((0.0, -0.36, 0.0), 0.54, 0.28, 0.42, view, 'node.sim.dim', 'node.sim', 5)
    elif plan.mode == 'EMU' and plan.emu:
        c.box3((0.0, 0.34, 0.0), 0.54, 0.24, 0.42, view, dim, main, 5)
        c.box3((0.0, -0.28, 0.0), 0.54, 0.24, 0.42, view, dim, main, 5)
        c.ring3((0.0, 0.03, 0.43), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                0.18, view, pulse, 6, segs=12, spin=now * 2.5, spokes=2)
    elif plan.mode == 'NAT' and plan.nat:
        c.box3((0.0, 0.0, 0.0), 0.62, 0.32, 0.34, view, dim, main, 5)
        c.line3((-0.62, 0.0, 0.0), (0.62, 0.0, 0.0), view, pulse, 6)
    else:
        spin_v = s3d.View3D(cx, cy, scale, yaw=now * 0.55, pitch=0.35, dist=6.0)
        apex_t, apex_b = (0.0, 0.68, 0.0), (0.0, -0.68, 0.0)
        eq = ((0.56, 0.0, 0.0), (0.0, 0.0, 0.56), (-0.56, 0.0, 0.0), (0.0, 0.0, -0.56))
        for k in range(4):
            c.line3(eq[k], eq[(k + 1) % 4], spin_v, main, 5)
            c.line3(apex_t, eq[k], spin_v, main if k < 2 else dim, 5)
            c.line3(apex_b, eq[k], spin_v, dim, 4)
    return view.project(-0.56, 0.0, 0.0)[:2], view.project(0.56, 0.0, 0.0)[:2]


def diagram_lines(plan: Plan, width: int, now: float = 0.0, height: int = 15) -> list[Text]:
    """Centred 3D Braille topology viewport (`height` rows, min 7) for the bottom of the menu."""
    room = max(40, int(width))
    total_h = max(7, min(20, int(height)))
    canvas_w = min(room - 2, 126)
    canvas_h = max(5, total_h - 2)
    main, dim, pulse, badge = _tier_palette(plan)

    # Row 0: centred hairline header naming the 3D topology & active tier.
    hdr_mid = ' 3D TOPOLOGY  ' + badge + ' '
    side = max(2, (canvas_w - len(hdr_mid)) // 2)
    hdr_pad = max(0, (room - (side * 2 + len(hdr_mid))) // 2)
    hdr = Text(' ' * hdr_pad, no_wrap=True, overflow='ellipsis')
    hdr.append(_H * side + ' 3D TOPOLOGY  ', style='frame.hud')
    hdr.append(badge, style=main)
    hdr.append(' ' + _H * side, style='frame.hud')

    # Render the live 3D Braille holotable scene.
    c = s3d.Braille3D(canvas_w, canvas_h)
    _draw_holotable(c)
    w, h = float(c.w_px), float(c.h_px)
    cy = h * (0.50 if canvas_h < 8 else 0.45)
    pc_scale = min(w * 0.085, h * (0.36 if canvas_h < 8 else 0.30))
    pc_out = _draw_pc_gpu(c, w * 0.11, cy, pc_scale, now)
    br_scale = min(w * 0.080, h * (0.34 if canvas_h < 8 else 0.28))
    br_in, br_out = _draw_tier_bridge(c, w * 0.28, cy, br_scale, plan, main, dim, pulse, now)
    c.trace([pc_out, br_in], dim, pulse, 3, now, phase_off=0.0, active=plan.total > 0)

    if plan.name == 'humanoid':
        _draw_humanoid_tree(c, plan, br_out, now)
    else:
        _draw_nodes_right(c, plan, br_out, main, dim, pulse, now)
    if canvas_h >= 8:
        _stage_labels(c, plan, main)

    left_pad = max(0, (room - canvas_w) // 2)
    out: list[Text] = [hdr]
    for row in c.render():
        if left_pad:
            padded = Text(' ' * left_pad, no_wrap=True, overflow='crop')
            padded.append_text(row)
            out.append(padded)
        else:
            out.append(row)
    out.append(_chain_caption(plan, room))
    return out
