"""Docked stereo-eyes PiP, affordance plate, and 10 Mbit/s RS485 SIL bus overlays (`scanner.py`)."""
import math

from coaxial.graphics import inset
from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, packed
from machine.eyes import sight

PLATE_TITLE_INK = (0, 215, 215)
PLATE_KEY_INK = (255, 175, 0)
PLATE_LABEL_INK = (214, 220, 228)
PLATE_BG = (8, 14, 16)
CRC_INK, WEAR_INK = (255, 80, 80), (200, 120, 255)
BUS_TAGS = {
    'axis': 'AXS  ',
    'left_arm': 'L\u00b7ARM',
    'left_leg': 'L\u00b7LEG',
    'right_arm': 'R\u00b7ARM',
    'right_leg': 'R\u00b7LEG',
}
#: A board's mark: one with no drive, one calm, and what heat and load turn it to; the trunk line's ink.
PASSIVE_INK, CALM_INK, HOT_INK, LOAD_INK = (80, 145, 160), (64, 214, 200), (255, 110, 64), (255, 184, 80)
TRUNK_INK = (48, 88, 102)
#: A board's heat where none is told, the heat from which the mark turns, the span to whole, C, the least share that
#: outweighs the load.
BOARD_C, HEAT_FROM_C, HEAT_SPAN_C, HEAT_LEAST = 25.0, 35.0, 70.0, 0.35
#: The narrowest bus plate, cells inside its frame; the picture's ground where the eyes gave none.
BUS_MIN_W, BLIND_RGB = 18, (15, 22, 28)


def _render_plate_row(row_idx, top, left, width, text, code, key_frame):
    out = {}
    r = top + row_idx
    out[(r, left)] = (ord('\u2502'), key_frame)
    out[(r, left + width - 1)] = (ord('\u2502'), key_frame)
    padded = text.ljust(width - 2)[:width - 2]
    for c_idx, ch in enumerate(padded):
        out[(r, left + 1 + c_idx)] = (ord(ch), code)
    return out


def _build_plate_rows(offered, max_rows=7):
    return ([('[%s] %s  %s' % (key, word, thing), packed(PLATE_KEY_INK, PLATE_BG))
             for key, _verb, word, _at, thing in offered[:max_rows]]
            or [('(nothing to act on)', packed(PLATE_LABEL_INK, PLATE_BG))])


_AFFORD_CACHE: list = [None, None]


def affordance_plate(offered, top, left, width):
    """Render the framed affordance interaction plate beneath the picture-in-picture inset."""
    key = (tuple(offered), top, left, width)
    if _AFFORD_CACHE[0] == key and _AFFORD_CACHE[1] is not None:
        return dict(_AFFORD_CACHE[1])
    key_frame = packed(FRAME_INK)
    lines = _build_plate_rows(offered)
    height = len(lines) + 2
    out = {}

    title = ' ACTIONS '
    head_edge = (title + '\u2500' * (width - 2 - len(title)))[:width - 2]
    out[(top, left)] = (ord(FRAME_CORNERS[0]), key_frame)
    out[(top, left + width - 1)] = (ord(FRAME_CORNERS[1]), key_frame)
    for c, ch in enumerate(head_edge):
        out[(top, left + 1 + c)] = (ord(ch), key_frame)

    for r_idx, (text, code) in enumerate(lines):
        out.update(_render_plate_row(r_idx + 1, top, left, width, text, code, key_frame))

    bottom_r = top + height - 1
    out[(bottom_r, left)] = (ord(FRAME_CORNERS[2]), key_frame)
    out[(bottom_r, left + width - 1)] = (ord(FRAME_CORNERS[3]), key_frame)
    for c in range(width - 2):
        out[(bottom_r, left + 1 + c)] = (ord('\u2500'), key_frame)
    _AFFORD_CACHE[0], _AFFORD_CACHE[1] = key, out
    return dict(out)


def _board_cell(now, joint, alarmed, passive, pk_default):
    if passive:
        return ord('\u25b1'), packed(PASSIVE_INK, PLATE_BG)
    if joint in alarmed:
        return ord('\u25b0'), packed(WEAR_INK, PLATE_BG)
    tau = abs(float((now.get('torque') or {}).get(joint, 0.0))) if now else 0.0
    pk = max(1.0, float((now.get('peak') or {}).get(joint, pk_default))) if now else pk_default
    deg_c = float((now.get('temp') or {}).get(joint, BOARD_C)) if now else BOARD_C
    load = max(0.0, min(1.0, math.sqrt(tau / pk)))
    heat = max(0.0, min(1.0, (deg_c - HEAT_FROM_C) / HEAT_SPAN_C))
    use_h = heat > load and heat > HEAT_LEAST
    u, target_rgb = (heat, HOT_INK) if use_h else (load, LOAD_INK)
    ink = tuple(int(a + (b - a) * u) for a, b in zip(CALM_INK, target_rgb))
    return ord('\u25b0'), packed(ink, PLATE_BG)


def _limb_bus_row(r, left, width, inner, b_name, joints, now, *, alarms, key_frame, trunk_code):
    from machine.body import drives
    out = {(r, left): (ord('\u2502'), key_frame), (r, left + width - 1): (ord('\u2502'), key_frame),
           (r, left + 6): (ord('\u251c'), packed(FRAME_INK, PLATE_BG))}
    tag = BUS_TAGS.get(b_name) or b_name[:5].upper().ljust(5)
    out.update({(r, left + 1 + c): (ord(ch), packed(PLATE_TITLE_INK, PLATE_BG)) for c, ch in enumerate(tag)})
    torques = (now.get('torque') or {}) if now else {}
    pk_share = 0.0
    for u, j in enumerate(joints[:9]):
        pas = drives.passive(j)
        pk = 1.0 if pas else max(1.0, float(drives.peak(j)))
        pk_share = max(pk_share, (0.0 if pas else min(1.0, abs(float(torques.get(j, 0.0))) / pk)))
        out[(r, left + 7 + u)] = _board_cell(now, j, alarms, pas, pk)
    for u in range(len(joints), 9):
        out[(r, left + 7 + u)] = (ord('\u2500'), trunk_code)
    tail = ('%4.0f%%' % (pk_share * 100.0)).rjust(inner - 15)[:inner - 15]
    out.update({(r, left + 16 + c): (ord(ch), packed(PLATE_LABEL_INK, PLATE_BG)) for c, ch in enumerate(tail)})
    return out


def _foot(now, alarms, inner, key_frame):
    """The bus plate's bottom edge, `inner` cells: the robot's shutdown, its boards in alarm and the frames lost at its
    right."""
    buses = (now.get('buses') or {}) if now else {}
    crc = sum(int(v[1]) for v in buses.values() if len(v) > 1)
    notes = ((' SHUTDOWN ', packed(CRC_INK)),) * bool(now and now.get('shutdown')) + (
        (' WEAR %d ' % len(alarms), packed(WEAR_INK)),) * bool(alarms) + (
        (' CRC %d ' % crc, packed(CRC_INK)) if crc else (' CRC OK ', packed(PLATE_KEY_INK)),)
    line = [(ord('\u2500'), key_frame)] * inner
    at = inner - 1
    for note, ink in reversed(notes):
        at = max(1, at - len(note))
        line[at:at + len(note)] = [(ord(ch), ink) for ch in note][:inner - at]
    return line[:inner]


def bus_plate(now, top, left, width):
    """Render the framed 10 Mbit/s RS485 Modbus RTU per-extremity SIL bus and 27-board status graphic."""
    from machine.senses import edge
    inner = width - 2
    if inner < BUS_MIN_W:
        return {}
    key_frame, trunk_code = packed(FRAME_INK), packed(TRUNK_INK, PLATE_BG)
    alarms = {str(a[0]).split('.')[0] for a in ((now.get('wear') or {}).get('alarms') or ())} if now else set()
    bot, title = top + len(edge.LIMBS) + 1, ' RS485 10M SIL '
    out = {at: (ord(ch), key_frame) for ch, at in zip(
        FRAME_CORNERS, ((top, left), (top, left + width - 1), (bot, left), (bot, left + width - 1)))}
    for c in range(inner):
        ch = title[c] if c < len(title) else '\u2500'
        out[(top, left + 1 + c)] = (ord(ch), packed(PLATE_TITLE_INK) if c < len(title) else key_frame)
    for idx, (b_name, joints) in enumerate(edge.LIMBS):
        out.update(_limb_bus_row(top + 1 + idx, left, width, inner, b_name, joints, now, alarms=alarms,
                                 key_frame=key_frame, trunk_code=trunk_code))
    out.update({(bot, left + 1 + c): cell for c, cell in enumerate(_foot(now, alarms, inner, key_frame))})
    return out


def _fallback_seen(now, detected):
    import numpy as np
    vw, vh = sight.VIEW
    thumb = np.full((vh, vw, 3), BLIND_RGB, dtype=np.uint8)
    where = (now.get('where') if now else None) or (0.0, 0.0, 0.0)
    hulls = []
    for item in detected[:3]:
        k = item['kind']
        bx = max(2, min(vw - 6, int(vw / 2 + (item['pos'][0] - where[0]) * 8)))
        by = max(2, min(vh - 6, int(vh / 2 - (item['pos'][2] - where[2]) * 4)))
        hulls.append((k, sight.INK.get(k, sight.INK['thing']),
                      [(bx, by), (bx + 5, by), (bx + 5, by + 4), (bx, by + 4)]))
    return thumb, hulls


def docked_vision(scanner, now, width, height, offered=()):
    """Render the docked stereo eyes PiP, affordance plate, and 10 Mbit/s RS485 SIL bus graphic."""
    seen = now.get('seen') if now else None
    if seen is None:
        seen = _fallback_seen(now, scanner.seen(now))
    cells = inset.eyes(seen, width, height)
    if not cells:
        return {}
    max_r = max(r for r, _c in cells)
    min_c = min(c for _r, c in cells)
    box_w = max(c for _r, c in cells) - min_c + 1
    plate_top = max_r + 1
    if plate_top + 5 < height:
        cells.update(affordance_plate(offered, plate_top, min_c, box_w))
    bus_top = max(r for r, _c in cells) + 1
    if plate_top + 5 < height and bus_top + 7 < height - 1:
        cells.update(bus_plate(now, bus_top, min_c, box_w))
    return cells
