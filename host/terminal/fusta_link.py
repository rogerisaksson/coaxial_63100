"""Persisted Soft RT FuSta Ethernet host config, recent IP list, and front-page dialog."""
import json
import os

from rich.console import Group
from rich.text import Text

from machine.process import fusta_net

#: Where saved FuSta Ethernet endpoints are stored (`LOCALAPPDATA/coaxial_63100/fusta.json`).
KEPT = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'),
                    'coaxial_63100', 'fusta.json')
MAX_RECENT = 8
_CACHE: list = [False, fusta_net.DEFAULT_HOST, [fusta_net.DEFAULT_HOST]]
_TYPED_CHARS = frozenset('0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.:-_[]')
#: The cells a machine's address and port take in the dialog.
ADDRESS_W = 22


def invalidate() -> None:
    """Clear the cached FuSta endpoint configuration so next access reads disk."""
    _CACHE[0] = False


def _save(cur: str, rec: list[str]) -> tuple[str, list[str]]:
    os.makedirs(os.path.dirname(KEPT), exist_ok=True)
    with open(KEPT, 'w', encoding='utf-8', newline='\n') as f:
        json.dump({'current': cur, 'recent': rec}, f, indent=2)
    _CACHE[0], _CACHE[1], _CACHE[2] = True, cur, list(rec)
    return cur, list(rec)


def kept() -> tuple[str, list[str]]:
    """`(current, recent)` FuSta Ethernet targets, defaulting to `localhost`."""
    if _CACHE[0]:
        return _CACHE[1], list(_CACHE[2])
    try:
        with open(KEPT, encoding='utf-8') as f:
            raw = json.load(f)
    except (OSError, ValueError):
        raw = {}
    raw_rec = raw.get('recent') if isinstance(raw, dict) else None
    items = raw_rec if isinstance(raw_rec, list) else []
    rec: list[str] = []
    for entry in [raw.get('current') if isinstance(raw, dict) else None, *items, fusta_net.DEFAULT_HOST]:
        if not isinstance(entry, str):
            continue
        try:
            norm = fusta_net.format_endpoint(*fusta_net.parse_endpoint(entry))
        except ValueError:
            continue
        if norm not in rec:
            rec.append(norm)
    rec = rec[:MAX_RECENT]
    if fusta_net.DEFAULT_HOST not in rec:
        rec = (rec[:MAX_RECENT - 1] + [fusta_net.DEFAULT_HOST]) if rec else [fusta_net.DEFAULT_HOST]
    cur_raw = raw.get('current') if isinstance(raw, dict) else None
    try:
        cur = fusta_net.format_endpoint(*fusta_net.parse_endpoint(cur_raw)) if isinstance(cur_raw, str) else rec[0]
    except ValueError:
        cur = rec[0]
    if cur not in rec:
        rec = [cur, *[x for x in rec if x != cur]][:MAX_RECENT]
    _CACHE[0], _CACHE[1], _CACHE[2] = True, cur, list(rec)
    return cur, list(rec)


def current() -> str:
    """Active FuSta Ethernet endpoint (`COAXIAL_FUSTA` override if set, else persisted choice)."""
    env = os.environ.get(fusta_net.ENV_FUSTA)
    if env:
        try:
            return fusta_net.format_endpoint(*fusta_net.parse_endpoint(env))
        except ValueError:
            pass
    return kept()[0]


def active() -> tuple[str, bool]:
    """`(endpoint, is_local)` for the currently selected FuSta controller host."""
    target = current()
    return target, fusta_net.is_local(target)


def keep(target: str) -> tuple[str, list[str]]:
    """Validate `target`, make the target active, prepend to `recent`, and save."""
    norm = fusta_net.format_endpoint(*fusta_net.parse_endpoint(target))
    _prev, rec = kept()
    ordered = [norm] + [x for x in rec if x != norm]
    ordered = ordered[:MAX_RECENT]
    if fusta_net.DEFAULT_HOST not in ordered:
        ordered = ordered[:MAX_RECENT - 1] + [fusta_net.DEFAULT_HOST]
    return _save(norm, ordered)


def remove(target: str) -> tuple[str, list[str]]:
    """Remove non-default `target` from saved `recent` hosts and fall back to `localhost` if active."""
    cur, rec = kept()
    try:
        norm = fusta_net.format_endpoint(*fusta_net.parse_endpoint(target))
    except ValueError:
        return cur, rec
    if norm == fusta_net.DEFAULT_HOST:
        return cur, rec
    out = [x for x in rec if x != norm] or [fusta_net.DEFAULT_HOST]
    return _save(fusta_net.DEFAULT_HOST if cur == norm else cur, out)


def open_dialog() -> dict:
    """Initial mutable state dictionary for the front-page FuSta Ethernet IP dialog."""
    cur, rec = kept()
    return {'cursor': rec.index(cur) if cur in rec else 0, 'typed': '',
            'error': '', 'current': cur, 'recent': list(rec)}


def act_dialog(dlg: dict, key: str, on_pick=None) -> bool:
    """Handle one key press in the FuSta IP dialog; return True when the dialog closes."""
    rec = dlg['recent']
    if key == 'up' and rec:
        dlg['cursor'] = (dlg['cursor'] - 1) % len(rec)
        return False
    if key == 'down' and rec:
        dlg['cursor'] = (dlg['cursor'] + 1) % len(rec)
        return False
    if key == '\x1b':
        return True
    if key in ('\r', '\n'):
        asked = dlg['typed'].strip() or (rec[dlg['cursor']] if rec else fusta_net.DEFAULT_HOST)
        try:
            cur, updated = keep(asked)
        except ValueError:
            dlg['error'] = 'INVALID HOST OR PORT (USE IP OR HOST:PORT)'
            return False
        dlg['current'], dlg['recent'], dlg['error'] = cur, updated, ''
        if on_pick is not None:
            on_pick(cur)
        return True
    if key in ('\x08', '\x7f', 'backspace'):
        dlg['typed'], dlg['error'] = dlg['typed'][:-1], ''
        return False
    if key in ('delete', '\x1b[3~') and not dlg['typed'] and rec:
        picked = rec[dlg['cursor']]
        if picked != fusta_net.DEFAULT_HOST:
            was_cur = dlg['current']
            cur, updated = remove(picked)
            dlg['current'], dlg['recent'] = cur, updated
            dlg['cursor'] = min(dlg['cursor'], max(0, len(updated) - 1))
            if cur != was_cur and on_pick is not None:
                on_pick(cur)
        return False
    if len(key) == 1 and key in _TYPED_CHARS and len(dlg['typed']) < 64:
        dlg['typed'] += key
        dlg['error'] = ''
    return False


def draw_dialog(dlg: dict) -> Group:
    """Render the saved FuSta Ethernet host selector and manual IP entry box."""
    lines: list[Text] = [
        Text(''),
        Text.assemble('   ', ('FUSTA CONTROLLER ETHERNET (ISO 25785-1)', 'name'),
                      ('   TCP PORT %d' % fusta_net.DEFAULT_PORT, 'label')),
        Text('')]
    for idx, item in enumerate(dlg['recent']):
        sel = idx == dlg['cursor']
        sty = 'value' if sel else 'label'
        host, port = fusta_net.parse_endpoint(item)
        role = 'LOCAL LOOPBACK' if fusta_net.is_local(item) else 'SAVED ETHERNET'
        parts: list = [
            (' > ' if sel else '   ', 'value'),
            ('%d  ' % (idx + 1), sty),
            (item.ljust(24), sty),
            (('%s:%d' % (host, port)).ljust(ADDRESS_W), 'label'),
            ('  ', ''),
            (role, 'node.emu' if fusta_net.is_local(item) else 'node.nat'),
        ]
        if item == dlg['current']:
            parts.extend([('  ', ''), (' ACTIVE ', 'chip.live')])
        row = Text.assemble(*parts)
        row.no_wrap, row.overflow = True, 'ellipsis'
        lines.append(row)
    lines.append(Text(''))
    typed = dlg['typed']
    entry = Text.assemble(
        ('   NEW IP / HOST:PORT > ', 'name'),
        (typed + '\u2588' if typed else '(type IP or host:port, ENTER selects, DEL removes, ESC back)',
         'value' if typed else 'label'))
    entry.no_wrap, entry.overflow = True, 'ellipsis'
    lines.append(entry)
    if dlg.get('error'):
        lines.append(Text('   ' + dlg['error'], style='alarm'))
    return Group(*lines)
