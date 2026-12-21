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


def _read() -> dict:
    """What was kept: the file's fields, none where there is no file or the file holds none."""
    try:
        with open(KEPT, encoding='utf-8') as f:
            raw = json.load(f)
    except (OSError, ValueError):
        return {}
    return raw if isinstance(raw, dict) else {}


def _endpoint(entry) -> str | None:
    """`entry` as a host and a port are written, None where it is none."""
    try:
        return fusta_net.format_endpoint(*fusta_net.parse_endpoint(entry)) if isinstance(entry, str) else None
    except ValueError:
        return None


def kept() -> tuple[str, list[str]]:
    """`(current, recent)` FuSta Ethernet targets, defaulting to `localhost`."""
    if _CACHE[0]:
        return _CACHE[1], list(_CACHE[2])
    raw = _read()
    cur, items = _endpoint(raw.get('current')), raw.get('recent')
    known = [cur, *map(_endpoint, items if isinstance(items, list) else []), _endpoint(fusta_net.DEFAULT_HOST)]
    rec = [entry for entry in dict.fromkeys(known) if entry is not None][:MAX_RECENT]
    if fusta_net.DEFAULT_HOST not in rec:
        rec = rec[:MAX_RECENT - 1] + [fusta_net.DEFAULT_HOST]
    cur = cur or rec[0]
    if cur not in rec:
        rec = [cur, *rec][:MAX_RECENT]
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


def _choose(dlg: dict, on_pick) -> bool:
    """The host typed, else the one the cursor is on, kept and picked; whether it was one."""
    rec = dlg['recent']
    try:
        cur, updated = keep(dlg['typed'].strip() or (rec[dlg['cursor']] if rec else fusta_net.DEFAULT_HOST))
    except ValueError:
        dlg['error'] = 'INVALID HOST OR PORT (USE IP OR HOST:PORT)'
        return False
    dlg['current'], dlg['recent'], dlg['error'] = cur, updated, ''
    if on_pick is not None:
        on_pick(cur)
    return True


def _drop(dlg: dict, on_pick) -> None:
    """The host the cursor is on let go of those kept, but the default; another picked where it was the current."""
    picked, was_cur = dlg['recent'][dlg['cursor']], dlg['current']
    if picked == fusta_net.DEFAULT_HOST:
        return
    cur, updated = remove(picked)
    dlg['current'], dlg['recent'] = cur, updated
    dlg['cursor'] = min(dlg['cursor'], max(0, len(updated) - 1))
    if cur != was_cur and on_pick is not None:
        on_pick(cur)


def act_dialog(dlg: dict, key: str, on_pick=None) -> bool:
    """Handle one key press in the FuSta IP dialog; return True when the dialog closes."""
    rec = dlg['recent']
    if key in ('up', 'down') and rec:
        dlg['cursor'] = (dlg['cursor'] + (1 if key == 'down' else -1)) % len(rec)
    elif key == '\x1b':
        return True
    elif key in ('\r', '\n'):
        return _choose(dlg, on_pick)
    elif key in ('\x08', '\x7f', 'backspace'):
        dlg['typed'], dlg['error'] = dlg['typed'][:-1], ''
    elif key in ('delete', '\x1b[3~') and not dlg['typed'] and rec:
        _drop(dlg, on_pick)
    elif len(key) == 1 and key in _TYPED_CHARS and len(dlg['typed']) < 64:
        dlg['typed'] += key
        dlg['error'] = ''
    return False


def draw_dialog(dlg: dict) -> Group:
    """Render the saved FuSta Ethernet host selector and manual IP entry box."""
    lines: list[Text] = [
        Text(''),
        Text.assemble('   ', ('FUSTA CONTROLLER ETHERNET (ISO 25785-1)', 'name'),
                      ('   TCP+UDP PORT %d' % fusta_net.DEFAULT_PORT, 'label')),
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
