"""The front page's lower box: what the board is, printed as a late-seventies console printed it.

Terse, upper case, a prompt and its answer, dotted leaders, in the tree's
palette, under the turning model. The register is the point, not the quotes:
the bench struck the ship's-computer talk and the film's own lines as silly.

Every hardware fact is the bus's. The identity page is command 0x41 -
the unit's name, type, firmware, protocol, MCU and its own description
line - and the fitment page is the parts list (0x6D kind 4), read once
through a short session that is closed again so a view can have the
port; with no board answering the stand-in answers, and the masthead's
chip already says SIMULATED. Nothing here names a part: an identity
with an empty parts list prints no parts. The third page is the host's
own account of how the software was built - engineered in dialogue with
Claude, a local LLM with the board's tools over MCP at the bench - and
the suites' size is read off `tests/.counts.json`, measured, or said to
be unmeasured on this terminal.

A page types in at teletype pace, holds, and decays from
the top row by row like phosphor before the next page ticks in -
identity, fitment, provenance, round again - with a block cursor
blinking throughout and a status row naming the inquiry. Nothing
scrolls mid-line and nothing jumps: a page longer than the box is
split into as many inquiries as it takes.
"""
import functools
import os
import textwrap
import time

from rich.text import Text

from tools.dev import counts
from tools.dev.suites import ROOT

#: Characters a second while a page types in: a teletype, not a modem.
CPS = 90.0
#: Seconds a finished page stands before it decays.
HOLD_S = 4.0
#: Seconds between one row going and the next, top down.
DECAY_ROW_S = 0.07
#: The cursor's blink, cycles a second.
BLINK_HZ = 2.0
#: The block the console leaves its cursor on.
CURSOR = '\u2588'
#: The leader column is the page's: its longest label, a space and at
#: least one dot - never past half the box. A fixed column either put a
#: label that filled it a column out or left it with no dot at all, and
#: a page wants both the line-up and the dot (UART5 TERMINATION).
def _column(labels, width):
    longest = max((len(label) for label in labels), default=0)
    return min(longest + 2, max(6, width // 2))
#: The host's portable cores, host-tested through gcc (docs/architecture/firmware.md).
CORES = 'MODBUS DRIVE THERMAL FILTER DAQ SHTP BOOT'


def identity_of(port, simulated):
    """`{'info', 'parts', 'origin', 'real'}` read once off the bus - the
    stand-in's when `simulated` - and the session closed again."""
    from coaxial.comm.session import open_session, standing

    session, origin = open_session(port, simulated=True if simulated else None)
    try:
        info = session.info()[0]
        parts = session.board.system.channel_map().get('parts', [])
        if standing(origin) == 'live':
            _told(session.board, origin)
    finally:
        session.close()
    return {'info': dict(info), 'parts': [dict(p) for p in parts],
            'origin': origin.label, 'real': origin.real, 'standing': standing(origin)}


def _told(board, origin):
    """A live board's versions told for every band (coaxial.devices.versions): its image, its bootloader's version,
    its colour against this checkout's build."""
    from coaxial.devices import images, versions
    from coaxial.errors import RigError
    try:
        state = board.boot.state()
    except RigError:
        state = None                        # before MINOR 18: no device 11 in the application
    versions.told(versions.seen(origin.port, origin.unit, images.of_board(board, state), versions.against(),
                                (state or {}).get('boot')))


_ORIG_COUNTS_LOAD = counts.load
_MEASURED_CACHE: list = [0.0, None]
_CUT_CACHE: dict = {}


def suites_measured():
    """(suites measured here, suites in the tree, checks measured) or None:
    the counts file is per host, a fresh clone has measured nothing,
    and a tier runs a subset - so the readout says how many of the tree's
    suites this terminal has run.
    """
    now = time.monotonic()
    use_cache = counts.load is _ORIG_COUNTS_LOAD
    if use_cache and 0.0 <= now - _MEASURED_CACHE[0] < 2.0:
        return _MEASURED_CACHE[1]
    suites = counts.load().get('suites') or {}
    try:
        in_tree = len([f for f in os.listdir(ROOT / 'tests')
                       if f.startswith('test_') and f.endswith('.py')])
    except OSError:
        res = None
    else:
        res = (len(suites), in_tree, sum(suites.values())) if suites else None
    if use_cache:
        _MEASURED_CACHE[0], _MEASURED_CACHE[1] = now, res
    return res


def _leader(label, value, width, cols):
    """`LABEL ......"""
    label = label.upper()
    dots = '.' * max(1, cols - len(label) - 1)
    head = label + ' ' + dots + ' '
    room, below = width - len(head), max(4, width - cols - 1)
    value = str(value).upper()
    parts = textwrap.wrap(value, room) if room >= 6 else []
    if parts:
        first = (('label', label + ' '), ('frame', dots + ' '), ('value', parts[0]))
        rest = textwrap.wrap(' '.join(parts[1:]), below) if parts[1:] else []
    else:
        first = (('label', label + ' '), ('frame', dots))
        rest = textwrap.wrap(value, below)
    return [first] + [(('label', ' ' * (cols + 1)), ('value', more)) for more in rest]


def _said(text, width, style='name'):
    """A line in the machine's own voice, wrapped."""
    return [((style, line),) for line in textwrap.wrap(text.upper(), width)
            or ['']]


def _table(width, pairs):
    """`pairs` (label, value) led across to one column, `width` cells."""
    cols = _column([label for label, _v in pairs], width)
    return [row for label, value in pairs for row in _leader(label, value, width, cols)]


def pages(identity, width, note=None, preload=None):
    """`[(title, rows)]` - each row a tuple of (style, text) runs, no row
    wider than `width`.
    """
    table = functools.partial(_table, width)
    ahead = []
    if preload:
        fetched = [('fetched', line) for line in preload.get('steps', [])]
        ahead = [('PRELOAD',
                  _said('> query preload', width)
                  + table([('model', preload.get('model', '?')),
                           ('memory', preload.get('memory', 'unknown')),
                           ('disk', preload.get('disk', 'unknown'))]
                          + fetched
                          + [('status', preload.get('status', 'idle'))]))]
    if identity is None:
        return ahead + [('AWAITING LINK',
                         _said('readout online. ready for inquiry', width)
                         + _said('> identify unit', width)
                         + table([('status', 'awaiting link')]
                                 + ([('link said', note)] if note else [])))]
    info, parts = identity['info'], identity['parts']
    # The origin's label says SIMULATED itself; a real one earns LIVE, an emulated one EMULATED.
    said = identity.get('standing', 'live' if identity['real'] else 'simulated')
    link = identity['origin'] + ('' if said == 'simulated' else ' ' + said)
    first = (_said('readout online. ready for inquiry', width)
             + _said('> identify unit', width)
             + table([
                 ('unit', info.get('device', 'unknown')),
                 ('type', str(info.get('type', 'unknown')).replace('_', ' ')),
                 ('firmware', '%s  protocol %s.%s' % (
                     info.get('firmware', '?'), info.get('proto_major', '?'),
                     info.get('proto_minor', '?'))),
                 ('mcu', info.get('mcu', 'unknown')),
                 ('commands', info.get('commands', '?')),
                 ('link', link)])
             + _said('> describe unit', width)
             + _said(info.get('description', 'unable to clarify'), width,
                     'value'))
    fitment = _said('> enumerate fitment', width)
    fitment += table([(part.get('name', '?'), part.get('what', ''))
                      for part in parts])
    if not parts:
        fitment += _said('no fitment reported', width, 'value')
    measured = suites_measured()
    proof = ('%d of %d suites run here, %d checks' % measured if measured
             else 'unmeasured on this terminal')
    third = (_said('> query origin of systems', width)
             + table([
                 ('engineered', 'in dialogue with claude / anthropic'),
                 ('at the bench', 'local llm, board tools over mcp'),
                 ('console', 'ccc local / anthropic claude'),
                 ('cores', CORES),
                 ('verification', proof),
                 ('record', 'findings: every measurement kept')])
             + _said('end of inquiry. standing by', width))
    return ahead + [('IDENTITY', first + _versions(width, table)), ('FITMENT', fitment),
                    ('PROVENANCE', third)]


def _versions(width, table):
    """The chain on the identity page: this host and each node met (coaxial.devices.versions), each its colour."""
    from coaxial.devices import versions
    own = versions.host()
    rows = [('host', '%s  api %s  %s' % (own.version, versions.api(own.proto),
                                         'yellow, from git %s' % own.commit if own.from_git else 'green'))]
    rows += [('unit %d %s' % (node.unit, node.port.lower()), '%s  api %s%s  %s' % (
        node.image.firmware, versions.api(node.image.proto), '  boot %d' % node.boot if node.boot else '',
        node.colour)) for node in versions.nodes()]
    return _said('> enumerate versions', width) + table(rows)


def inquiries(pages_, rows):
    """The pages cut to the box: `[(title, rows)]` with at most `rows`
    rows each, a long page becoming as many inquiries as it takes."""
    out = []
    for title, lines in pages_:
        for at in range(0, max(1, len(lines)), rows):
            out.append((title, lines[at:at + rows]))
    return out


def _length(lines):
    return sum(sum(len(t) for _s, t in row) for row in lines)


def fresh(now):
    return {'page': 0, 'typed': 0.0, 'phase': 'type', 'since': now,
            'last': now}


def step(state, now, count, lines):
    """One frame of the motion on `state`: typing, holding, decaying,
    then the next of `count` inquiries."""
    dt = max(0.0, now - state['last'])
    state['last'] = now
    if state['page'] >= count:
        state.update(page=0, typed=0.0, phase='type', since=now)
    if state['phase'] == 'type':
        state['typed'] += CPS * dt
        if state['typed'] >= _length(lines):
            state.update(phase='hold', since=now)
    elif state['phase'] == 'hold':
        if now - state['since'] >= HOLD_S:
            state.update(phase='decay', since=now)
    elif state['phase'] == 'decay':
        gone = int((now - state['since']) / DECAY_ROW_S)
        if gone > len(lines):
            state.update(page=(state['page'] + 1) % max(1, count),
                         typed=0.0, phase='type', since=now)


def _typed(lines, budget):
    """The rows with the first `budget` characters typed, and whether the
    page is finished."""
    out, left = [], int(budget)
    for row in lines:
        if left <= 0:
            break
        runs = []
        for style, text in row:
            take = text[:left]
            left -= len(take)
            runs.append((style, take))
            if left <= 0:
                break
        out.append(tuple(runs))
    return out


def frame(state, inquiry, count, now, width):
    """The box's body as rich Text: the status row, the page as it
    stands this frame, the cursor."""
    title, lines = inquiry
    page = Text(no_wrap=True, overflow='crop')
    page.append('INQUIRY %d/%d' % (state['page'] + 1, count), style='name')
    page.append('  ' + title, style='label')
    page.append('\n')
    if state['phase'] == 'type':
        shown, dim = _typed(lines, state['typed']), -1
    elif state['phase'] == 'hold':
        shown, dim = lines, -1
    else:
        gone = int((now - state['since']) / DECAY_ROW_S)
        shown, dim = lines[gone:], 0
    for i, row in enumerate(shown):
        for style, text in row:
            page.append(text, style='frame' if i == dim else style)
        if i < len(shown) - 1:
            page.append('\n')
    if int(now * BLINK_HZ * 2) % 2 == 0 and state['phase'] != 'decay':
        page.append(CURSOR, style='value')
    return page


def _cached_cut(identity, width, box_rows, note=None, preload=None):
    measured = suites_measured() if identity is not None else None
    from coaxial.devices import versions
    key = (repr(identity), width, box_rows, note, repr(preload), measured, tuple(versions.nodes()))
    got = _CUT_CACHE.get(key)
    if got is None:
        if len(_CUT_CACHE) >= 8:
            _CUT_CACHE.pop(next(iter(_CUT_CACHE)), None)
        got = _CUT_CACHE[key] = inquiries(pages(identity, width, note, preload), box_rows)
    return got


def draw(state, identity, width, rows, now=None, note=None, preload=None):
    """One frame of the readout for a box `width` cells wide with `rows`
    rows inside it, stepping `state` on the way.
    """
    now = time.monotonic() if now is None else now
    if state.get('preloaded'):
        preload = None
    box_rows = max(1, rows - 1)
    cut = _cached_cut(identity, width, box_rows, note, preload)
    step(state, now, len(cut), cut[state['page'] % len(cut)][1])
    ahead = sum(1 for title, _rows in cut if title == 'PRELOAD')
    if ahead and state['page'] >= ahead:
        state['preloaded'] = True
        state['page'] -= ahead
        cut = _cached_cut(identity, width, box_rows, note)
    return frame(state, cut[state['page'] % len(cut)], len(cut), now, width)
