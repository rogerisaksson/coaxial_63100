"""What a page's looks on xterm.js hold against it (`xterm_read.read`'s).

    judged(seen)               # [] where xterm.js shows the page whole
    judged(seen, said=lines)   # the lines the pages said once they left, under the shell's own

Each look (OPENED) held against what a whole terminal shows: the alternate screen taken and given back, every cell the
frame's (none stale, none erased in a ground the frame does not mean), every glyph the cells the page counts for it,
Braille drawn, the window filled, the keys' and the mouse's modes given back, the shell's screen and its scrollback as
the page found them.
"""
import os

from tools.dev.fresh import SIZE

WINDOWS = os.name == 'nt'
#: The window dragged to, cells, smaller than SIZE and then larger.
RESIZED, GROWN = (120, 36), (160, 50)
#: The looks while the page stands open: opened, its window dragged smaller, larger and back as it opened - left at
#: the size the shell's screen was found at: a pseudoconsole repaints that screen as its own window stands, and after
#: one dragged larger it stood 6 lines off where xterm.js's did, the page writing nothing on it -, switched to another
#: page and back.
OPENED = ('open', 'resized', 'grown', 'restored', 'switched', 'back')
#: The windows of the looks dragged to.
DRAGGED = (('resized', RESIZED), ('grown', GROWN), ('restored', SIZE))
#: The shell's prompt the page's command is typed at, and the command.
PROMPT, TYPED = '$ ', 'python -m terminal'
#: The glyph xterm.js puts for bytes that are no character; Braille's first and last.
NO_CHARACTER, BRAILLE = '\ufffd', ('\u2801', '\u28ff')
#: The lines told of a screen left otherwise than it was found.
UNLIKE = 8
#: What each count of a frame held against the screen tells (`xterm_js.Xterm.held`).
HELD = (('stale', 'cells shown that the frame does not draw'),
        ('erased', 'blank cells in a ground the frame does not mean'),
        ('looks', 'glyphs in a look the frame does not mean'))


def _drawn(look, screen):
    """What the screen `screen` of the look `look` holds against the page while it is shown."""
    from rich.cells import cell_len
    text = ''.join(screen['lines'])
    faults = [] if screen['buffer'] == 'alternate' else ['%s: on the %s screen, not the alternate' % (look, screen['buffer'])]
    faults += ['%s: the cursor shown' % look] if screen['modes']['showCursor'] else []
    faults += ['%s: bytes that are no character drawn' % look] if NO_CHARACTER in text else []
    faults += [] if any(BRAILLE[0] <= glyph <= BRAILLE[1] for glyph in text) else ['%s: no Braille drawn' % look]
    wide = sorted('%s U+%04X: %d cells, %d counted' % (glyph, ord(glyph[0]), cells, cell_len(glyph))
                  for glyph, cells in screen['widths'].items() if cells != cell_len(glyph))
    return faults + ['%s: %d glyphs wider or narrower than counted: %s' % (look, len(wide), '; '.join(wide[:4]))] * bool(wide)


def _whole(look, held):
    """What the frame held against the screen of `look` (`xterm_js.Xterm.held`) holds against the page."""
    if held is None:
        return ['%s: no frame written whole to hold the screen to' % look]
    faults = [] if held['size'] == held['window'] else [
        '%s: a frame of %d by %d in a window of %d by %d' % (look, *held['size'], *held['window'])]
    for kind, words in HELD:
        count, told = held[kind]
        faults += ['%s: %d %s (column,row shown for meant): %s' % (look, count, words, '; '.join(told))] * bool(count)
    return faults


def _found_again(found, left, said=()):
    """What the normal screen after the page left holds against the one the page found, `said` under its lines - the
    red lines the pages said on the tube's screen, a closing's and a page's own (`reds.said_again`) -: its lines - in
    the window and its scrollback - and the cursor's place among them."""
    was, now = found['normal'], left['normal']
    lines, cursor = was['lines'] + list(said), [was['cursor'][0], was['cursor'][1] + len(said)]
    faults = []
    if now['lines'] != lines:
        first = next((k for k, (a, b) in enumerate(zip(now['lines'], lines)) if a != b),
                     min(len(now['lines']), len(lines)))
        shown = '\n'.join(now['lines'][first:first + UNLIKE]) or '(none)'
        meant = lines[first] if first < len(lines) else '(none)'
        faults.append('left: the normal screen not the one the page found: %d lines for %d, the first unlike at %d: '
                      '%r for %r' % (len(now['lines']), len(lines), first, shown, meant[:60]))
    return faults + ([] if now['cursor'] == cursor else ['left: the cursor at %s for %s' % (now['cursor'], cursor)])


def _given_back(screen):
    """What the screen after the page left holds against it: a mode of the terminal's not given back."""
    modes, kitty = screen['modes'], screen['kitty']
    faults = [] if screen['buffer'] == 'normal' else ['left: on the %s screen still' % screen['buffer']]
    faults += [] if modes['showCursor'] else ['left: the cursor hidden still']
    faults += [] if modes['mouseTrackingMode'] == 'none' else ['left: the mouse reported still (%s)' % modes['mouseTrackingMode']]
    faults += ['left: pastes bracketed still'] if modes['bracketedPasteMode'] else []
    faults += ['left: a synchronized update open'] if modes['synchronizedOutputMode'] else []
    if not WINDOWS:                     # a pseudoconsole asks for the focus itself, and keeps it asked
        faults += ['left: the focus reported still'] if modes['sendFocusMode'] else []
        faults += [] if not (kitty['flags'] or kitty['mainStack']) else ['left: the kitty protocol pushed still (%s)' % kitty]
    return faults


def _ran(seen):
    """What the run `seen` holds against the page: its exit, its frames' updates, the shell's screen it found looked at
    before it opened."""
    faults = [] if seen['exit'] == 0 else ['the page left with %s' % seen['exit']]
    faults += [] if seen['begun'] == seen['ended'] else ['%d synchronized updates begun, %d ended' % (seen['begun'], seen['ended'])]
    found = seen['found']
    return faults + ([] if found['buffer'] == 'normal' and found['normal']['lines'][-1:] == [PROMPT + TYPED] else [
        "found: the shell's screen not seen before the page opened (%s)" % found['buffer']])


def _shown(seen):
    """What the looks while the page stood open (OPENED) hold against it: each drawn whole and held to its frame, each
    window dragged to filled."""
    faults = []
    for look in (look for look in OPENED if look in seen):
        faults += _drawn(look, seen[look]) + _whole(look, seen[look + ' held'])
    for look, size in DRAGGED:
        faults += [] if seen[look]['lines'][-1].strip() else ['%s: the last row of %d by %d empty' % (look, *size)]
        faults += [] if seen[look]['edge'] else ['%s: no row reaches the last column of %d by %d' % (look, *size)]
    return faults


def _keyed(seen):
    """What the open page's keys hold against it off Windows - whose keys come as its console's records, the
    protocol never asked: the kitty protocol pushed, the focus reported."""
    if WINDOWS:
        return []
    from terminal.ui import kitty
    told = seen['open']['kitty']['flags']
    faults = [] if told == kitty.FLAGS else ['open: the kitty protocol at %d, %d pushed' % (told, kitty.FLAGS)]
    return faults + ([] if seen['open']['modes']['sendFocusMode'] else ['open: the focus not reported'])


def judged(seen, said=()):
    """What `seen` (`read`) holds against the page: [] where xterm.js shows it whole, the shell's screen given back as
    found with `said` under its lines (`_found_again`); where a wait on it came to nothing, that alone."""
    if 'stood' in seen:
        return [seen['stood']]
    return (_ran(seen) + _shown(seen) + _keyed(seen) + _given_back(seen['left'])
            + _found_again(seen['found'], seen['left'], said))
