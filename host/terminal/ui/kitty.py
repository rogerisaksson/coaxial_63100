"""The kitty keyboard protocol on a POSIX terminal: keys pressed, repeated and let go.

A tty sends a key's text alone: a key held is its autorepeat, its release never told, so a view held W/A/S/D by
how lately each was typed (`console_reads.HOLD_WINDOW_S`). A terminal that speaks the protocol (VS Code 1.109's
xterm.js, kitty, WezTerm, foot, iTerm2, Ghostty) tells each press and release; one that does not ignores the
push, and its keys come as they always did. `decoded` turns the protocol's sequences back into the bytes the
reader knows, and tells the held keys' presses and releases and the window's focus apart.

    out, events, focus, interrupt = decoded(text)   # legacy text; [(key, down)]; True/False/None; Ctrl+C
"""
import re

#: The enhancements asked for: disambiguate (1), event types (2), alternate keys (4) and every key an escape code
#: (8) - a letter's release is told only with the last.
FLAGS = 1 | 2 | 4 | 8
PUSH, POP = '\x1b[>%du' % FLAGS, '\x1b[<u'
#: Focus reports (DEC 1004): a window left lets go of every key held in it, their releases sent elsewhere.
FOCUS_ON, FOCUS_OFF = '\x1b[?1004h', '\x1b[?1004l'
#: A key: CSI code[:shifted[:base]] [; mods[:event] [; text]] u; a functional key's letter or tilde form with an
#: event type; the focus reports.
SEQ = re.compile(r'\x1b\[(?:(\d+)(?::(\d*))?(?::\d*)?(?:;(\d*)(?::(\d))?)?(?:;[\d:]*)?u'
                 r'|(\d+);(\d+):(\d)([~ABCDEFHPQS])|([IO]))')
PRESS, REPEAT, RELEASE = 1, 2, 3
SHIFT, CTRL = 1, 4
#: The keys a view holds (`console.Keys.held`): the letters and space by their code, either shift by its own.
HELD = {119: 'w', 97: 'a', 115: 's', 100: 'd', 113: 'q', 101: 'e', 32: ' ', 57441: 'shift', 57447: 'shift'}
#: The codes the protocol sends for keys a tty sends as a control byte.
LEGACY = {13: '\r', 9: '\t', 127: '\x7f', 27: '\x1b'}
#: The protocol's functional keys - modifiers, lock keys, keypad and media - from here up: no text.
FUNCTIONAL = 57344
#: A letter form as the reader knows it: the arrows and Home/End by CSI, F1-F4 by SS3.
LETTER = {'A': '\x1b[A', 'B': '\x1b[B', 'C': '\x1b[C', 'D': '\x1b[D', 'H': '\x1b[H', 'F': '\x1b[F',
          'E': '', 'P': '\x1bOP', 'Q': '\x1bOQ', 'R': '\x1bOR', 'S': '\x1bOS'}


def _text(code, shifted, mods):
    """The text a pressed key types as a tty sends it: a control key's byte, Ctrl+letter its control character,
    a shifted key its shifted code; none for a functional key."""
    if code in LEGACY:
        return LEGACY[code]
    if code >= FUNCTIONAL:
        return ''
    ch = chr(shifted) if (mods & SHIFT and shifted) else chr(code)
    ch = ch.upper() if mods & SHIFT and not shifted else ch
    return chr(ord(ch.lower()) & 0x1F) if mods & CTRL and ch.isalpha() else ch


def _typed_key(m, events, interrupt, out):
    """A key told by its code: held or let go, and what it types; whether Ctrl+C was pressed so far."""
    code, mods = int(m.group(1)), int(m.group(3) or 1) - 1
    event = int(m.group(4) or PRESS)
    if code in HELD:
        events.append((HELD[code], event != RELEASE))
    if event == RELEASE:
        return interrupt
    typed = _text(code, int(m.group(2) or 0), mods)
    interrupt = interrupt or typed == '\x03'
    out.append('' if typed == '\x03' else typed)
    return interrupt
    return interrupt


def decoded(text):
    """`text` read off the terminal: (the text with each of the protocol's sequences as a tty would have sent it -
    a release none -, [(held key, pressed)] in order, the window's focus last told or None, whether Ctrl+C was
    pressed: a tty's line discipline raised SIGINT for it, the protocol sends it as a key)."""
    out, events, focus, interrupt, at = [], [], None, False, 0
    for m in SEQ.finditer(text):
        out.append(text[at:m.start()])
        at = m.end()
        if m.group(9):
            focus = m.group(9) == 'I'
            continue
        if m.group(1) is not None:
            interrupt = _typed_key(m, events, interrupt, out)
            continue
        if int(m.group(7)) != RELEASE:
            form = m.group(8)
            out.append('\x1b[%s~' % m.group(5) if form == '~' else LETTER[form])
    out.append(text[at:])
    return ''.join(out), events, focus, interrupt
