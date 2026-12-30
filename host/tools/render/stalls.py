#!/usr/bin/env python3
"""The terminal's frame stalls past STALL_S from its log, by day, session and where the page stood.

    python tools/render/stalls.py                    # the user's terminal sessions (terminal/__main__.py)
    python tools/render/stalls.py --all              # every page and suite that wrote one
    python tools/render/stalls.py --since YYYY-MM-DD --frames 6

A page in a console has every thread's stack said once a frame passes STALL_S (`terminal.ui.frame_watch`); each
run that opens a console writes its header first, its time and command line. A stall is read as the header
before it and the stack of the thread in `run_view` - the page's own -, its innermost `--frames` frames named
(folder/file:line:function); stalls alike in those are counted together.
"""
import argparse
import collections
import os
import re
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: A run's header in the log; a stall's dump's first line; a frame of a dump.
HEADER = re.compile(r'^(\d{4}-\d\d-\d\d) (\d\d:\d\d:\d\d) (.*)$')
TIMEOUT = 'Timeout ('
FRAME = re.compile(r'File "([^"]+)", line (\d+) in (\S+)')
#: What names the user's own terminal in a header's command line.
TERMINAL = ('terminal\\__main__.py', 'terminal/__main__.py', '-m terminal')
#: The page's own thread is the one whose stack holds this.
PAGE_LOOP = 'run_view'


def _named(path, line, function):
    return '%s:%s:%s' % ('/'.join(path.replace('\\', '/').split('/')[-2:]), line, function)


def read(text):
    """[(day, time, command, [the page thread's frames, innermost first])] of the log's `text`; a stall whose
    dump holds no page thread has none."""
    stalls, header, lines, i = [], (None, None, ''), text.splitlines(), 0
    while i < len(lines):
        head = HEADER.match(lines[i])
        if head:
            header, i = head.groups(), i + 1
            continue
        if not lines[i].startswith(TIMEOUT):
            i += 1
            continue
        threads, i = [], i + 1
        while i < len(lines) and not lines[i].startswith(TIMEOUT) and not HEADER.match(lines[i]):
            opens = lines[i].startswith(('Thread 0x', 'Current thread'))
            got = None if opens else FRAME.search(lines[i])
            if opens:
                threads.append([])
            elif got and threads:
                threads[-1].append(_named(*got.groups()))
            i += 1
        page = next((t for t in threads if any(PAGE_LOOP in f for f in t)), None)
        stalls.append(header + (page,))
    return stalls


def told(stalls, everyone=False, since='', frames=4, listed=12):
    """The lines of `stalls` (`read`'s): the user's terminal sessions' alone unless `everyone`, from day `since`."""
    kept = [s for s in stalls if (everyone or any(t in s[2] for t in TERMINAL)) and (s[0] or '') >= since]
    out = ['stalls %d of %d in the log%s' % (len(kept), len(stalls), '' if everyone else ", the user's terminal's")]
    out.append('by day: %s' % ', '.join('%s %d' % kv for kv in sorted(collections.Counter(s[0] for s in kept).items())))
    places = collections.Counter(' < '.join(s[3][:frames]) if s[3] else '(no page thread)' for s in kept)
    for place, n in places.most_common(listed):
        out.append('%4d  %s' % (n, place))
    return out


def main(argv=None):
    from terminal.ui import frame_watch
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--all', action='store_true', help='every run that wrote one, not the terminal sessions alone')
    p.add_argument('--since', default='', help='from this day on, YYYY-MM-DD')
    p.add_argument('--frames', type=int, default=4, help="the page thread's innermost frames a stall is named by")
    p.add_argument('--log', default=frame_watch.STALL_LOG)
    args = p.parse_args(argv)
    if not os.path.exists(args.log):
        print('no stall log at %s: no frame has passed %.1f s' % (args.log, frame_watch.STALL_S))
        return 0
    with open(args.log, encoding='utf-8', errors='replace') as f:
        stalls = read(f.read())
    for line in told(stalls, args.all, args.since, args.frames):
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
