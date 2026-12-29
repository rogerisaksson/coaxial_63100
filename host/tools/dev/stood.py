"""A program on a terminal as a wait on it comes to nothing: its end, its screen, its threads.

    told(run, lines)    # 'the program ended with 3; on the screen: ...', or '...; at threading:369 wait < page:12 run | ...'

`run` a `typed_at.Typed`, `lines` its screen's as the wait ended. A program still running is made to say its threads'
stacks (`probed.say`: Python's faulthandler, on in its environment) and ends by it: what it stood at is told once.
"""
import os
import re

from tools.dev import probed

#: The characters told of the screen, and of the threads; the innermost frames of a thread; how long a program made to
#: say its stacks may take to, s.
SCREEN, THREADS, FRAMES, SAID_S = 600, 1600, 5, 5.0
#: A frame as faulthandler says it: its file, its line, its function; what it opens a thread's with.
FRAME, THREAD = re.compile(r'File "([^"]*)", line (\d+) in (\w+|<\w+>)'), re.compile(r'(?:Current thread|Thread) 0x[0-9a-f]+')


def _threads(run):
    """Each thread of the program's interpreters, its innermost frames told as they say them on the terminal: the program's
    own before the ones that wait for it."""
    had = len(run.wrote)
    for each in reversed(probed.tree(run.pid) if run.pid else ()):
        if probed.interpreter(each):
            probed.say(each)
    run.ended(SAID_S)
    said = [[(os.path.splitext(re.split(r'[\\/]', at)[-1])[0], line, name) for at, line, name in FRAME.findall(text)]
            for text in THREAD.split(run.shown(had))[1:]]
    return ' | '.join(' < '.join('%s:%s %s' % frame for frame in frames[:FRAMES]) for frames in said if frames)


def told(run, lines):
    """How the program on `run` stands: its exit code where it has ended, the last of its screen's `lines`, else its threads
    beside."""
    code = run.ended(0)
    screen = 'on the screen: ' + ' / '.join(line.strip() for line in lines if line.strip())[-SCREEN:]
    if code is not None:
        return 'the program ended with %s; %s' % (code, screen)
    return '%s; at %s' % (screen, _threads(run)[:THREADS] or 'what it will not say')
