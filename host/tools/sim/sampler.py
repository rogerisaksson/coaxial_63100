"""A thread's stack sampled from one beside it, while its samples are kept (`pace.py --profile`)."""
import collections
import sys
import threading
import time

#: The sampler's period, s, and its look while nothing is kept, s.
SAMPLE_S, IDLE_S = 0.0005, 0.05
#: The interpreter's threads change over this many times a sample, while samples are kept.
SWITCHED_X = 5.0


def _named(frame):
    code = frame.f_code
    path = code.co_filename.replace('\\', '/')
    return '%s:%s' % ('/'.join(path.split('/')[-2:]), code.co_name)


def sampled(fn, kept, heard):
    """fn() run while a thread samples this thread's stack every SAMPLE_S where `kept()` holds, each stack (outermost
    last) told `heard`: (its result, {function: own samples}, {function: samples it was on the stack}, samples).
    Where `kept()` does not hold the sampler looks every IDLE_S and the interpreter's threads change over as they
    did: a laying sampled at SAMPLE_S and thrown away, its builders' threads changing over SWITCHED_X times a
    sample, ran past 150 s for 8 on a busy desk."""
    own: collections.Counter = collections.Counter()
    inclusive: collections.Counter = collections.Counter()
    main, done, count, switch = threading.get_ident(), threading.Event(), [0], sys.getswitchinterval()

    def sample():
        # a sleep's own clock: an Event's wait rounds up to the system's tick (15.6 ms on Windows), a sample 18 ms
        while not done.is_set():
            keeps = kept()
            sys.setswitchinterval(SAMPLE_S / SWITCHED_X if keeps else switch)
            time.sleep(SAMPLE_S if keeps else IDLE_S)
            # The one deviation docs/TYPED.md holds: no public read of another thread's stack keeps a sample cheap.
            frame = sys._current_frames().get(main)  # pyright: ignore[reportPrivateUsage]
            if frame is None or not keeps:
                continue
            count[0] += 1
            stack = []
            own[_named(frame)] += 1
            while frame is not None:
                stack.append(_named(frame))
                frame = frame.f_back
            inclusive.update(set(stack))
            heard(stack)
    sampler = threading.Thread(target=sample, daemon=True)
    sampler.start()
    try:
        got = fn()
    finally:
        done.set()
        sampler.join()
        sys.setswitchinterval(switch)
    return got, own, inclusive, count[0]
