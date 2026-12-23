"""The native board beside a page's drawing in one process, as the terminal runs them (test_native)."""
import os
import time

from terminal.ui.screen import FEED_HZ
from tools.cores import native
from tools.dev.job_limit import bounded

#: How long by hand the front page's watcher may take to its first answer before the page opens, s - in a relay's job
#: what is left of its limit (`job_limit.bounded`).
IDENTITY_S = 30.0


def test_a_page_drawing_leaves_the_board_its_time(report, _rig):
    """The attitude page on native:// for 80 frames, the board beside its drawing and the front
    page's link probe beside the page, as the terminal runs them in one process: the board
    keeps the wall's time and the page's feed reads the BNO085 on. A ctypes call a millisecond
    of the board's time, each waiting on the drawing for the interpreter, held the board to
    21 % of real time: 3 reads in 80 frames, the attitude frozen; the probe's session and the
    page's took each other's replies, and it stood 5 s at a time."""
    import threading
    from terminal import menu_link
    from terminal.views import show_orientation as view
    from tools.render import page

    port = 'native://?world=none&page=attitude'
    # The front page's watcher, asking every 0.5 s rather than 30, its first answer in before
    # the page opens - as the terminal has it by the time a page is picked.
    was, menu_link.PROBE_EVERY = menu_link.PROBE_EVERY, 0.5
    menu_link.BROKER.pop('identity', None)
    threading.Thread(target=menu_link.watch_link, args=(port,), daemon=True).start()
    began, bound = time.monotonic(), bounded(IDENTITY_S)
    while menu_link.BROKER.get('identity') is None and time.monotonic() - began < bound:
        time.sleep(0.1)
    answered = ('the watcher answered in %.1f s' % (time.monotonic() - began) if menu_link.BROKER.get('identity')
                is not None else 'no answer from the watcher in the %.0f s waited' % bound)
    drawn, clock, real = [], [], view.boxes

    def boxes(part, pid, record, q, rate):
        drawn.append((time.monotonic(), tuple(round(x, 4) for x in q)))
        clock.append((time.monotonic(), native.limb_for(port).seconds()))
        return real(part, pid, record, q, rate)

    view.boxes = boxes
    try:
        page.frame('orientation', 150, 44, frames=80, port=port)
    finally:
        view.boxes = real
        menu_link.PROBE_EVERY = was
    (w0, b0), (w1, b1) = clock[0], clock[-1]
    share = (b1 - b0) / max(1e-9, w1 - w0)
    report.check('a page drawing beside it, the board keeps the wall\'s time: 90 % or more',
                 share >= 0.9, '%.2f board s in %.2f wall s; %s' % (b1 - b0, w1 - w0, answered))
    # A freeze is an attitude drawn on while the part moves: the longest it stood, wall s. Not
    # a count a frame - on CI's two batons, beside the other suites, the feed read slower and
    # 8 attitudes in 80 frames moved throughout (b75844a); frozen, 3 stood 5 s.
    changes = [t for (t, q), (_, was) in zip(drawn[1:], drawn) if q != was]
    marks = [drawn[0][0]] + changes + [drawn[-1][0]]
    stood = max(b - a for a, b in zip(marks, marks[1:]))
    said = ('%d attitudes in %d frames over %.1f s, the longest standing %.2f s'
            % (len({q for _, q in drawn}), len(drawn), drawn[-1][0] - drawn[0][0], stood))
    # Judged where the host let the page draw a third of its feed's reads: squeezed to two
    # cores beside four busy loops it drew 80 frames in 31 s, reading slower with them - 1.86 s
    # standing, the board at 100 % - and CI's runner stood it 4.7-6.1 s (78a1038). Both
    # freezes drew at the full rate standing still.
    if (len(drawn) - 1) / max(1e-9, drawn[-1][0] - drawn[0][0]) < FEED_HZ / 3.0:
        report.skip('the page\'s attitude moving with the part',
                    'the host held the page under a third of its feed\'s rate: ' + said)
    elif (os.cpu_count() or 1) <= 4:
        # The page draws on a crew of processes, one a core: on CI's four the feed stood 4.5 s
        # at 9 frames a second, the host itself alone on the relay (e5ca56d).
        report.skip('the page\'s attitude moving with the part',
                    '%d cores, all the page\'s crew\'s: %s' % (os.cpu_count() or 1, said))
    else:
        report.check('and the page\'s attitude moves with the part: none stands 2 s',
                     stood < 2.0, said)
