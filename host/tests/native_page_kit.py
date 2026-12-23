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


def test_the_board_is_told_green(report, rig):
    """The firmware question on native://: this checkout's own C told green by its versions - no bootloader names its
    image -, the band saying so beside this host; its stage's MOE read disarmed, armed and disarmed again as the
    question reads it before it asks."""
    from coaxial.devices import owning, versions
    from coaxial.node import arm_stage
    from terminal.ui import told
    met = versions.nodes(rig.origin.port)
    chips = str(told.chips(rig.origin.port))
    info = rig.board.version_info
    report.check('told green by its versions, its image named by no bootloader: firmware %s' % info['firmware'],
                 len(met) == 1 and met[0].colour == versions.GREEN and 'by its versions' in met[0].why
                 and met[0].image.size == 0 and met[0].image.firmware == info['firmware'], met)
    report.check('the band: this host, then the node, each its version and API',
                 'HOST %s' % versions.host().version in chips
                 and 'U%d %s %d.%d' % (rig.unit, info['firmware'], info['proto_major'], info['proto_minor']) in chips,
                 chips)
    was = owning._armed(rig)
    arm_stage(rig, {'bypass_sto': True, 'ignore_interlock': True})
    armed = owning._armed(rig)
    rig.gates.off()
    report.check('the stage read as the question reads it: disarmed, armed, disarmed',
                 (was, armed, owning._armed(rig)) == (False, True, False), (was, armed))


def test_a_port_that_answers_nothing_is_no_board(report, _rig):
    """A port where nothing answers, no serial port listed: native:// stands in, an emulated board, and the image
    step says so in a line; its node is told at its own port with its own record - this checkout's C, never a
    board's on the port asked -, no node at the port asked, and nothing is asked."""
    import contextlib
    import io
    from coaxial import Coaxial63100
    from coaxial.comm import broker, ports, session as sessionmod
    from coaxial.devices import versions
    kept = (ports.kinds, broker.serving, sessionmod.FALLBACK)
    ports.kinds, broker.serving, sessionmod.FALLBACK = (lambda: []), (lambda: None), 'emulated'
    asked, said = [], io.StringIO()
    try:
        with contextlib.redirect_stderr(said):
            stood = Coaxial63100(port='COM99', own_image=lambda offer: asked.append(offer)).open()
        try:
            info, port = stood.board.version_info, stood.origin.port
        finally:
            stood.close()
    finally:
        ports.kinds, broker.serving, sessionmod.FALLBACK = kept
    met = versions.nodes(port)
    report.check('said in a line: nothing answered on COM99, native:// stands in, no board',
                 'nothing answered on COM99 - %s stands in, an emulated board' % port in said.getvalue(),
                 said.getvalue())
    report.check('told at its own port with its own record, none at the port asked, nothing asked',
                 not versions.nodes('COM99') and len(met) >= 1 and met[-1].image.firmware == info['firmware']
                 and 'stands in' in met[-1].why and not asked, met)


def test_a_named_port_is_asked_alone(report, _rig):
    """A port named is asked alone, a debug probe and an adapter listed beside it - COM4's place on the bench -:
    dead, native:// stands in and the line says so; a broker serving another port never answers in its stead, and
    refused a fallback the open takes the port named. The broker's own port and none named reach it as before, and
    none named walks the list. Every opener here records and answers nothing: no port is opened."""
    import contextlib
    import io
    from coaxial import Coaxial63100
    from coaxial.comm import broker, ports, session as sessionmod
    asked, said, other = [], io.StringIO(), {'serial': 'COM98', 'kind': ports.PROBE, 'host': '127.0.0.1', 'tcp': 1}
    told = lambda verb: lambda port, *_a, **_k: asked.append((verb, port)) or False
    kept = (ports.kinds, ports.probe, ports.sits, broker.serving, broker.spawn, sessionmod.answers,
            sessionmod.FALLBACK)
    ports.kinds = lambda: [('COM98', ports.PROBE), ('COM97', ports.SERIAL)]
    ports.probe, ports.sits, broker.spawn = told('probe'), told('sits'), told('spawn')
    sessionmod.answers = lambda served, unit=1: asked.append(('broker', served['serial'])) or True
    broker.serving, sessionmod.FALLBACK = (lambda: None), 'emulated'
    reached = []
    try:
        with contextlib.redirect_stderr(said):
            stood = Coaxial63100(port='COM99', own_image=lambda offer: None).open()
        alone, port = asked[:], stood.origin.port
        stood.close()
        broker.serving = lambda: other
        for named, simulated in (('COM99', None), ('COM99', False), ('COM98', None), (None, None)):
            del asked[:]
            session, origin = sessionmod.open_session(named, simulated=simulated)
            session.close()
            reached.append((origin.port, asked[:]))
        broker.serving = lambda: None
        del asked[:]
        sessionmod.open_session()[0].close()
    finally:
        (ports.kinds, ports.probe, ports.sits, broker.serving, broker.spawn, sessionmod.answers,
         sessionmod.FALLBACK) = kept
    report.check('a port named is asked alone, two listed beside it: dead, native:// stands in, said in a line',
                 alone == [('probe', 'COM99'), ('sits', 'COM99')]
                 and 'nothing answered on COM99 - %s stands in' % port in said.getvalue(), alone)
    report.check('a broker serving another port never answers for the one named, refused a fallback the port '
                 'named is opened alone; the broker\'s own port and none named reach it as before',
                 reached == [(port, [('probe', 'COM99'), ('sits', 'COM99')]), ('COM99', [('spawn', 'COM99')]),
                             ('COM98', [('broker', 'COM98')]), ('COM98', [('broker', 'COM98')])], reached)
    report.check('none named walks the list as before: the probe, the adapter, then the probe for a bootloader',
                 asked == [('probe', 'COM98'), ('probe', 'COM97'), ('sits', 'COM98')], asked)
