"""The robot's fake camera (`machine.eyes.camera`). A look round on its frames - the renderer's parallax (`sight.Eyes.shot`) -
telling the room's furniture where it stands; the robot's map apart telling the things its map here does, a look later;
on its loop under `physics.SIGHT` its things its map's (`vision.LOOKS`); and what its eyes take things for
(`machine.eyes.classes`): a house's things by their boxes, its registry's slots keeping it, its picture past its map."""
import math
import sys

import numpy as np

from tools.dev.focus import chosen
from tools.dev.job_limit import bounded
from gynoid_kit import Report
import sight_opengl_kit
from test_sight import LOOKS, head, nearest, _room, stood, told_as
from timed_kit import typical

#: A box upright: (kind, centre, half sizes, turn, its slot or the robot's eyes' id, whether seen clear over it).
UP = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
#: The robot's page's frames timed one by one (`test_the_robots_page_keeps_its_pace`), and the frames a batch holds
#: whose median is its typical frame where the host let it run (`timed_kit.typical`): five batches. Twenty frames'
#: median held to the quarter frame went with the host's load.
FRAMES, FRAMES_BATCH = 200, 40
#: How long by hand an Aside's close may take to say its end - a send's to raise -, to close its pipe, a send to hold its
#: lock and the close to return, s - in a relay's job what is left of its limit (`job_limit.bounded`).
HEARD_S, PIPE_S, LOCKED_S, CLOSED_S = 5.0, 2.0, 20.0, 20.0
#: The room's furniture the fake camera's look round tells, (name, what it affords); its checks.
TOLD = (('chair', 'chair'), ('table', 'seat'), ('bed', 'bed'))
WITHIN = 'the %s is told a %s within 0.3 m of where it stands'
APART = "the robot's camera apart tells the things its map here does, a look later"
BY_CLASS = "the robot's map tells its things by class, none by material; its picture names the floor"


def _box(kind, centre, half, clear=1.0, slot=0):
    return (kind, centre, half, UP, slot, clear)


def test_the_robots_fake_camera_tells_the_room(report):
    """Looked round on the robot's stereo's frames: the chair a seat with a back, the table a seat, the bed a bed
    within 0.3 m of where they stand; its camera apart (`camera.Camera`) tells the things its map here does; its
    things told by class, none by material, its picture the floor under its map's (`classes`, `sight.Keep.hulls`).
    Where the eyes draw few frames (`sight_opengl_kit.few_frames`) skipped: the lodge's deck and the robot's loop
    draw and tell them there."""
    from machine.eyes import camera, classes, sight, wholes
    from machine.world import room
    if sight_opengl_kit.few_frames(report, *(WITHIN % t for t in TOLD), APART, BY_CLASS):
        return
    body, world = _room()
    cam = None
    try:
        eyes, keep, cam = sight.Eyes(world), sight.Keep(), camera.Camera(world)
        for k in range(LOOKS + 1):
            stood(world, math.tau * min(k, LOOKS - 1) / LOOKS)
            if k < LOOKS:
                keep.took(*eyes.stereo(world, head(world)))
            cam.look(world, k * sight.LOOK_S, head(world))
        here = sight.told(keep)
        for (name, affords), at in zip(TOLD, (room.CHAIR_AT, room.TABLE_AT, room.BED_AT)):
            found = nearest(here, affords, at)
            report.check(WITHIN % (name, affords),
                         found is not None and found[0] < 0.3,
                         '%.2f m off' % found[0] if found else 'not told; ' + told_as(here, at))
        laid = lambda things: [(t[0], np.round(t[1], 9).tolist(), np.round(t[2], 9).tolist()) for t in things]
        report.check(APART,
                     cam.looks == keep.map.looks and laid(cam.told()) == laid(here),
                     '%d looks apart, %d here; %d things apart, %d here' % (cam.looks, keep.map.looks, len(cam.told()), len(here)))
        materials = {look for look, told in classes.LOOKED.items() if told is None}
        named, shown = {n for n in wholes.named(here) if n}, {k for k, _i, _h in keep.hulls()}
        report.check(BY_CLASS,
                     bool(named) and not named & materials and 'floor' in shown and not shown & materials,
                     '%s; picture %s' % (sorted(named), sorted(shown)))
    finally:
        if cam is not None:
            cam.close()
        body.close()


def test_the_lodge_told_as_a_house(report):
    """The lodge's own boxes (`world.props()`, the robot's eyes' stand-in) told as a house (`classes.of`):
    its walls, windows, door, railing, roof, veranda, terrace, stairs, loft, chairs, table, bed, lamp and
    switch, none by material; the lot a cabin (`wholes.buildings`)."""
    from machine.eyes import classes, wholes
    body, world = _room()
    try:
        world._mj.mj_forward(world.model, world.data)
        props = world.props()
        told, built = set(classes.of(*classes.stacked(props))[0]), [b[0] for b in wholes.buildings(props)]
    finally:
        body.close()
    house = {'wall', 'window', 'door', 'railing', 'roof', 'veranda', 'terrace', 'stairs', 'platform', 'chair', 'table',
             'bed', 'lamp', 'switch'}
    materials = {look for look, kind in classes.LOOKED.items() if kind is None}
    report.check('the lodge told as a house, none of it by material, the lot a cabin',
                 house <= told and not told & materials and built == ['cabin'], '%s; %s' % (', '.join(sorted(told)), built))


#: A cabin of boxes and what lies about it, each as the robot's eyes should take it: four timber walls, the front's a
#: window and a door in it, a roof, its floor; outside, a veranda along its front, a stone terrace by it, a rail, a stair
#: down off the veranda and the ground under.
CABIN = (('wall', _box('timber', (0.0, 1.2, 0.0), (3.0, 1.2, 0.05), 0.0)),
         ('wall', _box('timber', (-3.0, 1.2, 2.0), (0.05, 1.2, 2.0), 0.0)),
         ('wall', _box('timber', (3.0, 1.2, 2.0), (0.05, 1.2, 2.0), 0.0)),
         ('wall', _box('timber', (-2.25, 1.2, 4.0), (0.75, 1.2, 0.05), 0.0)),
         ('window', _box('glass', (-1.0, 1.2, 4.0), (0.5, 1.2, 0.01), 0.0)),
         ('door', _box('door', (0.0, 1.0, 4.0), (0.45, 1.0, 0.02), 0.0)),
         ('wall', _box('timber', (1.75, 1.2, 4.0), (1.25, 1.2, 0.05), 0.0)),
         ('roof', _box('roof', (0.0, 2.6, 2.0), (3.4, 0.08, 2.4))),
         ('floor', _box('wood', (0.0, -0.03, 2.0), (2.9, 0.03, 1.9))),
         ('veranda', _box('wood', (0.0, -0.03, 5.0), (3.0, 0.03, 0.95))),
         ('terrace', _box('stone', (-3.8, 0.1, 5.0), (0.7, 0.1, 0.95))),
         ('railing', _box('rail', (1.5, 1.0, 5.95), (1.5, 0.03, 0.03))),
         ('stairs', _box('wood', (-0.5, -0.17, 6.1), (0.5, 0.02, 0.15))),
         ('stairs', _box('wood', (-0.5, -0.32, 6.4), (0.5, 0.02, 0.15))),
         ('stairs', _box('wood', (-0.5, -0.47, 6.7), (0.5, 0.02, 0.15))),
         ('ground', _box('stone', (0.0, -0.63, 8.5), (3.0, 0.03, 1.65))))


def test_a_cabin_told_from_outside(report):
    """A cabin and what lies about it, each from its box (CABIN, `classes.of`), the lot one cabin (`wholes.buildings`);
    the robot's vision's panel names it from its veranda, not from inside it (`scanner.seen`), each thing about the robot
    once - the front's wall either side of its window and door one, the stair's treads one stair (`scanner.scan`)."""
    import collections
    from machine.eyes import classes, wholes
    from terminal.views import scanner
    told, boxes = [t for t, _b in CABIN], [b for _t, b in CABIN]
    names, built = classes.of(*classes.stacked(boxes))[0], wholes.buildings(boxes)
    wrong = ['%d %s: %s' % (i, t, n) for i, (t, n) in enumerate(zip(told, names)) if t != n]
    report.check('a cabin and what lies about it told by their boxes, the lot one cabin',
                 not wrong and [b[0] for b in built] == ['cabin'], '; '.join(wrong) or str(built))
    outside, inside = ({'where': where, 'heading': heading, 'props': boxes}
                       for where, heading in (((-0.5, 0.9, 5.6), math.pi), ((0.0, 0.9, 2.0), 0.0)))
    out, within = ({d['kind'] for d in scanner.VisionScanner().seen(now)} for now in (outside, inside))
    report.check("the robot's panel names the cabin, its door and window from its veranda, the cabin not from inside it",
                 {'cabin', 'door', 'window'} <= out and 'cabin' not in within, '%s; %s' % (sorted(out), sorted(within)))
    about = collections.Counter(d['kind'] for d in scanner.VisionScanner().scan(outside, reach=8.0))
    report.check('the panel names each thing about the robot once, the cabin its four walls',
                 about['wall'] == 4 and all(n == 1 for k, n in about.items() if k != 'wall'), str(dict(about)))


def test_the_lodge_from_its_deck(report):
    """Out on the lodge's deck (`floor.scenario` 'lodge') after a look round inside, two looks each way - back, along the
    deck, back again, its facade and a corner seen -: the robot's picture tells the cabin, its door and windows back, the
    veranda, ground and rail along the deck, no material (`sight.Keep.hulls`); the stand-in's panel names the cabin and
    its door there (`scanner.seen`); the robot's picture back one door and one window - the glass gable's panes -, the
    stand-in's panel within 8 m one window, door, stair down, roof, lamp and rail (`scanner.scan`)."""
    import collections
    from machine.body import figure
    from machine.eyes import classes, sight
    from machine.world import floor, room
    from terminal.views import scanner
    body, world = _room()
    try:
        floor.scenario(world, 'lodge')
        world._mj.mj_forward(world.model, world.data)
        props = world.props()
        eyes, keep, shown = sight.Eyes(world), sight.Keep(), {}
        for k in range(LOOKS):
            stood(world, math.tau * k / LOOKS)
            keep.took(*eyes.shot(world, head(world)))
        for side, heading in (('back', math.pi), ('along', -math.pi / 2), ('back', math.pi)):
            world.reset(figure.stand(), where=(room.STAIR_X, figure.standing(), 5.2),
                        turn=(math.cos(heading / 2.0), 0.0, math.sin(heading / 2.0), 0.0))
            for _ in range(2):
                keep.took(*eyes.shot(world, head(world)))
            shown[side] = collections.Counter(h[0] for h in keep.hulls())
    finally:
        body.close()
    materials = {look for look, kind in classes.LOOKED.items() if kind is None}
    report.check('from the deck the robot\'s picture tells the cabin, its door and windows back, the veranda, ground and rail along',
                 {'cabin', 'door', 'window'} <= set(shown['back']) and {'veranda', 'ground', 'railing'} <= set(shown['along'])
                 and not (set(shown['back']) | set(shown['along'])) & materials, str(shown))
    panel = {d['kind'] for d in scanner.VisionScanner().seen({'where': (room.STAIR_X, 0.9, 5.2), 'heading': math.pi,
                                                               'props': props})}
    report.check("the stand-in's panel on the deck names the cabin and its door", {'cabin', 'door'} <= panel,
                 str(sorted(panel)))
    about = collections.Counter(d['kind'] for d in scanner.VisionScanner().scan(
        {'where': (room.STAIR_X, 0.9, 5.2), 'heading': math.pi, 'props': props}, reach=8.0))
    report.check('one thing one: back one door and one window; within 8 m one window, door, stair down, roof, lamp, rail',
                 shown['back']['door'] == shown['back']['window'] == 1
                 and all(about[k] == 1 for k in ('window', 'door', 'stairs_down', 'roof', 'lamp', 'railing')),
                 '%s; %s' % (dict(shown['back']), dict(about)))


def test_the_robots_loop_sees_through_it(report):
    """On the robot's loop under `physics.SIGHT` its things are its fake camera's map's: its own once HELD looks showed
    them."""
    from machine.eyes import camera, gaze, sight
    from machine.world import physics
    from machine.process import sprung
    was, g = (physics.ROOM, physics.SIGHT), None
    physics.ROOM, physics.SIGHT = 1.0, 1.0
    try:
        g = sprung.laid(sprung.STACK_EVERY)
        while not len(g['things']) and g['t'] < 2.0 * (gaze.HELD + 1) * sight.LOOK_S:
            sprung.passed(g)
        report.check('on the robot\'s loop under SIGHT its things its fake camera\'s, HELD looks on',
                     isinstance(g['keep'], camera.Camera) and g['keep'].looks >= gaze.HELD and len(g['things']) >= 1,
                     '%d looks, %d things: %s' % (g['keep'].looks, len(g['things']), sorted({b[0] for b in g['things']})))
    finally:
        physics.ROOM, physics.SIGHT = was
        if g is not None and g['keep'] is not None:
            g['keep'].close()


def test_the_robots_vision_panel_holds_its_view(report):
    """The robot's vision's panel (`scanner.seen`) names what its eyes' view holds alone - a chair ahead, not
    one 62 deg aside nor a door 3.6 m off -; F's offers keep their own reach (`scanner.scan`,
    test_views_floor)."""
    from terminal.views import scanner
    up = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    props = [('wood', (0.2, 0.45, 1.5), (0.22, 0.02, 0.22), up), ('wood', (1.5, 0.45, 0.8), (0.22, 0.02, 0.22), up),
             ('door', (0.75, 1.05, 3.5), (0.45, 1.05, 0.03), up),
             ('wood', (0.2, 0.72, 1.72), (0.22, 0.25, 0.02), up), ('wood', (1.5, 0.72, 1.02), (0.22, 0.25, 0.02), up)]
    now, sc = {'where': (0.0, 0.9, 0.0), 'heading': 0.0, 'props': props}, scanner.VisionScanner()
    seen, offered = ([(d['kind'], round(d['pos'][0], 2)) for d in got] for got in (sc.seen(now), sc.scan(now)))
    report.check("the robot's vision's panel names the chair ahead alone, the offers all three",
                 seen == [('chair', 0.2)] and len(offered) == 3, (seen, offered))


def test_the_robots_page_keeps_its_pace(report):
    """The robot's page on its worker's state (the lodge, the stand-in's things): the page's process names none
    of its things - its worker does (`now['named']`, `sprung.named`) - and a frame's scanner work, F's offers,
    the prompt and its vision's panel, takes under a quarter of a frame at FPS_CAP: named there, 59 things took
    12 ms a scan, the page 7 frames a second."""
    import time
    from machine.way import affordance
    from machine.world import physics
    from machine.process import worker
    from terminal.ui.screen import FPS_CAP
    from terminal.views import gym, scanner
    was = (physics.ROOM, physics.SIGHT)
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        s = worker.session()
        for _ in range(400):
            worker.stepped(s)
        now = worker.told(s)
    finally:
        physics.ROOM, physics.SIGHT = was
    sc = scanner.VisionScanner()
    st, calls, kept = {'now': now, 'scanner': sc, 'tour': None}, [0], {}
    for name in ('sits', 'lies', 'backed'):
        kept[name] = getattr(affordance, name)
        setattr(affordance, name, lambda *a, _f=kept[name]: calls.__setitem__(0, calls[0] + 1) or _f(*a))
    took = []
    try:
        for _ in range(FRAMES):
            t0 = time.perf_counter()
            scanner.docked_vision(sc, now, 200, 60, gym.offered(st))
            gym.prompt(st)
            sc.seen(now)
            took.append(time.perf_counter() - t0)
    finally:
        for name, f in kept.items():
            setattr(affordance, name, f)
    frame_ms = 1e3 * typical(took, FRAMES_BATCH)
    report.check('the page names none of the robot\'s %d things, its worker has: %d named' % (len(now['things']), sum(map(bool, now['named']))),
                 calls[0] == 0 and len(now['named']) == len(now['groups']) == len(now['things']), '%d calls' % calls[0])
    report.check("a frame's scanner work under a quarter of a frame at %.0f a second" % FPS_CAP,
                 frame_ms < 250.0 / FPS_CAP,
                 '%.2f ms the least of %d batches of %d frames, its whole %.2f, its fastest percent %.2f; a quarter %.1f'
                 % (frame_ms, len(took) // FRAMES_BATCH, FRAMES_BATCH, 1e3 * float(np.median(took)),
                    1e3 * float(np.quantile(took, 0.01)), 250.0 / FPS_CAP))


def test_the_robots_registry_keeps_what_each_is(report):
    """The robot's registry's slots hold what each thing is (`registry.seen`, `classes.of`): a seat first seen bare a
    stool, its slot a chair once its back shows - its eyes' id keeping the slot, its class its thing's last -;
    what stands is the text's `structural-lock-classes`, what a house is built of."""
    from machine.eyes import registry
    head = {'pos': np.array([0.0, 1.6, 0.0]), 'quat': np.array([1.0, 0.0, 0.0, 0.0])}
    seat = _box('wood', (0.0, 0.45, 2.0), (0.22, 0.02, 0.22), 1.0, 7)
    back = _box('wood', (0.0, 0.72, 2.22), (0.22, 0.25, 0.02), 0.0, 8)
    slots = registry.laid()
    registry.seen(slots, [seat], head, 0.0)
    bare = slots['kinds'][0]
    registry.seen(slots, [seat, back], head, 0.1)
    stands = {'wall', 'window', 'door', 'floor', 'stairs', 'platform', 'railing'}
    report.check("a bare seat a stool, its slot a chair once its back shows; a house's classes stand, a chair not",
                 bare == 'stool' and slots['kinds'][:2] == ['chair', 'chair'] and stands <= set(registry.STRUCTURAL)
                 and 'chair' not in registry.STRUCTURAL, '%s -> %s; %s' % (bare, slots['kinds'][:2], registry.STRUCTURAL))


def test_the_robots_picture_tells_past_its_map(report):
    """What the robot's map takes none of its picture still tells (`sight.Keep.hulls`) - one look's points, its map
    empty -: the floor under it, a pane past its reach a window; a door's colour high on that wall, standing on no floor,
    no door - the two a facade, enclosing nothing, no building."""
    from machine.eyes import sight
    from machine.eyes.stereo import H, W
    rows, cols = (a.ravel() for a in np.mgrid[0:H:2, 0:W:2])
    u, v, low = cols / W - 0.5, rows / H, rows >= H // 2
    xyz = np.where(low[:, None], np.column_stack([4.0 * u, 0.0 * u, 1.0 + 4.0 * (v - 0.5)]),
                   np.column_stack([4.0 * u, 0.1 + 2.3 * (1.0 - 2.0 * v), 6.0 + 0.0 * u]))
    pane = np.where((rows < H // 8)[:, None], sight.LOOKS['door'][0], sight.LOOKS['glass'][0])
    keep = sight.Keep()
    keep.last = sight.Look(sight.Seen(None, None, np.array([0.0, 1.5, 0.0]), np.eye(3)), rows, cols,
                           np.full(len(rows), -1), xyz, np.where(low[:, None], sight.LOOKS['wood'][0], pane))
    shown = sorted({k for k, _i, _h in keep.hulls()})
    report.check("past the robot's map its picture tells the floor and a window; a door's colour high on a wall no door",
                 shown == ['floor', 'wall', 'window'], str(shown))


def test_aside_close_reaps_after_kill(report):
    """Closing an Aside past its graceful wait kills and reaps the process without timing out."""
    import queue
    import time
    from machine.process import aside
    heard_q = queue.Queue()
    with_reader = aside.Aside('machine.way.planner', 'reap-heard').start()
    with_reader.heard(heard_q)
    p1, in1, out1 = with_reader.process, with_reader.into, with_reader.out
    assert p1 is not None and in1 is not None and out1 is not None
    with_reader.close(0.0)
    with_reader.close(0.0)
    bound = bounded(HEARD_S)
    try:
        sentinel = heard_q.get(timeout=bound)
    except queue.Empty:
        sentinel = 'no end heard in the %.0f s waited' % bound
    deadline = time.monotonic() + bounded(PIPE_S)
    while not out1.closed and time.monotonic() < deadline:
        time.sleep(0.01)
    direct = aside.Aside('machine.way.planner', 'reap-direct').start()
    p2, in2, out2 = direct.process, direct.into, direct.out
    assert p2 is not None and in2 is not None and out2 is not None
    direct.close(0.0)
    ok = (with_reader.process is None and p1.poll() is not None and in1.closed and sentinel is None and out1.closed
          and direct.process is None and p2.poll() is not None and in2.closed and out2.closed)
    report.check('Aside.close(0.0) kills, reaps and closes pipes without TimeoutExpired', ok,
                 'p1=%s in1=%s out1=%s sentinel=%r p2=%s in2=%s out2=%s' % (
                     p1.poll(), in1.closed, out1.closed, sentinel, p2.poll(), in2.closed, out2.closed))


def test_aside_close_ends_a_send_never_read(report):
    """A process stalled - alive, its stdin never read - holds a send in its write and the send holds the lock: the
    close kills it past its wait, the send raises, the close returns. The close waited on that lock without end."""
    import threading
    import time
    import psutil
    from machine.process import aside
    stalled, said = aside.Aside('machine.way.planner', 'reap-stalled').start(), []
    process = stalled.process
    assert process is not None
    psutil.Process(process.pid).suspend()

    def sent():
        try:
            stalled.send(bytes(1 << 24))
        except Exception as error:
            said.append(type(error).__name__)
    writer, closer = threading.Thread(target=sent, daemon=True), threading.Thread(target=stalled.close, args=(0.5,), daemon=True)
    writer.start()
    deadline = time.monotonic() + bounded(LOCKED_S)
    while not stalled._lock.locked() and time.monotonic() < deadline:
        time.sleep(0.01)
    t0, bound = time.monotonic(), bounded(CLOSED_S)
    closer.start()
    closer.join(bound)
    took, hung = time.monotonic() - t0, closer.is_alive()
    writer.join(bounded(HEARD_S))
    if process.poll() is None:
        process.kill()
    report.check('Aside.close ends a send its process never reads: killed past its wait, the send raised',
                 not hung and said == ['MachineError'],
                 '%s, the send %s' % ('closing past the %.0f s waited' % bound if hung else 'closed in %.2f s' % took,
                                      said))


ROSTER = [test_the_robots_fake_camera_tells_the_room, test_the_lodge_told_as_a_house, test_a_cabin_told_from_outside, test_the_lodge_from_its_deck, test_the_robots_registry_keeps_what_each_is,
          test_the_robots_picture_tells_past_its_map, test_the_robots_loop_sees_through_it, test_the_robots_vision_panel_holds_its_view,
          test_the_robots_page_keeps_its_pace, test_aside_close_reaps_after_kill,
          test_aside_close_ends_a_send_never_read]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
