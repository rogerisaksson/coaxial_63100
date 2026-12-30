"""Where BOARD ATTITUDE is drawn: a process of its own, this one's crew meanwhile, the hand-over.

The drawing's process (`coaxial.draw.easel`) where it comes up on a card; until it is up, this
process's own crew on a card the front page left warm, the exposure and the three frames' vote
carried across; for good where that process cannot draw, `bands`' crew - the card's, else
processes -, and the photographic renderer's `workshop`.
"""
from coaxial.draw import farm, orientation
from coaxial.graphics import card, gpu, shading
from terminal.ui.screen import say
#: The boot bar's share as the grid is decimated - its start and its span -, as the shadows are cast, the outline's edges
#: are found and the crew is asked for.
LODS_FROM, LODS_SPAN, SHADOWS_SHARE, EDGES_SHARE, CREW_SHARE = 0.15, 0.45, 0.62, 0.66, 0.70


def workshop(args):
    """A pool of drawing processes, or None if this run is too short for
    one.
    """
    if args.frames and args.frames <= 4:
        return None
    if not args.photo:
        # The toon mesh draws in 12 ms single-process, measured, against 108
        # for the photographic one: a pool would cost more in spawn time than
        # it saves, and render() only draws the toon package when no shop is
        # passed.
        return None

    try:
        return _announced(farm.Farm(orientation.MODEL_MESH))
    except (OSError, ValueError) as exc:
        say('warn', 'drawing', 'one process only: %s' % exc)
        return None


def _announced(pool):
    name = getattr(pool, 'name', None)
    say('ok', 'drawing', ('the GPU, %s' % name) if name else
        '%d processes, one band of the picture each' % pool.workers)
    return pool


def bands(args, step):
    """The staged engine's crew for the vector drawing, or None for a run
    too short to pay for spawning it.
    """
    from coaxial.graphics import creases, crew, gpu, shading, solids, stereotype, wireframe
    levels = len(solids.LODS)

    def landed(done, _total, divisions):
        step(LODS_FROM + LODS_SPAN * done / levels, 'DECIMATING GRID %d' % divisions)

    lods = wireframe.lods(landed)
    step(SHADOWS_SHARE, 'SHADOW CASTERS')
    shading.shadowmap((1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
    # The outline's exact index and its loops: 0.6 s once, here behind the
    # strip rather than as a hitch on the first frame.
    step(EDGES_SHARE, 'OUTLINE EDGES')
    creases.outline_source()
    stereotype.stereotypes()
    if args.photo or (args.frames and args.frames <= 4):
        return None
    step(CREW_SHARE, 'THE GPU, OR %d PROCESSES' % crew.MAX_WORKERS)
    try:
        return _announced(gpu.crew_for(lods, art=shading.face_art()))
    except (OSError, ValueError) as exc:
        say('warn', 'drawing', 'one process only: %s' % exc)
        return None


def apart(args):
    """Whether the toon drawing runs in a process of its own (`easel`): not the photographic
    one, which bands its own, nor a run too short to pay for starting it."""
    return not args.photo and not (args.frames and args.frames <= 4)


def warm_here(size, zoom, held):
    """This process's crew on the front page's warm card, a frame drawn with it at the page's size
    while the board opens - its waits on the wire leave the interpreter free; the crew in
    `held['crew']`."""
    crew = gpu.card_crew((), shading.face_art())
    try:
        orientation.render((0.0, 0.0, 0.0, 1.0), width=size[0], height=size[1], zoom=zoom,
                           toon=True, wire=True, colour=True, crew=crew, persist={}, scroll=0.0,
                           ahead=True)
    except BaseException:
        if crew is not None:
            crew.close()
        raise
    held['crew'] = crew


def handed(drawing, persist):
    """Whether the drawing's process draws this frame: once it is up, the exposure and the three
    frames' vote carried to it the first time, the hand-over unseen; after a fault in it, never -
    this process draws on."""
    try:
        up = drawing['ahead'] is not None and drawing['ahead'].up()
    except RuntimeError:
        drawing['ahead'].close()
        drawing['ahead'] = None
        return False
    if up and not drawing['handed']:
        drawing['handed'] = True
        drawing['carried'] = {k: persist[k] for k in ('exposure', 'steady') if k in persist}
    return up


def _meanwhile(pool, warming, held):
    """This process's crew while the drawing's own process starts: the card's as it warmed (`warming`, `held`), the `pool`
    let go for it."""
    warming.join()
    say('ok', 'drawing', 'here on the card while the drawing\'s process starts')
    crew = held.pop('crew', None) or gpu.card_crew((), shading.face_art())
    if pool is not None and pool is not crew:
        pool.close()
    return crew


def where(args, step, drawing, pool, warmed):
    """(drawing, pool): the drawing's process once it is up on a card, and while it starts - this
    process's card warm, as the front page's stand leaves it - a crew of this process's own on it,
    handed over as the process comes up (`handed`); else closed - no card answers there, or its
    start failed - and this process draws on `bands`' crew, said why."""
    if drawing is None:
        return None, pool
    try:
        here = card.held() is not None and not drawing.up()
        name, why = (None if here else drawing.name), 'no card answers'
    except RuntimeError as exc:
        here, name, why = False, None, str(exc)
    warming, held = warmed
    if here and warming is not None:
        return drawing, _meanwhile(pool, warming, held)
    if warming is not None:
        warming.join()
    unused = held.pop('crew', None) if warming is not None else None
    if name is not None:
        say('ok', 'drawing', 'a process apart, on %s' % name)
        shut = (unused,)
    else:
        say('warn', 'drawing', 'in this process: %s' % why)
        shut = (unused, drawing, pool)
    for one in shut:
        if one is not None:
            one.close()
    return (drawing, pool) if name is not None else (None, bands(args, step))
