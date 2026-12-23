"""The board's ASCII renderer: a depth-shaded raster with the parts as lines over it; a wire fallback.
"""
import math

from coaxial.draw import orientation
from coaxial.graphics import creases, engine, paint, preload, solids, stereotype
from coaxial.graphics.creases import OUTLINE_EXACT
from coaxial.graphics import approach as _approach
from coaxial.graphics import craft as _craft
from coaxial.graphics.ground import (BACKDROP_STATIC as _geometries, GROUND_SPEED,
                                     RUNG_SPACING, ground)
from coaxial.graphics.lines import edge, outline
from coaxial.graphics.wireframe_wire import edges, fast_packed_ansi, rows, wire
from machine.rig import ansi
from coaxial.graphics.shading import (BIAS, FLOOR, LIGHT, PIVOT, SHADOW_DIM, SLOPE, SUN_MIN, dots,
                                      expose, face_art, glow, rim, shadowmap)
from coaxial.graphics.solids import (LODS, MESHES_KEPT, decimate_missing, decimated, parametric,
                                     slab_planes)
from coaxial.graphics.steady import steady
from coaxial.graphics.triad import gizmo
from machine.body import stamped

#: Degrees the camera tips from straight-down toward the horizon. Enough
#: for the ground plane to READ as a landscape; small enough that a tared
#: board is still a face-on circle to the eye.
CAMERA_TIP = 34.0
#: The eye's distance from the board where none is told, model units; the share of a frame's shorter side a board spans.
DISTANCE, BOARD_OF = 3.2, 0.8


def lods(progress=None):
    """Every level of detail's solid, coarse to fine - what a crew holds,
    since the zoom picks among them by identity.
    """
    path = orientation.MODEL
    stamp = stamped.signed(path)
    missing = [d for _z, d in LODS if (path, d, stamp) not in solids.MESHES]
    if missing:
        bundle = preload.load(path)
        if bundle is not None:
            adopt(path, bundle)
            missing = [d for _z, d in LODS if (path, d, stamp) not in solids.MESHES]
    if len(missing) > 1:
        decimate_missing(path, stamp, missing, progress)
    return [decimated(path, divisions) for _z, divisions in LODS]


def forget():
    """Every cache of the model at once - the solids, the outline's
    loops, the pre-scan's primitives: a re-exported STL changes every
    stamp, and a freed solid's id can come round again on a new one."""
    solids.forget()
    creases.OUTLINES.clear()
    stereotype.STEREO.clear()


def adopt(path, bundle):
    """The preload's decimates, exact index, loops and stereotypes into this
    process's caches, under the keys the builders would have used, so
    every later ask finds them built.
    """
    stamp = stamped.signed(path)
    if len(solids.MESHES) + len(bundle['lods']) + 1 > MESHES_KEPT:
        forget()
    for divisions, solid in bundle['lods'].items():
        solids.MESHES[(path, divisions, stamp)] = solid
    exact, loops = bundle['exact']
    solids.MESHES[(path, OUTLINE_EXACT, stamp)] = exact
    creases.OUTLINES[id(exact)] = (exact, loops)
    stereotype.STEREO[id(loops)] = (loops, bundle['prims'])
    return len(bundle['lods']), len(loops), len(bundle['prims'])


#: The coarsest grid a view with a crew draws. Grid 16 is a polygon with
#: a notch in its rim and a hole in its face at the attitude view's
#: size - decimation artefacts, seen; 32 looked clean face-on, but seen
#: steeply its face around the bore was gaps - the bore wall's and the
#: collar's triangles collapse on 0.0625 cells against a bore 0.2
#: across, and the ground showed through beside the ring the outline
#: drew where the hole is, a ghost hole.
#: Grid 48 keeps 5 645 triangles against 32's 5 570 and closes them;
#: measured in the attitude page's own loop, 31.4 -> 32.3 ms a frame.
CREW_LEAST = 48


#: The mesh a board of so many CELLS across earns: (cells below, grid
#: divisions). BY SIZE ON SCREEN, not by zoom alone - at zoom 0.88 the
#: attitude page drew a 150-column window from the 12-division mesh,
#: the coarsest, and the parts came out as chunky boxes; the zoom bands
#: below still apply, so a zoomed board stays finer than its size alone
#: would earn. Measured single-process at 150x44: 12 divisions 35 ms a
#: frame, 32 69 ms, 64 98 ms.
SIZE_LODS = ((30, 12), (45, 16), (60, 24), (80, 32), (110, 48), (None, 64))


def earned(width, height, zoom):
    """The least divisions a frame this size earns: the board spans
    about four fifths of the frame's shorter side, in cells, times the
    zoom - a row being two cells tall."""
    cells = BOARD_OF * min(width, 2 * height) * zoom
    return next(d for upto, d in SIZE_LODS if upto is None or cells < upto)


def model(zoom=1.0, least=0):
    """(edges, solid) - the solid at the LEVEL OF DETAIL the zoom earns, and
    never coarser than `least` divisions.
    """
    divisions = next(d for upto, d in LODS
                     if d >= least and (upto is None or zoom < upto))
    path = orientation.MODEL
    try:
        stamp = stamped.signed(path)
        if (path, divisions, stamp) not in solids.MESHES:
            bundle = preload.load(path)
            if bundle is not None:
                adopt(path, bundle)
        solid = decimated(path, divisions)
    except (OSError, ValueError):
        solid = parametric()
    return edges(), solid


#: How many frames a NEW pose is drawn in full before the face is held
#: from `persist` - the exposure glides toward a frame's percentiles
#: at EXPOSE_FOLLOW a frame, and eight frames put it within six
#: percent of where it is going. After that, while the pose holds,
#: the face is replayed and only the ground is drawn: at rest under
#: the view's deadband the pose IS held, and that is most of the time
#: a board spends on a bench. Measured at 108x40: a frame goes from
#: 52 ms (eight workers rastering, the parent shading) to the ground
#: and the rows alone.
FACE_SETTLE = 8


def raster(solid, m, cam, crew):
    """(depth, top, sun, coverage, reached) at cell resolution: rastered at
    the braille dots - 2x4 subsamples per cell, `engine.fine` - and
    FOLDED, so every cell knows its coverage and which of its dots the
    model reaches, which the rim's clipping runs on.
    """
    fine = engine.fine(cam)
    if crew is not None and crew.holds(solid):
        buf, topf, sun = crew.raster(solid, m, fine, beam=LIGHT,
                                     sun_min=SUN_MIN)
    else:
        buf, topf, sun = engine.raster(solid, m, fine, beam=LIGHT,
                                       sun_min=SUN_MIN)
    return engine.fold(buf, topf, sun, cam['width'], cam['height'])


def _at_once(solid, m, cam, face, foreign, planes):
    """`cell_stages` with no crew, the raster, its fold and its shading by `raster_board`; None where it has none of them."""
    from tools.cores import raster_board
    folded = raster_board.raster_folded(solid, m, engine.fine(cam), cam['width'], cam['height'], LIGHT, SUN_MIN)
    if folded is None:
        return None
    buf_c, top_c, sun_c, cov_c, reach_c = folded
    if not face:
        return buf_c, cov_c, bytearray(reach_c.tobytes()), None, None, None, None
    shaded = raster_board.shade_arrays(
        buf_c, top_c, sun_c, cam, m, PIVOT, SLOPE, floor_v=FLOOR,
        art=None if foreign else face_art(), shadow=None if foreign else shadowmap(m),
        shadow_step=SHADOW_DIM, bias=BIAS, planes=planes, tone_depth=engine.TONE_DEPTH)
    return None if shaded is None else (buf_c, cov_c, bytearray(reach_c.tobytes()), *shaded)


def cell_stages(solid, m, cam, crew, face, foreign):
    """Every per-cell stage: (depth, coverage, reached, classes, levels,
    bare, seed).
    """
    width, height = cam['width'], cam['height']
    planes = None if foreign else slab_planes(solid)
    if face and crew is not None and crew.holds(solid):
        shading = (PIVOT, SLOPE, FLOOR, None if foreign else shadowmap(m),
                   SHADOW_DIM, BIAS, not foreign, planes)
        return crew.frame(solid, m, cam, LIGHT, SUN_MIN, shading)
    if crew is None or not crew.holds(solid):
        got = _at_once(solid, m, cam, face, foreign, planes)
        if got is not None:
            return got
    buf, topf, sun, coverage, reached = raster(solid, m, cam, crew)
    if not face:
        return buf, coverage, reached, None, None, None, None
    levels = [0.0] * (width * height)
    bare = [0.0] * (width * height)
    seed = [0.0] * (width * height)
    classes = engine.shade(
        buf, topf, sun, cam, m, PIVOT, SLOPE, floor=FLOOR,
        art=None if foreign else face_art(),
        shadow=None if foreign else shadowmap(m),
        shadow_step=SHADOW_DIM, bias=BIAS, levels=levels, bare=bare,
        seed=seed, planes=planes)
    return buf, coverage, reached, classes, levels, bare, seed


def paint_face(grid, tone, cells, cam, m, colour, persist, *, foreign):
    """The face: glow, halftone, rim, outline - in that order, each over the
    last; cell by cell, the reference `paint.painted` is held to (test_paint).
    """
    buf, coverage, reached, classes, levels, bare, seed = cells
    width, height = cam['width'], cam['height']
    heat = [0.0] * (width * height) if colour else None
    glow(grid, tone, classes, levels, bare, seed, coverage, width=width,
          height=height, colour=colour, cam=cam, buf=buf, heat_out=heat)
    if colour:
        dots(grid, heat, classes, coverage, width, height,
              expose(heat, classes, persist), reached=reached)
    rim(grid, tone, classes, reached, heat, width, height, colour=colour)
    # The outline, last of the ink, over the shading: the parts' edges as a
    # wireframe overlay from the mesh's own creases - see OUTLINE_DEG.
    if not foreign:
        outline(grid, tone, buf, cam, m, colour, heat=heat)
        edge(grid, tone, cells, cam, colour, heat=heat)


def _painted(solid, m, cam, cells, colour, persist, foreign):
    """`(buf, layer)`: the face painted from `cells` at once (`paint.painted`) - its
    cells, codepoints and packed tones: 24 -> 4.6 ms at 108x44."""
    return cells[0], paint.painted(cells, cam, m, colour, persist, foreign)


def _hold(persist, key, m, cells, buf, layer, settles, *, solid_ref=None):
    if persist is not None:
        persist['face'] = {'key': key, 'm': m, 'raw': cells, 'buf': buf,
                           'cells': layer, 'settles': settles, 'solid': solid_ref}


def _face_layer(solid, m, cam, crew, colour, persist, foreign, *, key):
    """`(buf, cells)`: the depth buffer and the face - `(row, col, glyph,
    tone)` for every cell it paints - HELD in `persist` under `key` and
    replayed while the pose is the one held, else drawn and held.
    """
    solid_ref = solid if foreign else None
    held = persist.get('face') if persist is not None else None
    if held is not None and (held['key'] != key or held.get('solid') is not solid_ref):
        held = None                           # another pose: start over
    if held is not None and held['settles'] >= FACE_SETTLE:
        return held['buf'], held['cells']
    settles = held['settles'] + 1 if held is not None else 0
    cells = (held['raw'] if held is not None
             else cell_stages(solid, m, cam, crew, True, foreign))
    buf, layer = _painted(solid, m, cam, cells, colour, persist, foreign)
    _hold(persist, key, m, cells, buf, layer, settles, solid_ref=solid_ref)
    return buf, layer


#: The pose's place in a face key; everything else in it is the framing.
POSE = 10


def _face_ahead(solid, m, cam, crew, colour, persist, foreign, *, key):
    """`(key, m, buf, layer)` of the pose to PAINT - one pose behind the one
    asked for while the board moves.
    """
    solid_ref = solid if foreign else None
    held = persist.get('face')
    if held is not None and held.get('solid') is not solid_ref:
        held = None
    flight = persist.get('flight')
    framing = key[:POSE] + key[POSE + 1:]

    def same_framing(other):
        return other[:POSE] + other[POSE + 1:] == framing

    def send(pose_key, pose_m):
        if crew.pending:                     # a persist reset mid-flight
            crew.collect()
        crew.submit(solid, pose_m, cam, LIGHT, SUN_MIN,
                    (PIVOT, SLOPE, FLOOR,
                     None if foreign else shadowmap(pose_m), SHADOW_DIM,
                     BIAS, not foreign,
                     None if foreign else slab_planes(solid)))
        persist['flight'] = {'key': pose_key, 'm': pose_m, 'solid': solid_ref}

    def paint(pose_key, pose_m, cells, settles):
        buf, layer = _painted(solid, pose_m, cam, cells, colour, persist,
                              foreign)
        _hold(persist, pose_key, pose_m, cells, buf, layer, settles, solid_ref=solid_ref)
        return pose_key, pose_m, buf, layer

    if held is not None and held['key'] == key:
        if flight is not None:                # came and went unpainted
            crew.collect()
            persist['flight'] = None
        if held['settles'] >= FACE_SETTLE:
            return key, held['m'], held['buf'], held['cells']
        return paint(key, held['m'], held['raw'], held['settles'] + 1)
    if flight is not None:
        cells = crew.collect()
        persist['flight'] = None
        if flight['key'] == key and flight.get('solid') is solid_ref:
            return paint(key, m, cells, 0)
        if flight.get('solid') is solid_ref and same_framing(flight['key']):
            send(key, m)
            return paint(flight['key'], flight['m'], cells, 0)
    send(key, m)
    if held is not None and same_framing(held['key']):
        return held['key'], held['m'], held['buf'], held['cells']
    cells = crew.collect()
    persist['flight'] = None
    return paint(key, m, cells, 0)


def _face_of(solid, q, m, cam, crew, colour, persist, *, foreign, ahead,
             framing):
    """`(m, buf, layer)` for the pose `q` under `framing` - everything else
    the face depends on, so a change in any of it is a new drawing and a
    pose the deadband holds is not.
    """
    key = framing + (tuple(round(v, 6) for v in q),
                     id(solid) if foreign else None)
    if ahead and persist is not None and crew is not None \
            and crew.holds(solid):
        _key, m, buf, layer = _face_ahead(solid, m, cam, crew, colour,
                                          persist, foreign, key=key)
        return m, buf, layer
    buf, layer = _face_layer(solid, m, cam, crew, colour, persist,
                             foreign, key=key)
    return m, buf, layer


def _geometry(width, height):
    """The ground's camera for a window size, cast by the frame's `_ground`."""
    return _geometries[(width, height)]


#: Each solid's bounding radius by identity, the solid held so its id stays its own.
_REACH = {}


def _reach(solid):
    """The solid's bounding radius about its origin, once a solid: a frame's walk over the
    vertices was 1.5 ms at 108x44."""
    got = _REACH.get(id(solid))
    if got is None or got[0] is not solid:
        if len(_REACH) >= MESHES_KEPT:
            _REACH.clear()
        pts = solid[0]
        got = _REACH[id(solid)] = (solid, max(
            math.sqrt(pts[3 * i] ** 2 + pts[3 * i + 1] ** 2 + pts[3 * i + 2] ** 2)
            for i in range(len(pts) // 3)))
    return got[1]


def _composed(buf, layer, cam, colour, *, horizon, scroll, approach):
    """(codepoints, packed inks, depths, the approach's flight): the ground, with the `horizon`, and the face's `layer`
    composited at once."""
    from coaxial.model.blocks import numpy as np
    width, height = cam['width'], cam['height']
    depths = np.asarray(buf, float)
    codes = np.full(width * height, paint.BLANK, np.int64)
    inks = np.full(width * height, -1, np.int64)
    flown = _approach.flight(scroll or 0.0) if approach else None
    if horizon:
        ground(codes, inks, depths, cam['distance'], width, height, colour, view=cam['view'], scroll=scroll, flown=flown)
    if layer:
        at, code, ink = layer
        codes[at], inks[at] = code, ink
    return codes, inks, depths, flown


def _flown_over(grid, tone, buf, lit, flown, cam, reach, *, scroll, colour):
    """The approach's HUD and the craft over the board, its box by the cells `lit` of it."""
    width, height = cam['width'], cam['height']
    box = ((int(lit[0]) // width, int(lit[-1]) // width, int((lit % width).min()),
            int((lit % width).max())) if len(lit) else None)
    _approach.hud(grid, tone, buf, width, height, flown, _geometry(width, height),
                  scroll=scroll, gates=int((scroll or 0.0) * GROUND_SPEED * RUNG_SPACING
                              / _approach.GATE_EVERY), box=box, colour=colour)
    _craft.draw(grid, tone, buf, width, height, scroll or 0.0, colour,
                board=_craft.bound(cam, reach))


def _written(grid, tone, colour):
    """The frame's lines: its characters a row, with `colour` in their tones."""
    if not colour:
        return '\n'.join(''.join(row).rstrip() for row in grid)
    return '\n'.join(ansi.run_row(row, tones).rstrip() for row, tones in zip(grid, tone))


def render(q, width, height, zoom=1.0, colour=True,
           horizon=True, face=True, *, tip=None, solid=None,
           distance=None, lift=0.44, crew=None, least=0, triad=False,
           persist=None, scroll=None, ahead=False, approach=False):
    """The board under rotation `q`, as a vector drawing; `approach`: the HUD over it."""

    # `solid` overrides the board with another mesh - facecheck proves the
    # LIGHT MODEL on the exporter's cube, whose flat faces turn a shading bug
    # into a wrong character instead of a vibe.
    edges, board_solid = model(
        zoom, max(least, earned(width, height, zoom),
                  CREW_LEAST if crew is not None else 0))
    foreign = solid is not None
    if not foreign:
        solid = board_solid
    # A NEAR-TOP camera, tipped just enough that the world grid recedes to a
    # horizon the way the old flight sims drew it.
    distance = DISTANCE if distance is None else distance
    # The fit is a BOUNDING SPHERE, deliberately NOT the frame at hand.
    reach = _reach(solid)
    # The camera is tipped OUTSIDE the attitude, so screen X and Y map
    # one-to-one onto board X and Y; cy sits a shade above centre so the ground
    # fills the lower field.
    cam = engine.camera(width, height, reach, distance=distance,
                        zoom=zoom, tip=CAMERA_TIP if tip is None else tip,
                        lift=lift)
    m = engine.multiply(cam['view'], orientation.matrix(q))

    if face:
        # `m` comes back as the PAINTED pose's - one behind, ahead - so the
        # triad tilts with what is drawn.
        m, buf, layer = _face_of(
            solid, q, m, cam, crew, colour, persist, foreign=foreign, ahead=ahead,
            framing=(width, height, zoom, colour, foreign, lift, distance, tip,
             least, crew is not None))
    else:
        buf, layer = cell_stages(solid, m, cam, crew, False, foreign)[0], ()

    # The ground and the face composited at once, then rows for the writers over them.
    codes, inks, depths, flown = _composed(buf, layer, cam, colour, horizon=horizon, scroll=scroll, approach=approach)
    if colour and face and not triad and persist is None and not approach:
        return fast_packed_ansi(codes, inks, width, height)
    grid, tone = rows(codes, inks, width, height)
    if triad:
        gizmo(grid, tone, cam, m, colour)
    if persist is not None:
        steady(grid, tone, width, height, persist)
    if not face:
        # The lit raster IS the picture; the chosen edges only draw in wire mode.
        wire(grid, tone, edges, buf, m, cam, colour)

    if approach:
        _flown_over(grid, tone, buf, depths.nonzero()[0], flown, cam, reach, scroll=scroll, colour=colour)
    return _written(grid, tone, colour)
