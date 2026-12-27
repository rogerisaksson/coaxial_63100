"""The staged engine's frame, cut into row bands drawn by processes."""
import multiprocessing
import os

from coaxial.graphics import engine, mesh
from coaxial.errors import RigError

class _Worker:
    """The solids and the art, set once per worker by `_load`: 50,000
    floats down a pipe every frame would cost more than the drawing."""
    bodies = ()
    art = None

#: Past this the bands get thinner than the model is tall: most workers
#: draw nothing and only the repeated vertex pass is left.
MAX_WORKERS = 8


def _load(solids, art):
    _Worker.bodies, _Worker.art = solids, art


def _band(job) -> tuple:
    """One strip: the dot-resolution raster, then `cells`."""
    which, m, cam, beam, sun_min, band, shading = job
    first, last = band
    depth, top, sun = engine.raster(_Worker.bodies[which], m, engine.fine(cam), beam=beam,
                                    sun_min=sun_min,
                                    band=(engine.DOTS_Y * first,
                                          engine.DOTS_Y * last))
    return cells(depth, top, sun, m, cam, band, shading, face_art=_Worker.art)


def cells(depth, top, sun, m, cam, band, shading, *, face_art) -> tuple:
    """A strip's dot raster to its cells: fold, and shade under `shading` -
    all of a cell's work that needs no neighbour. The crew's workers and
    `gpu.GpuCrew` alike."""
    first, last = band
    rows = last - first
    width = cam['width']
    depth, top, sun, coverage, reached = engine.fold(depth, top, sun, width,
                                                     rows)
    if shading is None:
        return depth, top, sun, coverage, reached
    pivot, slope, floor, shadow, shadow_step, bias, art, planes = shading
    # shade() back-projects each cell from its row: hand it a camera whose cy
    # is shifted by the band's first row so row 0 of the strip is row `first`
    # of the frame.
    strip = dict(cam, height=rows, cy=cam['cy'] - first)
    n = width * rows
    levels, bare, seed = [0.0] * n, [0.0] * n, [0.0] * n
    classes = engine.shade(depth, top, sun, strip, m, pivot, slope, floor=floor,
                           art=face_art if art else None, shadow=shadow,
                           shadow_step=shadow_step, bias=bias,
                           levels=levels, bare=bare, seed=seed,
                           planes=planes)
    return depth, coverage, reached, classes, levels, bare, seed


def decimate_job(job):
    path, divisions, keep = job
    with open(path, 'rb') as f:
        raw = f.read()
    return divisions, mesh.clustered(mesh.centred(list(mesh.faces(raw))),
                                      divisions, keep=keep)


def decimate(path, grids, progress=None, keep=None):
    """{divisions: solid} for every grid in `grids`, each decimated in its
    own process, `keep`'s corners their own clusters (solids.bore_keep):
    without it a missing preload drew the bore's two holes.
    """
    out = {}
    with multiprocessing.get_context('spawn').Pool(min(len(grids), os.cpu_count() or 1)) as pool:
        for i, (divisions, solid) in enumerate(pool.imap_unordered(
                decimate_job, [(path, d, keep) for d in grids])):
            out[divisions] = solid
            if progress:
                progress(i + 1, len(grids), divisions)
    return out


def split(height, workers):
    """(first, last) per band, the rows shared as evenly as they go."""
    workers = max(1, min(workers, height))
    step, extra = divmod(height, workers)
    bands, row = [], 0
    for i in range(workers):
        rows = step + (1 if i < extra else 0)
        bands.append((row, row + rows))
        row += rows
    return bands


def _serve(conn, solids, art):
    """One worker: the solids and the art held from the start, then a
    band a message until None."""
    try:
        _load(solids, art)
        while True:
            try:
                job = conn.recv()
            except (EOFError, OSError):
                break
            if job is None:
                break
            conn.send(_band(job))
    finally:
        conn.close()


#: How long a worker gets to leave on its own before it is terminated.
CLOSE_S = 1.0


class Crew:
    """Workers holding some solids, each on its own pipe, ready to draw
    bands.
    """

    def __init__(self, solids, art=None, workers=None):
        if workers is None:
            workers = min(MAX_WORKERS, os.cpu_count() or 1)
        self.workers = max(1, workers)
        self.solids = tuple(solids)
        context = multiprocessing.get_context('spawn')
        self.conns, self.procs = [], []
        try:
            for _ in range(self.workers):
                ours, theirs = context.Pipe()
                try:
                    proc = context.Process(target=_serve, args=(theirs, self.solids, art),
                                           daemon=True)
                    proc.start()
                except BaseException:
                    ours.close()
                    theirs.close()
                    raise
                theirs.close()
                self.conns.append(ours)
                self.procs.append(proc)
        except BaseException:
            self.close()
            raise
        #: Bands sent and not yet received - one frame at most.
        self.pending = 0

    def holds(self, solid):
        """Whether `solid` - by identity - is one the workers were given."""
        return any(held is solid for held in self.solids)

    def close(self):
        conns, procs = self.conns, self.procs
        self.conns = self.procs = None
        self.pending = 0                # closed, nothing is in flight: a frame asked says so, not "collect it first"
        if conns is None or procs is None:
            return
        try:
            for conn in conns:
                try:
                    conn.send(None)
                except (OSError, ValueError, EOFError):   # a worker already gone
                    pass
            for proc in procs:
                proc.join(timeout=CLOSE_S)
                if proc.is_alive():
                    proc.terminate()
                    proc.join(timeout=CLOSE_S)
                try:
                    proc.close()
                except ValueError:
                    pass
        finally:
            for conn in conns:
                conn.close()

    def _live(self):
        """The pipes, while there are any: a closed crew renders nothing."""
        if self.conns is None:
            raise RigError('the crew is closed')
        return self.conns

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()
        return False

    def _which(self, solid):
        return next(i for i, held in enumerate(self.solids) if held is solid)

    def submit(self, solid, m, cam, beam, sun_min, shading):
        """This frame's bands to the workers, one each."""
        if self.pending:
            raise RigError('a frame is in flight; collect it first')
        conns = self._live()
        bands = split(cam['height'], self.workers)
        which = self._which(solid)
        sent = 0
        try:
            for conn, band in zip(conns, bands):
                conn.send((which, m, cam, beam, sun_min, band, shading))
                sent += 1
        except BaseException:
            self.close()
            raise
        self.pending = sent

    def collect(self):
        """The frame `submit` sent, waited for and concatenated in band
        order: (depth, top, sun, coverage, reached) for a raster, (depth,
        coverage, reached, classes, levels, bare, seed) for a shaded
        frame.
        """
        if not self.pending:
            raise RigError('nothing is in flight')
        conns = self._live()
        count = self.pending
        self.pending = 0
        try:
            strips = self._strips(conns[:count])
        except BaseException:           # cut short, a strip may wait in a pipe yet: the next frame would be handed it
            self.close()
            raise
        whole = [[] if isinstance(field, list) else bytearray()
                 for field in strips[0]]
        for strip in strips:
            for field, part in zip(whole, strip):
                field += part
        return tuple(whole)

    def _strips(self, conns):
        """Each of `conns`' strip of the frame in flight, waited for; a worker gone raises."""
        procs = self.procs or ()
        strips = []
        for idx, conn in enumerate(conns):
            proc = procs[idx] if idx < len(procs) else None
            while not conn.poll(0.5):
                if proc is not None and not proc.is_alive():
                    raise RigError('crew worker %d exited (%s)' % (idx, proc.exitcode))
            try:
                strips.append(conn.recv())
            except (EOFError, OSError) as exc:
                raise RigError('crew worker %d closed its pipe' % idx) from exc
        return strips

    def raster(self, solid, m, cam, beam=None, sun_min=0.0):
        """(depth, top, sun, coverage, reached) at cell resolution for the
        whole frame: the dot raster and fold, as bands, concatenated in
        order."""
        self.submit(solid, m, cam, beam, sun_min, None)
        return self.collect()

    def frame(self, solid, m, cam, beam, sun_min, shading):
        """(depth, coverage, reached, classes, levels, bare, seed) for the
        whole frame, each band rastered, folded AND shaded by its worker.
        """
        self.submit(solid, m, cam, beam, sun_min, shading)
        return self.collect()
