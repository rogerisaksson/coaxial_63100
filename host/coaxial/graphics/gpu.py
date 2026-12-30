"""The staged engine's raster on a GPU (wgpu, any backend), and a crew that draws its frames there.

`crew_for` is what a page asks for: a `GpuCrew` where a card answers, else `crew.Crew`'s
processes. The GPU draws the dot raster - `engine.raster`'s contract, 100 ms -> 2.1 ms at
392x224 on a GTX 1080 Ti - and this process folds and shades it
(`crew.cells`). Against the CPU raster: 0-2 of 11 000 cells' dots differ, where coplanar
faces tie and f32 rounds another way than f64. COAXIAL_GPU=0 keeps every frame on the CPU.
"""
import threading
import weakref

from coaxial.errors import RigError
from coaxial.graphics.card import adapter, device_of
from coaxial.graphics import crew as crewmod
from coaxial.graphics import engine
from coaxial.graphics.gpu_lit import LIT_WGSL as LIT_WGSL, LitRaster as LitRaster, destroy, read

_reexported = (LIT_WGSL, LitRaster)

#: A sample is engine.raster's integer point (px, py) and a pixel's centre is at +0.5, so every
#: screen coordinate moves half a pixel. Depth is `ooz`, linear in screen space as the engine
#: interpolates it (clip w is 1), the nearest winning; the face's flags ride on its corners.
WGSL = """
struct U {
    m0: vec4<f32>, m1: vec4<f32>, m2: vec4<f32>,    // the attitude, row by row
    cam: vec4<f32>,                                  // cx, cy, scale, aspect
    cam2: vec4<f32>,                                 // distance, width, height, -
    near: vec4<f32>,                                 // w at the nearest, 1 / its span, -, -
};
@group(0) @binding(0) var<uniform> u: U;

struct VOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) @interpolate(linear) ooz: f32,
    @location(1) @interpolate(flat) flags: u32,
};

@vertex
fn vs(@location(0) p: vec3<f32>, @location(1) flags: u32) -> VOut {
    let tx = dot(u.m0.xyz, p);
    let ty = dot(u.m1.xyz, p);
    let tz = dot(u.m2.xyz, p);
    let w = 1.0 / (u.cam2.x - tz);
    let sx = u.cam.x + u.cam.z * w * tx;
    let sy = u.cam.y - u.cam.z * u.cam.w * w * ty;
    var o: VOut;
    o.pos = vec4<f32>((sx + 0.5) / u.cam2.y * 2.0 - 1.0,
                      1.0 - (sy + 0.5) / u.cam2.z * 2.0,
                      clamp((u.near.x - w) * u.near.y, 0.0, 1.0), 1.0);
    o.ooz = w;
    o.flags = flags;
    return o;
}

struct FOut {
    @location(0) ooz: f32,
    @location(1) flags: u32,
};

@fragment
fn fs(i: VOut) -> FOut {
    var f: FOut;
    f.ooz = i.ooz;
    f.flags = i.flags;
    return f;
}
"""


#: device -> (bind group layout, pipeline): the shader compiled once a device.
_PIPELINES: weakref.WeakKeyDictionary = weakref.WeakKeyDictionary()
_PIPELINES_LOCK = threading.Lock()
#: The uniform's bytes: WGSL's struct U.
UNIFORM_BYTES = 96


def _pipeline(device):
    """The raster's bind group layout and render pipeline on `device`."""
    import wgpu
    with _PIPELINES_LOCK:
        got = _PIPELINES.get(device)
        if got is not None:
            return got
        shader = device.create_shader_module(code=WGSL)
        layout = device.create_bind_group_layout(entries=[{
            'binding': 0, 'visibility': wgpu.ShaderStage.VERTEX | wgpu.ShaderStage.FRAGMENT,
            'buffer': {'type': wgpu.BufferBindingType.uniform}}])
        pipeline = device.create_render_pipeline(
            layout=device.create_pipeline_layout(bind_group_layouts=[layout]),
            vertex={'module': shader, 'entry_point': 'vs', 'buffers': [
                {'array_stride': 12, 'step_mode': wgpu.VertexStepMode.vertex, 'attributes': [
                    {'format': wgpu.VertexFormat.float32x3, 'offset': 0, 'shader_location': 0}]},
                {'array_stride': 4, 'step_mode': wgpu.VertexStepMode.vertex, 'attributes': [
                    {'format': wgpu.VertexFormat.uint32, 'offset': 0, 'shader_location': 1}]}]},
            primitive={'topology': wgpu.PrimitiveTopology.triangle_list,
                       'cull_mode': wgpu.CullMode.none},
            depth_stencil={'format': wgpu.TextureFormat.depth32float,
                           'depth_write_enabled': True,
                           'depth_compare': wgpu.CompareFunction.less},
            fragment={'module': shader, 'entry_point': 'fs', 'targets': [
                {'format': wgpu.TextureFormat.r32float},
                {'format': wgpu.TextureFormat.r32uint}]})
        got = _PIPELINES[device] = (layout, pipeline)
        return got


def _release_gpu_raster(state):
    """Destroy a `GpuRaster`'s textures and buffers once, at close() or GC."""
    with state[0]:
        for old in state[2].values():
            destroy(*old)
        state[2].clear()
        if not state[1]:
            state[1] = True
            destroy(*state[3])
            state[3] = ()


def _release_gpu_crew(state):
    """Close every cached `GpuRaster` held by a `GpuCrew` once, at close() or GC."""
    with state[0]:
        rasters = state[1]
        state[1] = None
        if rasters is not None:
            for _solid, raster in rasters.values():
                raster.close()
            rasters.clear()


class GpuRaster:
    """One solid uploaded once; `raster()` as engine.raster for the whole frame, as arrays."""

    def __init__(self, solid, device):
        import wgpu

        from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
        self.device = device
        pos, idx, nrm = solid
        p = np.asarray(pos, float).reshape(-1, 3)
        t = np.asarray(idx, int).reshape(-1, 3)
        #: The body-frame normals in f64: a face's flags are the engine's own arithmetic.
        self.normals = np.asarray(nrm, float).reshape(-1, 3)
        #: How far out the model reaches: the depth buffer's range.
        self.reach = float(np.sqrt((p * p).sum(axis=1)).max())
        # Non-indexed, every corner its own vertex, so a face's flags ride on all three.
        corners = p[t].reshape(-1, 3)
        self.count = len(corners)
        self.corners = device.create_buffer_with_data(
            data=corners.astype(np.float32).tobytes(), usage=wgpu.BufferUsage.VERTEX)
        self.flags = device.create_buffer(
            size=4 * self.count, usage=wgpu.BufferUsage.VERTEX | wgpu.BufferUsage.COPY_DST)
        self.uniform = device.create_buffer(
            size=UNIFORM_BYTES, usage=wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST)
        layout, self.pipeline = _pipeline(device)
        self.group = device.create_bind_group(layout=layout, entries=[{
            'binding': 0, 'resource': {'buffer': self.uniform, 'offset': 0, 'size': UNIFORM_BYTES}}])
        self._targets = {}
        self._closed = False
        self._lock = threading.RLock()
        self._state = [self._lock, False, self._targets, (self.corners, self.flags, self.uniform)]
        self._finalizer = weakref.finalize(self, _release_gpu_raster, self._state)

    def _targets_for(self, width, height):
        got = self._targets.get((width, height))
        if got is None:
            import wgpu
            out = wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.COPY_SRC
            made = [self.device.create_texture(size=(width, height, 1), format=fmt, usage=use)
                    for fmt, use in ((wgpu.TextureFormat.r32float, out),
                                     (wgpu.TextureFormat.r32uint, out),
                                     (wgpu.TextureFormat.depth32float,
                                      wgpu.TextureUsage.RENDER_ATTACHMENT))]
            for old in self._targets.values():
                destroy(*old)
            self._targets.clear()                  # one size at a time: the window's
            got = self._targets[(width, height)] = (
                made[0], made[1], made[2],
                made[0].create_view(), made[1].create_view(), made[2].create_view())
        return got

    def close(self):
        with self._lock:
            self._closed = True
            self._finalizer()

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()
        return False

    def _face_flags(self, m, beam, sun_min):
        """Each face's (flat, lit) as engine.raster decides them, in f64."""
        from coaxial.model.blocks import numpy as np
        lx, ly, lz = beam if beam else (0.0, 0.0, 1.0)
        bx, by, bz = self.normals[:, 0], self.normals[:, 1], self.normals[:, 2]
        nx = m[0] * bx + m[1] * by + m[2] * bz
        ny = m[3] * bx + m[4] * by + m[5] * bz
        nz = m[6] * bx + m[7] * by + m[8] * bz
        flip = nz < 0.0
        nx, ny, nz = np.where(flip, -nx, nx), np.where(flip, -ny, ny), np.where(flip, -nz, nz)
        lit = (bz > 0.0) & (nx * lx + ny * ly + nz * lz > sun_min)
        flat = (bz > engine.FLAT_Z) | (bz < -engine.FLAT_Z)
        return np.repeat(flat.astype(np.uint32) | (lit.astype(np.uint32) << 1), 3)

    def raster(self, m, cam, beam=None, sun_min=0.0):
        """(depth, top, sun) at `cam`'s samples - the fine camera - as (height, width) arrays."""
        import wgpu

        from coaxial.model.blocks import numpy as np
        width, height, distance = cam['width'], cam['height'], cam['distance']
        near, far = 1.0 / max(1e-3, distance - self.reach), 1.0 / max(2e-3, distance + self.reach)
        with self._lock:
            if self._closed:
                raise RigError('the GPU raster is closed')
            queue = self.device.queue
            queue.write_buffer(self.uniform, 0, np.array(
                [m[0], m[1], m[2], 0.0, m[3], m[4], m[5], 0.0, m[6], m[7], m[8], 0.0,
                 cam['cx'], cam['cy'], cam['scale'], cam.get('aspect', 0.5),
                 distance, width, height, 0.0, near, 1.0 / (near - far), 0.0, 0.0],
                np.float32).tobytes())
            queue.write_buffer(self.flags, 0, self._face_flags(m, beam, sun_min).tobytes())
            depth_t, flag_t, _z_t, depth_v, flag_v, z_v = self._targets_for(width, height)
            encoder = self.device.create_command_encoder()
            colour = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store,
                      'clear_value': (0, 0, 0, 0)}
            rp = encoder.begin_render_pass(
                color_attachments=[dict(colour, view=depth_v),
                                   dict(colour, view=flag_v)],
                depth_stencil_attachment={'view': z_v, 'depth_clear_value': 1.0,
                                          'depth_load_op': wgpu.LoadOp.clear,
                                          'depth_store_op': wgpu.StoreOp.store})
            rp.set_pipeline(self.pipeline)
            rp.set_bind_group(0, self.group)
            rp.set_vertex_buffer(0, self.corners)
            rp.set_vertex_buffer(1, self.flags)
            rp.draw(self.count)
            rp.end()
            queue.submit([encoder.finish()])
            depth = read(queue, depth_t, width, height, np.float32)
            flags = read(queue, flag_t, width, height, np.uint32)
        return depth, (flags & 1).astype(np.uint8), ((flags >> 1) & 1).astype(np.uint8)


#: Solids a crew keeps on the card: the board's levels of detail and a page's own.
SOLIDS_KEPT = 12


class GpuCrew:
    """`crew.Crew`'s calls, the raster on the GPU and the cells in this process: nothing to
    spawn, and any solid drawn - uploaded the first time it is seen, kept by identity."""

    def __init__(self, solids=(), art=None, found=None):
        found = found or adapter()
        if found is None:
            raise RigError('no GPU to draw on')
        self.device = device_of(found)
        self.art = art
        self.name = found.info.get('device', 'GPU')
        self._lock = threading.RLock()
        #: id -> (solid, its GpuRaster): the solid held so its id stays its own.
        self.rasters: dict | None = {}
        self._state = [self._lock, self.rasters]
        self._finalizer = weakref.finalize(self, _release_gpu_crew, self._state)
        try:
            for solid in solids:
                self._raster_of(solid)
        except BaseException:
            self.close()
            raise
        #: A frame drawn and not yet collected - `Crew`'s pipelining, drawn at submit.
        self.pending = 0
        self._frame = None

    def _raster_of(self, solid):
        with self._lock:
            if self.rasters is None:
                raise RigError('the crew is closed')
            got = self.rasters.get(id(solid))
            if got is not None and got[0] is solid:
                return got[1]
            if got is not None:
                got[1].close()
            if len(self.rasters) >= SOLIDS_KEPT:
                for _solid, raster in self.rasters.values():
                    raster.close()
                self.rasters.clear()
            got = self.rasters[id(solid)] = (solid, GpuRaster(solid, self.device))
            return got[1]

    def holds(self, solid):
        """Always: a solid not on the card yet is uploaded when it is drawn."""
        return self.rasters is not None

    def close(self):
        """The crew's rasters let go, and the frame drawn and not collected with them: closed, nothing is in flight."""
        with self._lock:
            self.rasters, self.pending, self._frame = None, 0, None
            self._finalizer()

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()
        return False

    def submit(self, solid, m, cam, beam, sun_min, shading):
        """This frame, drawn: the GPU's raster, folded and shaded here."""
        with self._lock:
            if self.pending:
                raise RigError('a frame is in flight; collect it first')
            depth, top, sun = self._raster_of(solid).raster(m, engine.fine(cam), beam, sun_min)
            self._frame = crewmod.cells(depth, top, sun, m, cam, (0, cam['height']), shading,
                                        face_art=self.art)
            self.pending = 1

    def collect(self):
        """The frame `submit` drew, as `Crew.collect` hands it over."""
        with self._lock:
            if not self.pending:
                raise RigError('nothing is in flight')
            self.pending = 0
            frame, self._frame = self._frame, None
            return frame

    def raster(self, solid, m, cam, beam=None, sun_min=0.0):
        """(depth, top, sun, coverage, reached) at cell resolution for the whole frame."""
        with self._lock:
            self.submit(solid, m, cam, beam, sun_min, None)
            return self.collect()

    def frame(self, solid, m, cam, beam, sun_min, shading):
        """(depth, coverage, reached, classes, levels, bare, seed) for the whole frame."""
        with self._lock:
            self.submit(solid, m, cam, beam, sun_min, shading)
            return self.collect()


def card_crew(solids=(), art=None):
    """A `GpuCrew` where a card answers, else None: for a page that otherwise draws in its
    own process."""
    found = adapter()
    if found is None:
        return None
    try:
        return GpuCrew(solids, art, found)
    except (RigError, RuntimeError, OSError):
        return None


def crew_for(solids, art=None, workers=None):
    """A `GpuCrew` where a card answers, else `crew.Crew`'s processes."""
    return card_crew(solids, art) or crewmod.Crew(solids, art, workers)
