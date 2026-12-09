"""GPU camera-shutter motion blur for 3D world scenery (trees, houses, gates, cars) and ground grid.

Uses wgpu on the active LitRaster device:
1. Pass 1 draws depth-tested crisp live 3D edges (ground + scenery) in homogeneous clip space so
   hardware clips segments crossing behind the eye cleanly.
2. Pass 2 draws 23 stratified instanced temporal shutter slices into an `rgba16float` additive
   accumulation target, tracing curved camera turns and radial forward optical flow in each
   object's true RGB color.
3. Pass 3 resolves dot-level blue-noise stochastic exposure directly into cell-resolution Braille
   bitmasks and quantized true-color cell inks (leaving live edges single-dot crisp).
"""
import math
import threading

from coaxial.graphics.gpu_lit import _destroy, _read
from coaxial.graphics.lit import FLOOR_INK
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y, NOISE
from coaxial.graphics import scenery
from machine.aircraft import grounds

#: Temporal shutter slices accumulated in Pass 2 (23 blurred slices + 1 live slice = 24 total).
BLUR_SLICES = 23
#: Maximum cached static scenery vertex buffers held on the GPU.
MAX_VB_CACHE = 16
#: Minimum optical-flow camera displacement / speed bounds and camera-cut safety thresholds.
CUT_DIST_M = 3.5
CUT_YAW_DEG = 35.0
MAX_CRAFT_LAG_M = 0.45
MIN_DT_S = 0.004
MAX_DT_S = 0.30

WORLD_LIVE_WGSL = """
struct U {
    m0: vec4<f32>, m1: vec4<f32>, m2: vec4<f32>,
    mp0: vec4<f32>, mp1: vec4<f32>, mp2: vec4<f32>,
    centre: vec4<f32>,
    cprev: vec4<f32>,
    cam: vec4<f32>,   // cx, cy, scale, aspect
    cam2: vec4<f32>,  // distance, width, height, shutter
    misc: vec4<f32>,  // near_m, far_size, far_ink, slices
};
@group(0) @binding(0) var<uniform> u: U;

struct VOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) col: vec3<f32>,
    @location(1) kind_depth: vec2<f32>,
};

@vertex
fn vs(@location(0) p: vec3<f32>, @location(1) col_kind: vec4<f32>) -> VOut {
    let q = p - u.centre.xyz;
    let tx = dot(u.m0.xyz, q);
    let ty = dot(u.m1.xyz, q);
    let tz = dot(u.m2.xyz, q);
    let cw = u.cam2.x - tz;
    let nx0 = ((u.cam.x + 0.5) / u.cam2.y) * 2.0 - 1.0;
    let ny0 = 1.0 - ((u.cam.y + 0.5) / u.cam2.z) * 2.0;
    let cx = nx0 * cw + (2.0 * u.cam.z / u.cam2.y) * tx;
    let cy = ny0 * cw + (2.0 * u.cam.z * u.cam.w / u.cam2.z) * ty;
    let near_z = u.misc.x;
    let far_z = 2000.0;
    let cz = (cw - near_z) * (far_z / (far_z - near_z));
    var o: VOut;
    o.pos = vec4<f32>(cx, cy, cz, cw);
    o.col = col_kind.rgb;
    o.kind_depth = vec2<f32>(col_kind.w, cw);
    return o;
}

@fragment
fn fs(i: VOut) -> @location(0) vec4<f32> {
    let size = u.cam2.x / max(i.kind_depth.y, 1e-4);
    if (i.kind_depth.x > 0.5) {
        if (size < u.misc.y) { discard; }
        let t = clamp((size - u.misc.y) / max(1.0 - u.misc.y, 1e-4), 0.0, 1.0);
        let share = u.misc.z + (1.0 - u.misc.z) * t;
        return vec4<f32>(i.col * share, 1.0);
    }
    let share = 0.2 + 0.8 * clamp(size, 0.0, 1.0);
    return vec4<f32>(i.col * share, 0.5);
}
"""

WORLD_ACCUM_WGSL = """
struct U {
    m0: vec4<f32>, m1: vec4<f32>, m2: vec4<f32>,
    mp0: vec4<f32>, mp1: vec4<f32>, mp2: vec4<f32>,
    centre: vec4<f32>,
    cprev: vec4<f32>,
    cam: vec4<f32>,
    cam2: vec4<f32>,
    misc: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: U;

struct VOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) col: vec3<f32>,
    @location(1) kind_depth: vec2<f32>,
    @location(2) @interpolate(flat) weight: f32,
};

@vertex
fn vs(@location(0) p: vec3<f32>, @location(1) col_kind: vec4<f32>,
      @builtin(instance_index) k: u32) -> VOut {
    let frac = (f32(k) + 1.0) / max(u.misc.w, 1.0);
    let tau = frac * u.cam2.w;
    let ct = mix(u.centre.xyz, u.cprev.xyz, tau);
    let rm0 = mix(u.m0.xyz, u.mp0.xyz, tau);
    let rm1 = mix(u.m1.xyz, u.mp1.xyz, tau);
    let rm2 = mix(u.m2.xyz, u.mp2.xyz, tau);
    let q = p - ct;
    let tx = dot(rm0, q);
    let ty = dot(rm1, q);
    let tz = dot(rm2, q);
    let cw = u.cam2.x - tz;
    let nx0 = ((u.cam.x + 0.5) / u.cam2.y) * 2.0 - 1.0;
    let ny0 = 1.0 - ((u.cam.y + 0.5) / u.cam2.z) * 2.0;
    let cx = nx0 * cw + (2.0 * u.cam.z / u.cam2.y) * tx;
    let cy = ny0 * cw + (2.0 * u.cam.z * u.cam.w / u.cam2.z) * ty;
    let near_z = u.misc.x;
    let far_z = 2000.0;
    let cz = (cw - near_z) * (far_z / (far_z - near_z));
    var o: VOut;
    o.pos = vec4<f32>(cx, cy, cz, cw);
    o.col = col_kind.rgb;
    o.kind_depth = vec2<f32>(col_kind.w, cw);
    o.weight = exp(-2.7 * frac);
    return o;
}

@fragment
fn fs(i: VOut) -> @location(0) vec4<f32> {
    let size = u.cam2.x / max(i.kind_depth.y, 1e-4);
    if (i.kind_depth.x > 0.5) {
        if (size < u.misc.y) { discard; }
        let t = clamp((size - u.misc.y) / max(1.0 - u.misc.y, 1e-4), 0.0, 1.0);
        let share = u.misc.z + (1.0 - u.misc.z) * t;
        let w = i.weight * (0.40 + 0.60 * t);
        return vec4<f32>(i.col * share * w, w);
    }
    // Keep distant horizon ground calm while streaking foreground rushing floor lines cleanly.
    let fg = smoothstep(0.22, 0.78, size);
    if (fg < 0.02) { discard; }
    let share = 0.2 + 0.8 * clamp(size, 0.0, 1.0);
    let w = i.weight * fg * 0.65;
    return vec4<f32>(i.col * share * w, w);
}
"""

WORLD_RESOLVE_WGSL = """
@group(0) @binding(0) var live_tex: texture_2d<f32>;
@group(0) @binding(1) var accum_tex: texture_2d<f32>;
@group(0) @binding(2) var noise_tex: texture_2d<f32>;

@vertex
fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4<f32> {
    let x = f32((vi << 1u) & 2u) * 2.0 - 1.0;
    let y = 1.0 - f32(vi & 2u) * 2.0;
    return vec4<f32>(x, y, 0.0, 1.0);
}

@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let cx = i32(pos.x);
    let cy = i32(pos.y);
    let x0 = cx * 2;
    let y0 = cy * 4;
    var bits = array<u32, 8>(1u, 8u, 2u, 16u, 4u, 32u, 64u, 128u);
    var live_mask = 0u;
    var live_rgb = vec3<f32>(0.0);
    var live_prio = 0.0;
    var live_n = 0.0;
    var blur_mask = 0u;
    var blur_rgb = vec3<f32>(0.0);
    var blur_w = 0.0;
    for (var k = 0u; k < 8u; k = k + 1u) {
        let dx = i32(k & 1u);
        let dy = i32(k >> 1u);
        let q = vec2<i32>(x0 + dx, y0 + dy);
        let lv = textureLoad(live_tex, q, 0);
        if (lv.a > 0.1) {
            live_mask = live_mask | bits[k];
            if (lv.a > live_prio + 0.1) {
                live_prio = lv.a;
                live_rgb = lv.rgb;
                live_n = 1.0;
            } else if (lv.a >= live_prio - 0.1) {
                live_rgb = live_rgb + lv.rgb;
                live_n = live_n + 1.0;
            }
        } else {
            let ac = textureLoad(accum_tex, q, 0);
            if (ac.a > 0.08) {
                let dens = 1.0 - exp(-0.82 * ac.a);
                let bn = textureLoad(noise_tex, vec2<i32>(q.x & 63, q.y & 63), 0).x;
                if (dens > 0.17 && pow(dens, 1.05) > bn) {
                    blur_mask = blur_mask | bits[k];
                    let true_col = ac.rgb / max(ac.a, 1e-5);
                    let fade = 0.22 + 0.68 * dens;
                    blur_rgb = blur_rgb + true_col * fade * ac.a;
                    blur_w = blur_w + ac.a;
                }
            }
        }
    }
    if (live_mask != 0u) {
        return vec4<f32>(clamp(live_rgb / max(live_n, 1.0), vec3<f32>(0.0), vec3<f32>(1.0)),
                         f32(live_mask) / 255.0);
    }
    if (blur_mask != 0u) {
        // Quantize blur tails cleanly so adjacent streaked cells merge into single ANSI runs.
        let c = clamp(blur_rgb / max(blur_w, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0));
        let q = round(c * 8.0) / 8.0;
        return vec4<f32>(q, f32(blur_mask) / 255.0);
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
"""

_UNPACK_BITS = None
_STATE = {}


def _bits_mask():
    global _UNPACK_BITS
    if _UNPACK_BITS is None:
        from coaxial.model.blocks import numpy as np
        _UNPACK_BITS = np.array(
            [[BRAILLE_BITS[lane][y] for lane in range(DOTS_X)] for y in range(DOTS_Y)],
            dtype=np.uint8)[None, :, None, :]
    return _UNPACK_BITS


def _pack_world_vertices(gate, line_, field):
    """Interleaved `(N*2, 7)` float32 `(x, y, z, r, g, b, kind)` for ground grid + scenery edges."""
    from coaxial.model.blocks import numpy as np
    g_ends = np.asarray(scenery.grid()[0], np.float32).reshape(-1, 3)
    g_col = np.broadcast_to(
        np.array([FLOOR_INK[0] / 255.0, FLOOR_INK[1] / 255.0, FLOOR_INK[2] / 255.0, 0.0], np.float32),
        (len(g_ends), 4))
    g_v = np.concatenate([g_ends, g_col], axis=1)

    s_ends, s_inks = scenery.edges(gate, line_, field)
    s_ends_f = np.asarray(s_ends, np.float32).reshape(-1, 3)
    if len(s_ends_f) == 0:
        return np.ascontiguousarray(g_v, np.float32)
    pal = np.asarray(list(scenery.INKS.values()), np.float32) / 255.0
    edge_rgb = np.repeat(pal[np.asarray(s_inks, np.int32)], 2, axis=0)
    ones = np.ones((len(s_ends_f), 1), np.float32)
    s_v = np.concatenate([s_ends_f, edge_rgb, ones], axis=1)
    return np.ascontiguousarray(np.vstack([g_v, s_v]), np.float32)


class WorldBlur:
    """GPU 24-slice true-color shutter motion-blur renderer sharing `LitRaster`'s `wgpu` device."""

    def __init__(self, device):
        import wgpu
        from coaxial.model.blocks import numpy as np
        self.device = device
        self._lock = threading.RLock()
        self._closed = False
        self._targets: dict = {}
        self._vb_cache: dict = {}

        self.uniform = device.create_buffer(
            size=176, usage=wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST)
        u_layout = device.create_bind_group_layout(entries=[{
            'binding': 0, 'visibility': wgpu.ShaderStage.VERTEX | wgpu.ShaderStage.FRAGMENT,
            'buffer': {'type': wgpu.BufferBindingType.uniform}}])
        self.u_group = device.create_bind_group(layout=u_layout, entries=[{
            'binding': 0, 'resource': {'buffer': self.uniform, 'offset': 0, 'size': 176}}])
        vbuf = [{'array_stride': 28, 'step_mode': wgpu.VertexStepMode.vertex, 'attributes': [
            {'format': wgpu.VertexFormat.float32x3, 'offset': 0, 'shader_location': 0},
            {'format': wgpu.VertexFormat.float32x4, 'offset': 12, 'shader_location': 1}]}]
        pipe_layout = device.create_pipeline_layout(bind_group_layouts=[u_layout])

        live_mod = device.create_shader_module(code=WORLD_LIVE_WGSL)
        self.live_pipe = device.create_render_pipeline(
            layout=pipe_layout,
            vertex={'module': live_mod, 'entry_point': 'vs', 'buffers': vbuf},
            primitive={'topology': wgpu.PrimitiveTopology.line_list},
            depth_stencil={'format': wgpu.TextureFormat.depth32float,
                           'depth_write_enabled': True,
                           'depth_compare': wgpu.CompareFunction.less_equal},
            fragment={'module': live_mod, 'entry_point': 'fs', 'targets': [
                {'format': wgpu.TextureFormat.rgba8unorm}]})

        acc_mod = device.create_shader_module(code=WORLD_ACCUM_WGSL)
        add_blend = {'src_factor': wgpu.BlendFactor.one, 'dst_factor': wgpu.BlendFactor.one,
                     'operation': wgpu.BlendOperation.add}
        self.acc_pipe = device.create_render_pipeline(
            layout=pipe_layout,
            vertex={'module': acc_mod, 'entry_point': 'vs', 'buffers': vbuf},
            primitive={'topology': wgpu.PrimitiveTopology.line_list},
            fragment={'module': acc_mod, 'entry_point': 'fs', 'targets': [
                {'format': wgpu.TextureFormat.rgba16float,
                 'blend': {'color': add_blend, 'alpha': add_blend}}]})

        noise_arr = np.ascontiguousarray(np.asarray(NOISE, np.float32) / 4096.0)
        self.noise_tex = device.create_texture(
            size=(64, 64, 1), format=wgpu.TextureFormat.r32float,
            usage=wgpu.TextureUsage.TEXTURE_BINDING | wgpu.TextureUsage.COPY_DST)
        device.queue.write_texture(
            {'texture': self.noise_tex}, noise_arr.tobytes(),
            {'bytes_per_row': 64 * 4, 'rows_per_image': 64}, (64, 64, 1))

        res_mod = device.create_shader_module(code=WORLD_RESOLVE_WGSL)
        unfilt = {'sample_type': wgpu.TextureSampleType.unfilterable_float,
                  'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}
        filt = {'sample_type': wgpu.TextureSampleType.float,
                'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}
        self.res_layout = device.create_bind_group_layout(entries=[
            {'binding': 0, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': filt},
            {'binding': 1, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': unfilt},
            {'binding': 2, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': unfilt}])
        self.res_pipe = device.create_render_pipeline(
            layout=device.create_pipeline_layout(bind_group_layouts=[self.res_layout]),
            vertex={'module': res_mod, 'entry_point': 'vs', 'buffers': []},
            primitive={'topology': wgpu.PrimitiveTopology.triangle_list,
                       'cull_mode': wgpu.CullMode.none},
            fragment={'module': res_mod, 'entry_point': 'fs', 'targets': [
                {'format': wgpu.TextureFormat.rgba8unorm}]})

    def _vb_for(self, gate, line_, field):
        import wgpu
        ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
        cache_key = (gate, bool(line_), ways if isinstance(ways, tuple) else None, id(field))
        got = self._vb_cache.get(cache_key)
        if got is not None and (ways is None or isinstance(ways, tuple)):
            return got
        verts = _pack_world_vertices(gate, line_, field)
        buf = self.device.create_buffer_with_data(
            data=verts.tobytes(), usage=wgpu.BufferUsage.VERTEX)
        entry = (buf, len(verts))
        if ways is None or isinstance(ways, tuple):
            while len(self._vb_cache) >= MAX_VB_CACHE:
                old_k = next(iter(self._vb_cache))
                _destroy(self._vb_cache.pop(old_k)[0])
            self._vb_cache[cache_key] = entry
        return entry

    def _targets_for(self, width: int, height: int):
        key = (width, height)
        got = self._targets.get(key)
        if got is not None:
            return got
        import wgpu
        w_px, h_px = width * DOTS_X, height * DOTS_Y
        for old in self._targets.values():
            _destroy(*old[:4])
        self._targets.clear()
        att_tex = wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.TEXTURE_BINDING
        live_t = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba8unorm, usage=att_tex)
        acc_t = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba16float, usage=att_tex)
        z_t = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.depth32float,
            usage=wgpu.TextureUsage.RENDER_ATTACHMENT)
        cell_t = self.device.create_texture(
            size=(width, height, 1), format=wgpu.TextureFormat.rgba8unorm,
            usage=wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.COPY_SRC)
        res_group = self.device.create_bind_group(layout=self.res_layout, entries=[
            {'binding': 0, 'resource': live_t.create_view()},
            {'binding': 1, 'resource': acc_t.create_view()},
            {'binding': 2, 'resource': self.noise_tex.create_view()}])
        got = self._targets[key] = (live_t, acc_t, z_t, cell_t, res_group)
        return got

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            for old in self._targets.values():
                _destroy(*old[:4])
            self._targets.clear()
            for buf, _n in self._vb_cache.values():
                _destroy(buf)
            self._vb_cache.clear()
            _destroy(self.uniform, self.noise_tex)

    def render(self, m, centre, m_prev, centre_prev, cam, width: int, height: int,
               gate=None, line_=False, field=None, shutter: float = 0.0):
        """Return `[(dots, ink)]` for `lit.braille` combining live + GPU motion-blurred ground & scenery."""
        import wgpu
        from coaxial.model.blocks import numpy as np
        field = grounds if field is None else field
        with self._lock:
            if self._closed:
                return None
            vbuf, vcount = self._vb_for(gate, line_, field)
            temp_vb = (vbuf, vcount) not in self._vb_cache.values()
            try:
                live_t, acc_t, z_t, cell_t, res_group = self._targets_for(width, height)
                mf = tuple(np.asarray(m, float).ravel())
                mpf = tuple(np.asarray(m_prev, float).ravel())
                u_data = np.concatenate([
                    np.asarray(mf[0:3] + (0.0,) + mf[3:6] + (0.0,) + mf[6:9] + (0.0,)),
                    np.asarray(mpf[0:3] + (0.0,) + mpf[3:6] + (0.0,) + mpf[6:9] + (0.0,)),
                    list(centre) + [0.0], list(centre_prev) + [0.0],
                    [cam['cx'], cam['cy'], cam['scale'], cam.get('aspect', 0.5)],
                    [cam['distance'], cam['width'], cam['height'], max(0.0, float(shutter))],
                    [scenery.NEAR_M, scenery.FAR_SIZE, scenery.FAR_INK, float(BLUR_SLICES)],
                ]).astype(np.float32)
                self.device.queue.write_buffer(self.uniform, 0, u_data)
                enc = self.device.create_command_encoder()
                clr = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store,
                       'clear_value': (0, 0, 0, 0)}

                # Pass 1: crisp depth-tested live edges.
                rp1 = enc.begin_render_pass(
                    color_attachments=[dict(clr, view=live_t.create_view())],
                    depth_stencil_attachment={'view': z_t.create_view(), 'depth_clear_value': 1.0,
                                              'depth_load_op': wgpu.LoadOp.clear,
                                              'depth_store_op': wgpu.StoreOp.store})
                rp1.set_pipeline(self.live_pipe)
                rp1.set_bind_group(0, self.u_group)
                rp1.set_vertex_buffer(0, vbuf)
                rp1.draw(vcount)
                rp1.end()

                # Pass 2: 23-slice instanced true-color shutter accumulation (cleared even when static).
                rp2 = enc.begin_render_pass(color_attachments=[dict(clr, view=acc_t.create_view())])
                if shutter > 0.01:
                    rp2.set_pipeline(self.acc_pipe)
                    rp2.set_bind_group(0, self.u_group)
                    rp2.set_vertex_buffer(0, vbuf)
                    rp2.draw(vcount, BLUR_SLICES)
                rp2.end()

                # Pass 3: cell-resolution Braille bitmask + quantized true-color resolve.
                rp3 = enc.begin_render_pass(color_attachments=[dict(clr, view=cell_t.create_view())])
                rp3.set_pipeline(self.res_pipe)
                rp3.set_bind_group(0, res_group)
                rp3.draw(3)
                rp3.end()

                self.device.queue.submit([enc.finish()])
                packed = _read(self.device.queue, cell_t, width, height, np.uint8).reshape(height, width, 4)
            finally:
                if temp_vb:
                    _destroy(vbuf)
        mask = packed[..., 3]
        dots = ((mask[:, None, :, None] & _bits_mask()) > 0).reshape(height * DOTS_Y, width * DOTS_X)
        ink = packed[..., :3].astype(float)
        return [(dots, ink)]


def world_blur_for(lit):
    """Lazily attach a shared `WorldBlur` pipeline to `lit` (`gpu.LitRaster`), or return None on CPU."""
    if lit is None or not hasattr(lit, 'device'):
        return None
    wb = getattr(lit, '_world_blur', None)
    if wb is None:
        wb = lit.attach(WorldBlur(lit.device))
        lit._world_blur = wb
    return wb


def step_motion(pose, positions, m, centre, yaw: float, clock: float, gate=None):
    """Track per-frame camera & craft pose to compute `(craft_motion, world_motion)` for GPU shutter blur.

    Returns `(craft_motion, (m_prev, centre_prev, world_shutter))` where `craft_motion` is
    `(pos_prev, m_prev_craft, centre_prev_craft, craft_shutter)` or `None` when static/fresh.
    """
    from coaxial.model.blocks import numpy as np
    vel = pose.get('vel')
    vx, vy, vz = (float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else (0.0, 0.0, 0.0)
    speed = math.hypot(vx, vy, vz)
    turn = np.asarray(pose['turn'], float)
    pos_f32 = np.ascontiguousarray(positions, np.float32).reshape(-1, 3)
    m_arr = np.asarray(m, float).ravel()
    c_arr = np.asarray(centre, float).ravel()
    t = float(clock)

    prev = _STATE.get('last')
    craft_motion = None
    m_prev, c_prev, world_shutter = m_arr, c_arr, 0.0

    if prev is not None:
        dt = t - prev['t']
        if MIN_DT_S < dt < MAX_DT_S:
            dyaw = ((float(yaw) - prev['yaw'] + 180.0) % 360.0 - 180.0)
            dyaw_s = abs(dyaw) / dt
            dc = c_arr - prev['centre']
            c_dist = float(np.linalg.norm(dc))
            if c_dist <= CUT_DIST_M and abs(dyaw) <= CUT_YAW_DEG:
                pvx, pvy, pvz = prev['vel']
                acc = math.hypot(vx - pvx, vy - pvy, vz - pvz) / dt
                rot_rate = float(np.abs(turn - prev['turn']).sum()) / dt
                cam_speed = c_dist / dt
                # World shutter scales cleanly from subtle at cruise to rich optical flow at sprint/turns.
                w_drive = max(
                    max(0.0, (cam_speed - 1.0) / 7.5),
                    max(0.0, (dyaw_s - 10.0) / 85.0),
                    (0.75 if gate is not None else 0.45) * max(0.0, (speed - 1.5) / 8.0),
                )
                if w_drive >= 0.05:
                    # Cinema 180-220 deg shutter exposure: silky radial blur without blocky buildup.
                    exposure = min(1.05, 0.58 + 0.45 * min(1.0, w_drive))
                    m_prev = m_arr + (prev['m'] - m_arr) * exposure
                    c_prev = c_arr + (prev['centre'] - c_arr) * exposure
                    world_shutter = min(1.0, 0.35 + 0.65 * min(1.0, w_drive))

                c_drive = min(1.0, max(
                    max(0.0, (speed - 1.2) / 7.0),
                    max(0.0, (rot_rate - 0.5) / 3.8),
                    max(0.0, (acc - 2.0) / 10.0),
                    max(0.0, (dyaw_s - 14.0) / 85.0),
                ))
                if c_drive >= 0.06 and prev['pos'].shape == pos_f32.shape:
                    dp = prev['pos'] - pos_f32
                    max_dp = float(np.linalg.norm(dp, axis=1).max()) if len(dp) else 0.0
                    if max_dp <= 2.5:
                        scale_p = min(1.0, MAX_CRAFT_LAG_M / max(max_dp, 1e-6))
                        # In chase cam, blend modest camera lag so high-speed sprints get true-color
                        # shutter blur on the craft body & rotors without detaching.
                        lag = 0.42 if gate is not None else 1.0
                        c_craft = c_arr + (prev['centre'] - c_arr) * lag
                        m_craft = m_arr + (prev['m'] - m_arr) * lag
                        p_prev_clamped = pos_f32 + dp * scale_p
                        craft_motion = (p_prev_clamped, m_craft, c_craft,
                                        min(1.0, 0.55 + 0.45 * c_drive))

    _STATE['last'] = {
        't': t, 'm': m_arr.copy(), 'centre': c_arr.copy(), 'yaw': float(yaw),
        'vel': (vx, vy, vz), 'turn': turn.copy(), 'pos': pos_f32.copy(),
    }
    return craft_motion, (m_prev, c_prev, world_shutter)


def reset_motion():
    """Clear stored temporal shutter history (used by tests and view resets)."""
    _STATE.clear()
