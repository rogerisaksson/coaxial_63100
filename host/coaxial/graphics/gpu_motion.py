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
from coaxial.graphics.gpu_motion_wgsl import WORLD_ACCUM_WGSL, WORLD_LIVE_WGSL, WORLD_RESOLVE_WGSL
from coaxial.graphics.lit import FLOOR_INK, project
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y, NOISE
from coaxial.graphics import scenery
from machine.aircraft import grounds

#: Symmetric Gaussian shutter slices accumulated in Pass 2 (`[-0.45, +0.55]` centered on live frame).
BLUR_SLICES = 15
#: Maximum cached static scenery vertex buffers held on the GPU.
MAX_VB_CACHE = 16
#: Camera-cut guards, craft velocity blur clamp (dots), and valid frame-delta bounds.
CUT_DIST_M = 3.5
CUT_YAW_DEG = 35.0
MAX_CRAFT_VEL_PX = 6.0
MIN_DT_S = 0.004
MAX_DT_S = 0.30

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


def step_motion(pose, cam, m, centre, yaw: float, clock: float, gate=None):
    """Track per-frame camera & craft motion to compute `(craft_vel_px, (m_prev, c_prev, world_shutter))`.

    `craft_vel_px` is `(vx_px, vy_px)` in Braille dots for `LitRaster`'s post-FSAA directional blur
    shader (or `None` when static/fresh), keeping 16x spatial FSAA completely untouched.
    """
    from coaxial.model.blocks import numpy as np
    vel = pose.get('vel')
    vx, vy, vz = (float(vel[0]), float(vel[1]), float(vel[2])) if vel is not None else (0.0, 0.0, 0.0)
    speed = math.hypot(vx, vy, vz)
    turn = np.asarray(pose['turn'], float)
    at = np.asarray(pose['at'], float).ravel()
    m_arr = np.asarray(m, float).ravel()
    c_arr = np.asarray(centre, float).ravel()
    t = float(clock)

    prev = _STATE.get('last')
    craft_vel = None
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
                # Tight 180-deg cinema shutter for foreground/midground rushing scenery & ground.
                w_drive = max(
                    max(0.0, (cam_speed - 1.2) / 7.5),
                    max(0.0, (dyaw_s - 12.0) / 85.0),
                    (0.75 if gate is not None else 0.45) * max(0.0, (speed - 1.8) / 8.0),
                )
                if w_drive >= 0.06:
                    exposure = min(0.72, 0.36 + 0.36 * min(1.0, w_drive))
                    m_prev = m_arr + (prev['m'] - m_arr) * exposure
                    c_prev = c_arr + (prev['centre'] - c_arr) * exposure
                    world_shutter = min(1.0, 0.45 + 0.55 * min(1.0, w_drive))

                c_drive = min(1.0, max(
                    max(0.0, (speed - 1.5) / 7.5),
                    max(0.0, (rot_rate - 0.7) / 4.0),
                    max(0.0, (acc - 2.4) / 10.0),
                    max(0.0, (dyaw_s - 16.0) / 85.0),
                ))
                if c_drive >= 0.08 and cam is not None:
                    pts = np.asarray([at, prev['at']], float)
                    sx, sy, sw = project(pts, m_arr, cam, c_arr)
                    if sw[0] > 0.0 and sw[1] > 0.0:
                        dvx, dvy = float(sx[0] - sx[1]), float(sy[0] - sy[1])
                        mag = math.hypot(dvx, dvy)
                        if 0.4 <= mag <= 24.0:
                            scale_v = min(MAX_CRAFT_VEL_PX, max(1.8, mag * 0.75 + 1.8 * c_drive)) / mag
                            craft_vel = (dvx * scale_v, dvy * scale_v)
                        elif rot_rate >= 1.2:
                            # Fast in-place flip/roll: soft horizontal-tilted motion streak.
                            rlen = min(4.5, 1.4 + 0.7 * rot_rate)
                            craft_vel = (rlen, 0.35 * rlen)

    _STATE['last'] = {
        't': t, 'm': m_arr.copy(), 'centre': c_arr.copy(), 'yaw': float(yaw),
        'vel': (vx, vy, vz), 'turn': turn.copy(), 'at': at.copy(),
    }
    return craft_vel, (m_prev, c_prev, world_shutter)


def reset_motion():
    """Clear stored temporal shutter history (used by tests and view resets)."""
    _STATE.clear()
