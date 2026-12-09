"""Fine-scanline true-color GPU motion blur sharing `LitRaster`'s `wgpu` device.

Leaves live 16x Super-RGSS FSAA craft rasters, live 1-dot Bresenham floor grids, and live 1-dot
scenery lines completely untouched, emitting only fine hairline true-color motion-blur streaks
strictly in vacated Braille cells (never chunky blocks, never dark shadows).
"""
import math
import threading

from coaxial.graphics.gpu_lit import _destroy, _read
from coaxial.graphics.gpu_motion_wgsl import MOTION_RESOLVE_WGSL, WORLD_ACCUM_WGSL
from coaxial.graphics.lit import FLOOR_INK, project
from coaxial.graphics.raster import BRAILLE_BITS, DOTS_X, DOTS_Y, NOISE
from coaxial.graphics import scenery
from machine.aircraft import grounds

#: Stratified world shutter slices accumulated on the GPU when moving.
BLUR_SLICES = 16
#: Maximum cached static scenery vertex buffers held on the GPU.
MAX_VB_CACHE = 16
#: Camera-cut guards, craft streak clamp (dots), and valid frame-delta bounds.
CUT_DIST_M = 3.5
CUT_YAW_DEG = 35.0
MAX_CRAFT_VEL_PX = 14.0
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


def _cell_occ(dots):
    """`(ch, cw)` bool grid True where a `2x4` Braille cell contains at least one dot."""
    from coaxial.model.blocks import numpy as np
    h, w = dots.shape
    u16 = np.ascontiguousarray(dots, np.bool_).view(np.uint16).reshape(h // DOTS_Y, DOTS_Y, w // DOTS_X)
    return (u16[:, 0] | u16[:, 1] | u16[:, 2] | u16[:, 3]) != 0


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
    """GPU true-color fine-scanline motion-blur pass sharing `LitRaster`'s `wgpu` device."""

    def __init__(self, device):
        import wgpu
        from coaxial.model.blocks import numpy as np
        self.device = device
        self._lock = threading.RLock()
        self._closed = False
        self._targets: dict = {}
        self._vb_cache: dict = {}
        self._res_cache: tuple | None = None
        self._frame_id: int = 0

        self.uniform = device.create_buffer(
            size=176, usage=wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST)
        self.craft_u = device.create_buffer(
            size=32, usage=wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST)
        u_layout = device.create_bind_group_layout(entries=[{
            'binding': 0, 'visibility': wgpu.ShaderStage.VERTEX | wgpu.ShaderStage.FRAGMENT,
            'buffer': {'type': wgpu.BufferBindingType.uniform}}])
        self.u_group = device.create_bind_group(layout=u_layout, entries=[{
            'binding': 0, 'resource': {'buffer': self.uniform, 'offset': 0, 'size': 176}}])
        vbuf = [{'array_stride': 28, 'step_mode': wgpu.VertexStepMode.vertex, 'attributes': [
            {'format': wgpu.VertexFormat.float32x3, 'offset': 0, 'shader_location': 0},
            {'format': wgpu.VertexFormat.float32x4, 'offset': 12, 'shader_location': 1}]}]
        pipe_layout = device.create_pipeline_layout(bind_group_layouts=[u_layout])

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
        self._noise_v = self.noise_tex.create_view()

        res_mod = device.create_shader_module(code=MOTION_RESOLVE_WGSL)
        unfilt = {'sample_type': wgpu.TextureSampleType.unfilterable_float,
                  'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}
        filt = {'sample_type': wgpu.TextureSampleType.float,
                'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}
        self.res_layout = device.create_bind_group_layout(entries=[
            {'binding': 0, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': unfilt},
            {'binding': 1, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': unfilt},
            {'binding': 2, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': filt},
            {'binding': 3, 'visibility': wgpu.ShaderStage.FRAGMENT, 'texture': unfilt},
            {'binding': 4, 'visibility': wgpu.ShaderStage.FRAGMENT,
             'buffer': {'type': wgpu.BufferBindingType.uniform}}])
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
            _destroy(*old)
        self._targets.clear()
        self._res_cache = None
        att_tex = wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.TEXTURE_BINDING
        acc_t = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba16float, usage=att_tex)
        cell_t = self.device.create_texture(
            size=(width, height, 1), format=wgpu.TextureFormat.rgba8unorm,
            usage=wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.COPY_SRC)
        dummy_d = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.r32float,
            usage=wgpu.TextureUsage.TEXTURE_BINDING)
        dummy_c = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba8unorm,
            usage=wgpu.TextureUsage.TEXTURE_BINDING)
        got = self._targets[key] = (
            acc_t, cell_t, dummy_d, dummy_c,
            acc_t.create_view(), cell_t.create_view(), dummy_d.create_view(), dummy_c.create_view(),
        )
        return got

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._res_cache = None
            for old in self._targets.values():
                _destroy(*old)
            self._targets.clear()
            for buf, _n in self._vb_cache.values():
                _destroy(buf)
            self._vb_cache.clear()
            _destroy(self.uniform, self.craft_u, self.noise_tex)

    def render(self, m, centre, m_prev, centre_prev, cam, width: int, height: int,
               gate=None, line_=False, field=None, shutter: float = 0.0,
               craft_vel=None, lit=None, blocked_cells=None):
        """Return `[(dots, ink)]` of fine true-color GPU motion-blur streaks strictly in vacated cells."""
        import wgpu
        from coaxial.model.blocks import numpy as np
        has_world = float(shutter) > 0.01
        vx_px, vy_px = (float(craft_vel[0]), float(craft_vel[1])) if craft_vel is not None else (0.0, 0.0)
        has_craft = (vx_px * vx_px + vy_px * vy_px) >= 1.0 and lit is not None
        if not has_world and not has_craft:
            return []
        field = grounds if field is None else field
        with self._lock:
            if self._closed:
                return []
            acc_t, cell_t, dummy_d, dummy_c, acc_v, cell_v, dummy_dv, dummy_cv = self._targets_for(width, height)
            w_px, h_px = width * DOTS_X, height * DOTS_Y
            c_depth_t, c_col_t, c_depth_v, c_col_v = dummy_d, dummy_c, dummy_dv, dummy_cv
            if has_craft:
                last = getattr(lit, '_last_resolved', None)
                if last is not None and last[0] == w_px and last[1] == h_px:
                    c_depth_t, c_col_t = last[2], last[3]
                    c_depth_v = last[4] if len(last) > 4 else c_depth_t.create_view()
                    c_col_v = last[5] if len(last) > 5 else c_col_t.create_view()
                else:
                    has_craft = False
            if not has_world and not has_craft:
                return []

            vbuf = None
            vcount = 0
            temp_vb = False
            if has_world:
                vbuf, vcount = self._vb_for(gate, line_, field)
                temp_vb = (vbuf, vcount) not in self._vb_cache.values()
            try:
                if has_world:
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
                self._frame_id = (self._frame_id + 1) & 1023
                self.device.queue.write_buffer(
                    self.craft_u, 0,
                    np.array([vx_px, vy_px, 1.0 if has_craft else 0.0, 1.0 if has_world else 0.0,
                              float(self._frame_id), 0.0, 0.0, 0.0], np.float32))
                rg_key = (width, height, id(c_depth_t), id(c_col_t))
                if self._res_cache is not None and self._res_cache[0] == rg_key:
                    res_group = self._res_cache[1]
                else:
                    res_group = self.device.create_bind_group(layout=self.res_layout, entries=[
                        {'binding': 0, 'resource': acc_v},
                        {'binding': 1, 'resource': c_depth_v},
                        {'binding': 2, 'resource': c_col_v},
                        {'binding': 3, 'resource': self._noise_v},
                        {'binding': 4, 'resource': {'buffer': self.craft_u, 'offset': 0, 'size': 32}}])
                    self._res_cache = (rg_key, res_group)
                enc = self.device.create_command_encoder()
                clr = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store,
                       'clear_value': (0, 0, 0, 0)}

                # Pass 1: stratified instanced true-color world shutter accumulation (skipped if craft-only).
                if has_world and vbuf is not None:
                    rp1 = enc.begin_render_pass(color_attachments=[dict(clr, view=acc_v)])
                    rp1.set_pipeline(self.acc_pipe)
                    rp1.set_bind_group(0, self.u_group)
                    rp1.set_vertex_buffer(0, vbuf)
                    rp1.draw(vcount, BLUR_SLICES)
                    rp1.end()

                # Pass 2: fine-scanline cell-resolution resolve for craft + world streaks.
                rp2 = enc.begin_render_pass(color_attachments=[dict(clr, view=cell_v)])
                rp2.set_pipeline(self.res_pipe)
                rp2.set_bind_group(0, res_group)
                rp2.draw(3)
                rp2.end()

                self.device.queue.submit([enc.finish()])
                packed = _read(self.device.queue, cell_t, width, height, np.uint8).reshape(height, width, 4)
            finally:
                if temp_vb and vbuf is not None:
                    _destroy(vbuf)

        mask = packed[..., 3]
        if blocked_cells is not None:
            mask = np.where(blocked_cells, 0, mask)
        if not mask.any():
            return []
        dots = ((mask[:, None, :, None] & _bits_mask()) > 0).reshape(h_px, w_px)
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
    """Track per-frame camera & craft motion -> `(craft_vel_px, (m_prev, c_prev, world_shutter))`.

    `craft_vel_px` points in the screen-space direction of the craft's trailing wake (`prev - now`)
    for `MOTION_RESOLVE_WGSL`, leaving 16x spatial FSAA completely untouched.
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
                w_drive = max(
                    max(0.0, (cam_speed - 0.65) / 5.8),
                    max(0.0, (dyaw_s - 7.0) / 65.0),
                    (0.85 if gate is not None else 0.55) * max(0.0, (speed - 0.9) / 6.2),
                )
                if w_drive >= 0.05:
                    exposure = min(1.0, 0.58 + 0.42 * min(1.0, w_drive))
                    m_prev = m_arr + (prev['m'] - m_arr) * exposure
                    c_prev = c_arr + (prev['centre'] - c_arr) * exposure
                    world_shutter = min(1.0, 0.58 + 0.42 * min(1.0, w_drive))

                c_drive = min(1.0, max(
                    max(0.0, (speed - 0.75) / 5.5),
                    max(0.0, (rot_rate - 0.45) / 3.2),
                    max(0.0, (acc - 1.4) / 8.5),
                    max(0.0, (dyaw_s - 10.0) / 65.0),
                ))
                if c_drive >= 0.06 and cam is not None:
                    pts = np.asarray([at, prev['at']], float)
                    sx, sy, sw = project(pts, m_arr, cam, c_arr)
                    dvx, dvy, mag = 0.0, 0.0, 0.0
                    if sw[0] > 0.0 and sw[1] > 0.0:
                        dvx, dvy = float(sx[0] - sx[1]), float(sy[0] - sy[1])
                        mag = math.hypot(dvx, dvy)
                    if mag < 0.8 and speed >= 0.9:
                        back = at - np.array([vx * dt, vy * dt, vz * dt], float)
                        sx2, sy2, sw2 = project(np.asarray([at, back], float), m_arr, cam, c_arr)
                        if sw2[0] > 0.0 and sw2[1] > 0.0:
                            dvx, dvy = float(sx2[0] - sx2[1]), float(sy2[0] - sy2[1])
                            mag = math.hypot(dvx, dvy)
                    if 0.3 <= mag <= 28.0:
                        scale_v = min(MAX_CRAFT_VEL_PX, max(4.2, mag * 1.15 + 4.5 * c_drive)) / mag
                        craft_vel = (dvx * scale_v, dvy * scale_v)
                    elif rot_rate >= 0.75:
                        rlen = min(8.5, 3.6 + 1.5 * rot_rate)
                        craft_vel = (rlen, 0.30 * rlen)

    _STATE['last'] = {
        't': t, 'm': m_arr.copy(), 'centre': c_arr.copy(), 'yaw': float(yaw),
        'vel': (vx, vy, vz), 'turn': turn.copy(), 'at': at.copy(),
    }
    return craft_vel, (m_prev, c_prev, world_shutter)


def mask_vacated(depth, floor, scenery_props):
    """`(ch, cw)` bool occupancy grid of live craft, live floor, and live scenery cells."""
    from coaxial.model.blocks import numpy as np
    occ_px = (depth > 0.0) | (floor > 0.02)
    if scenery_props:
        np.logical_or(occ_px, scenery_props[0][0], out=occ_px)
    return _cell_occ(occ_px)


def reset_motion():
    """Clear stored temporal shutter history (used by tests and view resets)."""
    _STATE.clear()
