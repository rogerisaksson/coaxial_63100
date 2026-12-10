"""Fine-scanline true-color GPU motion blur sharing `LitRaster`'s `wgpu` device.

Leaves live 16x Super-RGSS FSAA meshes, 1-dot floor grids, and 1-dot scenery lines untouched,
emitting fine true-color CRT phosphor streaks strictly in vacated Braille cells across all 3D
aircraft maneuvers, obstacle courses, and articulated robot meshes.
"""
import contextlib
import math
import threading
from typing import Any
import weakref

from coaxial.graphics.gpu_lit import _destroy
from coaxial.graphics.gpu_motion_state import (BLUR_SLICES, MAX_VB_CACHE, MESH_SLICES, _bits_mask,
                                               _mesh_spec, _pad3x4, mask_vacated, reset_motion,
                                               step_motion, track_raster)
from coaxial.graphics.gpu_motion_wgsl import MESH_ACCUM_WGSL, MOTION_RESOLVE_WGSL, WORLD_ACCUM_WGSL
from coaxial.graphics.lit import BLEND
from coaxial.graphics.raster import DOTS_X, DOTS_Y, NOISE

_REEXPORTED = (BLUR_SLICES, MESH_SLICES, mask_vacated, reset_motion, step_motion)


def _release_blur(state):
    """Destroy a `MeshBlur` or `WorldBlur` instance's GPU buffers and textures once, at close() or GC."""
    with state[0]:
        if state[1]:
            return
        state[1] = True
        vb_cache = state[4]
        if vb_cache is not None:
            for _f, buf, _n in vb_cache.values():
                _destroy(buf)
            vb_cache.clear()
        if state[5] is not None:
            _destroy(state[5])
            state[5] = None
        for old in state[2].values():
            _destroy(*old)
        state[2].clear()
        _destroy(*state[3])
        state[3] = ()


class MeshBlur:
    """GPU true-color per-vertex 3D mesh motion-blur pass sharing `LitRaster`'s `wgpu` device."""

    def __init__(self, device):
        import wgpu
        from coaxial.model.blocks import numpy as np
        self.device = device
        self._lock = threading.RLock()
        self._closed = False
        self._targets: dict = {}
        self._res_cache: tuple | None = None
        self._frame_id = 0

        u_use = wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST
        self.mesh_u = device.create_buffer(size=304, usage=u_use)
        self.craft_u = device.create_buffer(size=32, usage=u_use)
        self._u_lay = device.create_bind_group_layout(entries=[{
            'binding': 0, 'visibility': wgpu.ShaderStage.VERTEX | wgpu.ShaderStage.FRAGMENT,
            'buffer': {'type': wgpu.BufferBindingType.uniform}}])
        self.mesh_group = device.create_bind_group(layout=self._u_lay, entries=[{
            'binding': 0, 'resource': {'buffer': self.mesh_u, 'offset': 0, 'size': 304}}])
        self._p_lay = device.create_pipeline_layout(bind_group_layouts=[self._u_lay])
        add = {'src_factor': wgpu.BlendFactor.one, 'dst_factor': wgpu.BlendFactor.one,
               'operation': wgpu.BlendOperation.add}
        self._acc_tgt = [{'format': wgpu.TextureFormat.rgba16float, 'blend': {'color': add, 'alpha': add}}]

        mesh_mod = device.create_shader_module(code=MESH_ACCUM_WGSL)
        m_attrs = ((wgpu.VertexFormat.float32x3, 12),) * 4 + ((wgpu.VertexFormat.uint32, 4),)
        self.mesh_pipe = device.create_render_pipeline(
            layout=self._p_lay,
            vertex={'module': mesh_mod, 'entry_point': 'vs', 'buffers': [
                {'array_stride': sz, 'step_mode': wgpu.VertexStepMode.vertex,
                 'attributes': [{'format': fmt, 'offset': 0, 'shader_location': k}]}
                for k, (fmt, sz) in enumerate(m_attrs)]},
            primitive={'topology': wgpu.PrimitiveTopology.triangle_list, 'cull_mode': wgpu.CullMode.none},
            fragment={'module': mesh_mod, 'entry_point': 'fs', 'targets': self._acc_tgt})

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
        frag = wgpu.ShaderStage.FRAGMENT
        self.res_layout = device.create_bind_group_layout(entries=[
            {'binding': 0, 'visibility': frag, 'texture': unfilt},
            {'binding': 1, 'visibility': frag, 'texture': unfilt},
            {'binding': 2, 'visibility': frag, 'texture': filt},
            {'binding': 3, 'visibility': frag, 'texture': unfilt},
            {'binding': 4, 'visibility': frag, 'buffer': {'type': wgpu.BufferBindingType.uniform}},
            {'binding': 5, 'visibility': frag, 'texture': unfilt}])
        self.res_pipe = device.create_render_pipeline(
            layout=device.create_pipeline_layout(bind_group_layouts=[self.res_layout]),
            vertex={'module': res_mod, 'entry_point': 'vs', 'buffers': []},
            primitive={'topology': wgpu.PrimitiveTopology.triangle_list, 'cull_mode': wgpu.CullMode.none},
            fragment={'module': res_mod, 'entry_point': 'fs',
                      'targets': [{'format': wgpu.TextureFormat.rgba8unorm}]})
        self._state: list = [self._lock, False, self._targets, (self.mesh_u, self.craft_u, self.noise_tex), None, None]
        self._finalizer = weakref.finalize(self, _release_blur, self._state)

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
        acc_t = self.device.create_texture(size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba16float, usage=att_tex)
        m_acc_t = self.device.create_texture(size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba16float, usage=att_tex)
        cell_t = self.device.create_texture(
            size=(width, height, 1), format=wgpu.TextureFormat.rgba8unorm,
            usage=wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.COPY_SRC)
        dummy_d = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.r32float, usage=wgpu.TextureUsage.TEXTURE_BINDING)
        dummy_c = self.device.create_texture(
            size=(w_px, h_px, 1), format=wgpu.TextureFormat.rgba8unorm, usage=wgpu.TextureUsage.TEXTURE_BINDING)
        bpr = ((4 * width + 255) // 256) * 256
        stage_b = self.device.create_buffer(
            size=max(256, bpr * height),
            usage=wgpu.BufferUsage.COPY_DST | wgpu.BufferUsage.MAP_READ)
        got = self._targets[key] = (
            acc_t, m_acc_t, cell_t, dummy_d, dummy_c,
            acc_t.create_view(), m_acc_t.create_view(), cell_t.create_view(),
            dummy_d.create_view(), dummy_c.create_view(), stage_b, bpr)
        return got

    def _res_group_for(self, width, height, acc_v, m_acc_v, c_depth_t, c_col_t, c_depth_v, c_col_v, gen=0):
        rc = self._res_cache
        if (rc is not None and rc[0] == (width, height, gen)
                and rc[1]() is c_depth_t and rc[2]() is c_col_t):
            return rc[3]
        rg = self.device.create_bind_group(layout=self.res_layout, entries=[
            {'binding': 0, 'resource': acc_v}, {'binding': 1, 'resource': c_depth_v},
            {'binding': 2, 'resource': c_col_v}, {'binding': 3, 'resource': self._noise_v},
            {'binding': 4, 'resource': {'buffer': self.craft_u, 'offset': 0, 'size': 32}},
            {'binding': 5, 'resource': m_acc_v}])
        self._res_cache = ((width, height, gen), weakref.ref(c_depth_t), weakref.ref(c_col_t), rg)
        return rg

    def _finish_read(self, stage_b, bpr, width, height, blocked_cells, blocked_mesh=None):
        import wgpu
        from coaxial.model.blocks import numpy as np
        stage_b.map_sync(wgpu.MapMode.READ)
        try:
            mapped: Any = stage_b.read_mapped()
            raw = np.frombuffer(mapped, np.uint8)
            packed = raw[:bpr * height].reshape(height, bpr)[:, :width * 4].reshape(height, width, 4).copy()
        finally:
            stage_b.unmap()
        is_mesh = (packed[..., 2] & 1) != 0
        rgb = (packed[..., :3] & 0xFE).astype(float)
        raw_m = packed[..., 3]
        w_blk = is_mesh if blocked_cells is None else (is_mesh | blocked_cells)
        m_ref = blocked_cells if blocked_mesh is None else blocked_mesh
        m_blk = (~is_mesh) if m_ref is None else ((~is_mesh) | m_ref)
        w_mask, m_mask = np.where(w_blk, 0, raw_m), np.where(m_blk, 0, raw_m)
        out, h_px, w_px = [], height * DOTS_Y, width * DOTS_X
        if w_mask.any():
            out.append((((w_mask[:, None, :, None] & _bits_mask()) > 0).reshape(h_px, w_px), rgb))
        if m_mask.any():
            out.append((((m_mask[:, None, :, None] & _bits_mask()) > 0).reshape(h_px, w_px), rgb, BLEND))
        return out

    def _craft_views(self, lit, w_px, h_px, dummy_d, dummy_c, dummy_dv, dummy_cv):
        last = getattr(lit, '_last_resolved', None) if lit is not None else None
        if last is not None and last[0] == w_px and last[1] == h_px:
            cd_t, cc_t = last[2], last[3]
            gen = last[6] if len(last) > 6 else 0
            return (cd_t, cc_t, last[4] if len(last) > 4 else cd_t.create_view(),
                    last[5] if len(last) > 5 else cc_t.create_view(), gen, True)
        return dummy_d, dummy_c, dummy_dv, dummy_cv, 0, False

    def _encode_mesh(self, enc, clr, m_acc_v, spec):
        import wgpu
        u_mesh, (p0, p1, p2, n0, mat0, idx0, count) = spec
        self.device.queue.write_buffer(self.mesh_u, 0, u_mesh)
        rpm = enc.begin_render_pass(color_attachments=[dict(clr, view=m_acc_v)])
        rpm.set_pipeline(self.mesh_pipe)
        rpm.set_bind_group(0, self.mesh_group)
        for slot, buf in enumerate((p0, p1, p2, n0, mat0)):
            rpm.set_vertex_buffer(slot, buf)
        rpm.set_index_buffer(idx0, wgpu.IndexFormat.uint32)
        rpm.draw_indexed(count, MESH_SLICES)
        rpm.end()

    def close(self):
        with self._lock:
            self._closed = True
            self._res_cache = None
            self._finalizer()

    def render_mesh(self, width: int, height: int, lit, blocked_cells=None, object_only: bool = False,
                    chased: bool = False):
        """Standalone universal 3D per-vertex mesh motion blur (used by humanoid robot & 3D testbed)."""
        import wgpu
        from coaxial.model.blocks import numpy as np
        w_px, h_px = width * DOTS_X, height * DOTS_Y
        lit_lock = getattr(lit, '_lock', None)
        with (lit_lock if lit_lock is not None else contextlib.nullcontext()):
            if lit is not None and getattr(lit, '_state', [True])[0] is None:
                return []
            with self._lock:
                if self._closed or self._state[1]:
                    return []
                spec = _mesh_spec(lit, w_px, h_px, object_only=object_only, chased=chased)
                if spec is None:
                    return []
                _at, _mt, cell_t, dd, dc, acc_v, m_acc_v, cell_v, ddv, dcv, stage_b, bpr = self._targets_for(width, height)
                cd_t, cc_t, cd_v, cc_v, gen, _ok = self._craft_views(lit, w_px, h_px, dd, dc, ddv, dcv)
                self._frame_id = (self._frame_id + 1) & 1023
                self.device.queue.write_buffer(
                    self.craft_u, 0, np.array([0.0, 0.0, 0.0, 0.0, float(self._frame_id), 0.0, 0.0, 1.0], np.float32))
                rg = self._res_group_for(width, height, acc_v, m_acc_v, cd_t, cc_t, cd_v, cc_v, gen)
                enc = self.device.create_command_encoder()
                clr = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store, 'clear_value': (0, 0, 0, 0)}
                self._encode_mesh(enc, clr, m_acc_v, spec)
                rp = enc.begin_render_pass(color_attachments=[dict(clr, view=cell_v)])
                rp.set_pipeline(self.res_pipe)
                rp.set_bind_group(0, rg)
                rp.draw(3)
                rp.end()
                enc.copy_texture_to_buffer(
                    {'texture': cell_t},
                    {'buffer': stage_b, 'offset': 0, 'bytes_per_row': bpr, 'rows_per_image': height},
                    (width, height, 1))
                self.device.queue.submit([enc.finish()])
                return self._finish_read(stage_b, bpr, width, height, blocked_cells)


class WorldBlur(MeshBlur):
    """GPU world-scenery and 3D-mesh motion-blur pass for aircraft views."""

    def __init__(self, device):
        import wgpu
        super().__init__(device)
        self._vb_cache: dict = {}
        u_use = wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST
        self.uniform = device.create_buffer(size=176, usage=u_use)
        self._state[4] = self._vb_cache
        self._state[5] = self.uniform
        self.u_group = device.create_bind_group(layout=self._u_lay, entries=[{
            'binding': 0, 'resource': {'buffer': self.uniform, 'offset': 0, 'size': 176}}])
        acc_mod = device.create_shader_module(code=WORLD_ACCUM_WGSL)
        self.acc_pipe = device.create_render_pipeline(
            layout=self._p_lay,
            vertex={'module': acc_mod, 'entry_point': 'vs', 'buffers': [
                {'array_stride': 28, 'step_mode': wgpu.VertexStepMode.vertex, 'attributes': [
                    {'format': wgpu.VertexFormat.float32x3, 'offset': 0, 'shader_location': 0},
                    {'format': wgpu.VertexFormat.float32x4, 'offset': 12, 'shader_location': 1}]}]},
            primitive={'topology': wgpu.PrimitiveTopology.line_list},
            fragment={'module': acc_mod, 'entry_point': 'fs', 'targets': self._acc_tgt})

    def _vb_for(self, gate, line_, field):
        import wgpu
        from coaxial.graphics.gpu_motion_state import _pack_world_vertices
        ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
        can_cache = ways is None or isinstance(ways, tuple)
        cache_key = (gate, bool(line_), ways if isinstance(ways, tuple) else None, id(field))
        got = self._vb_cache.get(cache_key) if can_cache else None
        if got is not None and got[0] is field:
            return got[1], got[2], False
        verts = _pack_world_vertices(gate, line_, field)
        buf = self.device.create_buffer_with_data(data=verts.tobytes(), usage=wgpu.BufferUsage.VERTEX)
        if can_cache:
            while len(self._vb_cache) >= MAX_VB_CACHE:
                _destroy(self._vb_cache.pop(next(iter(self._vb_cache)))[1])
            self._vb_cache[cache_key] = (field, buf, len(verts))
            return buf, len(verts), False
        return buf, len(verts), True

    def close(self):
        super().close()

    def render(self, m, centre, m_prev, centre_prev, cam, width: int, height: int,
               gate=None, line_=False, field=None, shutter: float = 0.0,
               craft_vel=None, lit=None, blocked_cells=None, mesh_blur: bool = False,
               blocked_mesh=None):
        """Return `[(dots, ink)]` of fine true-color GPU motion-blur streaks strictly in vacated cells."""
        import wgpu
        from coaxial.graphics import scenery
        from coaxial.model.blocks import numpy as np
        from machine.aircraft import grounds
        has_world = float(shutter) > 0.02
        vx_px, vy_px = (float(craft_vel[0]), float(craft_vel[1])) if craft_vel is not None else (0.0, 0.0)
        v_len = math.hypot(vx_px, vy_px)
        has_vel = v_len >= 1.8 and lit is not None
        w_px, h_px = width * DOTS_X, height * DOTS_Y
        field = grounds if field is None else field
        lit_lock = getattr(lit, '_lock', None)
        with (lit_lock if lit_lock is not None else contextlib.nullcontext()):
            if lit is not None and getattr(lit, '_state', [True])[0] is None:
                return []
            with self._lock:
                if self._closed or self._state[1]:
                    return []
                spec = _mesh_spec(lit, w_px, h_px, chased=gate is not None) if (mesh_blur and lit is not None) else None
                has_mesh = spec is not None
                if has_mesh:
                    has_vel = False
                if not has_world and not has_vel and not has_mesh:
                    return []
                _at, _mt, cell_t, dd, dc, acc_v, m_acc_v, cell_v, ddv, dcv, stage_b, bpr = self._targets_for(width, height)
                cd_t, cc_t, cd_v, cc_v, gen, has_res = self._craft_views(lit, w_px, h_px, dd, dc, ddv, dcv)
                if has_vel and not has_res:
                    has_vel = False
                if not has_world and not has_vel and not has_mesh:
                    return []
                vbuf, vcount, temp_vb = None, 0, False
                if has_world:
                    vbuf, vcount, temp_vb = self._vb_for(gate, line_, field)
                try:
                    if has_world:
                        u_data = np.concatenate([
                            _pad3x4(m), _pad3x4(m_prev), list(centre) + [0.0], list(centre_prev) + [0.0],
                            [cam['cx'], cam['cy'], cam['scale'], cam.get('aspect', 0.5)],
                            [cam['distance'], cam['width'], cam['height'], max(0.0, float(shutter))],
                            [scenery.NEAR_M, scenery.FAR_SIZE, scenery.FAR_INK, float(BLUR_SLICES)],
                        ]).astype(np.float32)
                        self.device.queue.write_buffer(self.uniform, 0, u_data)
                    self._frame_id = (self._frame_id + 1) & 1023
                    c_gain = min(1.0, max(0.0, (v_len - 1.4) / 7.6)) ** 0.90 if has_vel else 0.0
                    w_gain = min(1.0, max(0.0, float(shutter) / 1.15)) ** 0.80 if has_world else 0.0
                    self.device.queue.write_buffer(
                        self.craft_u, 0,
                        np.array([vx_px, vy_px, 1.0 if has_vel else 0.0, 1.0 if has_world else 0.0,
                                  float(self._frame_id), c_gain, w_gain, 1.0 if has_mesh else 0.0], np.float32))
                    rg = self._res_group_for(width, height, acc_v, m_acc_v, cd_t, cc_t, cd_v, cc_v, gen)
                    enc = self.device.create_command_encoder()
                    clr = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store, 'clear_value': (0, 0, 0, 0)}
                    if has_world and vbuf is not None:
                        rp1 = enc.begin_render_pass(color_attachments=[dict(clr, view=acc_v)])
                        rp1.set_pipeline(self.acc_pipe)
                        rp1.set_bind_group(0, self.u_group)
                        rp1.set_vertex_buffer(0, vbuf)
                        rp1.draw(vcount, BLUR_SLICES)
                        rp1.end()
                    if has_mesh and spec is not None:
                        self._encode_mesh(enc, clr, m_acc_v, spec)
                    rp2 = enc.begin_render_pass(color_attachments=[dict(clr, view=cell_v)])
                    rp2.set_pipeline(self.res_pipe)
                    rp2.set_bind_group(0, rg)
                    rp2.draw(3)
                    rp2.end()
                    enc.copy_texture_to_buffer(
                        {'texture': cell_t},
                        {'buffer': stage_b, 'offset': 0, 'bytes_per_row': bpr, 'rows_per_image': height},
                        (width, height, 1))
                    self.device.queue.submit([enc.finish()])
                    return self._finish_read(stage_b, bpr, width, height, blocked_cells, blocked_mesh)
                finally:
                    if temp_vb and vbuf is not None:
                        _destroy(vbuf)


def mesh_blur_for(lit):
    """Lazily attach a shared `MeshBlur` pipeline to `lit` (`gpu.LitRaster`), or return None on CPU."""
    if lit is None or not hasattr(lit, 'device'):
        return None
    lit_lock = getattr(lit, '_lock', None)
    with (lit_lock if lit_lock is not None else contextlib.nullcontext()):
        if getattr(lit, '_state', [True])[0] is None:
            return None
        mb = getattr(lit, '_world_blur', None) or getattr(lit, '_mesh_blur', None)
        if mb is None:
            mb = lit.attach(MeshBlur(lit.device))
            lit._mesh_blur = mb
    track_raster(lit)
    return mb


def world_blur_for(lit):
    """Lazily attach a shared `WorldBlur` pipeline to `lit` (`gpu.LitRaster`), or return None on CPU."""
    if lit is None or not hasattr(lit, 'device'):
        return None
    lit_lock = getattr(lit, '_lock', None)
    with (lit_lock if lit_lock is not None else contextlib.nullcontext()):
        if getattr(lit, '_state', [True])[0] is None:
            return None
        wb = getattr(lit, '_world_blur', None)
        if wb is None:
            old_mb = getattr(lit, '_mesh_blur', None)
            wb = lit.attach(WorldBlur(lit.device))
            lit._world_blur = wb
            if old_mb is not None:
                if hasattr(lit, 'detach'):
                    lit.detach(old_mb)
                lit._mesh_blur = None
                old_mb.close()
    track_raster(lit)
    return wb


def mesh_blur_props(lit, width: int, height: int, depth, floor=None, extra_props=(),
                    object_only: bool = True):
    """Universal GPU per-vertex 3D motion-blur layer for `LitRaster` meshes (ignores mouse orbit/zoom)."""
    mb = mesh_blur_for(lit)
    if mb is None:
        return []
    return mb.render_mesh(width, height, lit, mask_vacated(depth), object_only=object_only)


def warm_craft(render_fn, rotor_count, lit=None):
    """Pre-warm GPU rasterizer, motion-blur shaders, cffi types, craft mesh, and scenery off the frame loop."""
    from coaxial.graphics import shapes
    world_blur_for(lit)
    rot = [(0.0, 200.0, 35.0, 32.0, 28.0)] * rotor_count
    # Three tiny frames exercise WorldBlur + MeshBlur pipelines so NVIDIA/Vulkan driver JIT finishes before frame 0.
    for k, (x, yaw, roll_deg) in enumerate(((0.0, 30.0, 0.0), (0.45, 34.0, 12.0), (1.15, 39.0, 28.0))):
        pose = {'at': (x, 2.0, 0.0), 'turn': shapes.turn_about('z', roll_deg),
                'vel': (14.0 if k else 0.0, 0.0, 0.0), 'h': 2.0, 'controls': (0.0, 0.0, 0.0, 0.0)}
        render_fn(pose, rot, 16, 8, yaw=yaw, centre=(x, 2.0, 0.0), lit=lit, world=True, gate=1, clock=k * 0.033)
    reset_motion()


def warm_gynoid(render_fn, lit=None):
    """Pre-warm humanoid meshes, face hull, and GPU/cffi pipelines inside `Ahead.serve`."""
    from coaxial.graphics import likeness
    from machine.body import figure
    mesh_blur_for(lit)
    root = ((0.0, figure.standing(), 0.0), figure.IDENT)
    render_fn(figure.stand(), 16, 8, lit=lit, like=likeness.FOUND, own_head=True, built=True, root=root, clock=0.0)
    swung = dict(figure.stand(), right_shoulder=45.0)
    render_fn(swung, 16, 8, lit=lit, like=likeness.FOUND, own_head=True, built=True, root=root, clock=0.033)
    reset_motion()
