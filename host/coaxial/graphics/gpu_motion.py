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

from coaxial.graphics.gpu_lit import destroy
from coaxial.graphics.gpu_motion_state import (BLUR_SLICES, MAX_VB_CACHE, bits_mask, mask_vacated, reset_motion,
                                               step_motion, track_raster, warm_craft, warm_gynoid)
from coaxial.graphics.gpu_motion_wgsl import MESH_ACCUM_WGSL, MOTION_RESOLVE_WGSL, WORLD_ACCUM_WGSL
from coaxial.graphics.lit import BLEND
from coaxial.graphics.mesh_motion import MESH_SLICES, mesh_spec, pad3x4
from coaxial.graphics.raster import DOTS_X, DOTS_Y, NOISE

_REEXPORTED = (BLUR_SLICES, MESH_SLICES, mask_vacated, reset_motion, step_motion, warm_craft, warm_gynoid)
#: The uniforms' bytes, WGSL's UMesh and the world's, and a world vertex's: a place and what it takes, seven floats.
MESH_BYTES, WORLD_BYTES, VERTEX_BYTES = 304, 176, 28
#: The shutter, frames, and the craft's way, dots, from which the world and the craft are blurred.
SHUTTER_FROM, WAY_FROM_PX = 0.02, 1.8
#: A blur's strength: the craft's way it starts at and how far on it is whole, dots, and its curve; the world's shutter it
#: is whole at, frames, and its curve.
CRAFT_FROM_PX, CRAFT_SPAN_PX, CRAFT_POW, WORLD_SPAN, WORLD_POW = 1.4, 7.6, 0.90, 1.15, 0.80


def _release_blur(state):
    """Destroy a `MeshBlur` or `WorldBlur` instance's GPU buffers and textures once, at close() or GC."""
    with state[0]:
        if state[1]:
            return
        state[1] = True
        vb_cache = state[4]
        if vb_cache is not None:
            for _f, buf, _n in vb_cache.values():
                destroy(buf)
            vb_cache.clear()
        if state[5] is not None:
            destroy(state[5])
            state[5] = None
        for old in state[2].values():
            destroy(*old)
        state[2].clear()
        destroy(*state[3])
        state[3] = ()


def _mesh_pipeline(wgpu, device, layout, targets):
    """The pipeline that gathers a mesh's slices over the shutter: its corners now, a frame and two ago, their normals, their
    paint."""
    module = device.create_shader_module(code=MESH_ACCUM_WGSL)
    attrs = ((wgpu.VertexFormat.float32x3, 12),) * 4 + ((wgpu.VertexFormat.uint32, 4),)
    return device.create_render_pipeline(
        layout=layout,
        vertex={'module': module, 'entry_point': 'vs', 'buffers': [
            {'array_stride': sz, 'step_mode': wgpu.VertexStepMode.vertex,
             'attributes': [{'format': fmt, 'offset': 0, 'shader_location': k}]}
            for k, (fmt, sz) in enumerate(attrs)]},
        primitive={'topology': wgpu.PrimitiveTopology.triangle_list, 'cull_mode': wgpu.CullMode.none},
        fragment={'module': module, 'entry_point': 'fs', 'targets': targets})


def _noise_texture(wgpu, device):
    """The dither's noise (`raster.NOISE`) as a texture."""
    from coaxial.model.blocks import numpy as np
    noise = np.ascontiguousarray(np.asarray(NOISE, np.float32) / 4096.0)
    texture = device.create_texture(
        size=(64, 64, 1), format=wgpu.TextureFormat.r32float,
        usage=wgpu.TextureUsage.TEXTURE_BINDING | wgpu.TextureUsage.COPY_DST)
    device.queue.write_texture(
        {'texture': texture}, noise.tobytes(),
        {'bytes_per_row': 64 * 4, 'rows_per_image': 64}, (64, 64, 1))
    return texture


def _cells_pipeline(wgpu, device):
    """(the layout, the pipeline) that resolves what was gathered into a cell's dots and its ink."""
    module = device.create_shader_module(code=MOTION_RESOLVE_WGSL)
    unfilt = {'sample_type': wgpu.TextureSampleType.unfilterable_float,
              'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}
    filt = {'sample_type': wgpu.TextureSampleType.float,
            'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}
    frag = wgpu.ShaderStage.FRAGMENT
    layout = device.create_bind_group_layout(entries=[
        {'binding': 0, 'visibility': frag, 'texture': unfilt},
        {'binding': 1, 'visibility': frag, 'texture': unfilt},
        {'binding': 2, 'visibility': frag, 'texture': filt},
        {'binding': 3, 'visibility': frag, 'texture': unfilt},
        {'binding': 4, 'visibility': frag, 'buffer': {'type': wgpu.BufferBindingType.uniform}},
        {'binding': 5, 'visibility': frag, 'texture': unfilt}])
    return layout, device.create_render_pipeline(
        layout=device.create_pipeline_layout(bind_group_layouts=[layout]),
        vertex={'module': module, 'entry_point': 'vs', 'buffers': []},
        primitive={'topology': wgpu.PrimitiveTopology.triangle_list, 'cull_mode': wgpu.CullMode.none},
        fragment={'module': module, 'entry_point': 'fs',
                  'targets': [{'format': wgpu.TextureFormat.rgba8unorm}]})


def _lock_of(lit):
    """The raster `lit`'s lock to hold, or nothing to hold where there is none."""
    lock = getattr(lit, '_lock', None)
    return lock if lock is not None else contextlib.nullcontext()


class MeshBlur:
    """GPU true-color per-vertex 3D mesh motion-blur pass sharing `LitRaster`'s `wgpu` device."""

    def __init__(self, device):
        import wgpu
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
            'binding': 0, 'resource': {'buffer': self.mesh_u, 'offset': 0, 'size': MESH_BYTES}}])
        self._p_lay = device.create_pipeline_layout(bind_group_layouts=[self._u_lay])
        add = {'src_factor': wgpu.BlendFactor.one, 'dst_factor': wgpu.BlendFactor.one,
               'operation': wgpu.BlendOperation.add}
        self._acc_tgt = [{'format': wgpu.TextureFormat.rgba16float, 'blend': {'color': add, 'alpha': add}}]

        self.mesh_pipe = _mesh_pipeline(wgpu, device, self._p_lay, self._acc_tgt)
        self.noise_tex = _noise_texture(wgpu, device)
        self._noise_v = self.noise_tex.create_view()
        self.res_layout, self.res_pipe = _cells_pipeline(wgpu, device)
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
            destroy(*old)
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

    def _res_group_for(self, width, height, acc_v, m_acc_v, c_depth_t, c_col_t, c_depth_v, *, c_col_v, gen=0):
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
            out.append((((w_mask[:, None, :, None] & bits_mask()) > 0).reshape(h_px, w_px), rgb))
        if m_mask.any():
            out.append((((m_mask[:, None, :, None] & bits_mask()) > 0).reshape(h_px, w_px), rgb, BLEND))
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

    def _shut(self, lit):
        """Whether the raster `lit` or this is closed: nothing to draw with."""
        return (lit is not None and getattr(lit, '_state', [True])[0] is None) or self._closed or self._state[1]

    def _resolve(self, enc, clr, group, targets, width, height):
        """What was gathered resolved to cells by `group`, copied to the buffer it is read from, the frame sent off."""
        cell_t, cell_v, stage_b, bpr = targets[2], targets[7], targets[10], targets[11]
        rp = enc.begin_render_pass(color_attachments=[dict(clr, view=cell_v)])
        rp.set_pipeline(self.res_pipe)
        rp.set_bind_group(0, group)
        rp.draw(3)
        rp.end()
        enc.copy_texture_to_buffer(
            {'texture': cell_t},
            {'buffer': stage_b, 'offset': 0, 'bytes_per_row': bpr, 'rows_per_image': height},
            (width, height, 1))
        self.device.queue.submit([enc.finish()])


    def render_mesh(self, width: int, height: int, lit, blocked_cells=None, object_only: bool = False,
                    chased: bool = False):
        """Standalone universal 3D per-vertex mesh motion blur (used by humanoid robot & 3D testbed)."""
        import wgpu
        from coaxial.model.blocks import numpy as np
        w_px, h_px = width * DOTS_X, height * DOTS_Y
        with _lock_of(lit), self._lock:
            if self._shut(lit):
                return []
            spec = mesh_spec(lit, w_px, h_px, object_only=object_only, chased=chased)
            if spec is None:
                return []
            targets = self._targets_for(width, height)
            _at, _mt, _cell_t, dd, dc, acc_v, m_acc_v, _cell_v, ddv, dcv, stage_b, bpr = targets
            cd_t, cc_t, cd_v, cc_v, gen, _ok = self._craft_views(lit, w_px, h_px, dd, dc, ddv, dcv)
            self._frame_id = (self._frame_id + 1) & 1023
            self.device.queue.write_buffer(
                self.craft_u, 0, np.array([0.0, 0.0, 0.0, 0.0, float(self._frame_id), 0.0, 0.0, 1.0], np.float32))
            rg = self._res_group_for(width, height, acc_v, m_acc_v, cd_t, cc_t, cd_v, c_col_v=cc_v, gen=gen)
            enc = self.device.create_command_encoder()
            clr = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store, 'clear_value': (0, 0, 0, 0)}
            self._encode_mesh(enc, clr, m_acc_v, spec)
            self._resolve(enc, clr, rg, targets, width, height)
            return self._finish_read(stage_b, bpr, width, height, blocked_cells)


def _idle(has_world, has_vel, spec):
    """Whether nothing is blurred: not the world, not the craft's way, not its mesh."""
    return not has_world and not has_vel and spec is None


class WorldBlur(MeshBlur):
    """GPU world-scenery and 3D-mesh motion-blur pass for aircraft views."""

    def __init__(self, device):
        import wgpu
        super().__init__(device)
        self._vb_cache: dict = {}
        u_use = wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST
        self.uniform = device.create_buffer(size=WORLD_BYTES, usage=u_use)
        self._state[4] = self._vb_cache
        self._state[5] = self.uniform
        self.u_group = device.create_bind_group(layout=self._u_lay, entries=[{
            'binding': 0, 'resource': {'buffer': self.uniform, 'offset': 0, 'size': WORLD_BYTES}}])
        acc_mod = device.create_shader_module(code=WORLD_ACCUM_WGSL)
        self.acc_pipe = device.create_render_pipeline(
            layout=self._p_lay,
            vertex={'module': acc_mod, 'entry_point': 'vs', 'buffers': [
                {'array_stride': VERTEX_BYTES, 'step_mode': wgpu.VertexStepMode.vertex, 'attributes': [
                    {'format': wgpu.VertexFormat.float32x3, 'offset': 0, 'shader_location': 0},
                    {'format': wgpu.VertexFormat.float32x4, 'offset': 12, 'shader_location': 1}]}]},
            primitive={'topology': wgpu.PrimitiveTopology.line_list},
            fragment={'module': acc_mod, 'entry_point': 'fs', 'targets': self._acc_tgt})

    def _vb_for(self, gate, line_, field):
        import wgpu
        from coaxial.graphics.gpu_motion_state import pack_world_vertices
        ways = line_ if isinstance(line_, tuple) else getattr(line_, 'ways', None)
        can_cache = ways is None or isinstance(ways, tuple)
        cache_key = (gate, bool(line_), ways if isinstance(ways, tuple) else None, id(field))
        got = self._vb_cache.get(cache_key) if can_cache else None
        if got is not None and got[0] is field:
            return got[1], got[2], False
        verts = pack_world_vertices(gate, line_, field)
        buf = self.device.create_buffer_with_data(data=verts.tobytes(), usage=wgpu.BufferUsage.VERTEX)
        if can_cache:
            while len(self._vb_cache) >= MAX_VB_CACHE:
                destroy(self._vb_cache.pop(next(iter(self._vb_cache)))[1])
            self._vb_cache[cache_key] = (field, buf, len(verts))
            return buf, len(verts), False
        return buf, len(verts), True

    def _world_view(self, m, centre, m_prev, centre_prev, cam, shutter):
        """The world's views now and a frame ago, the camera and the `shutter` into its uniform, WORLD_ACCUM_WGSL's struct."""
        from coaxial.graphics import scenery
        from coaxial.model.blocks import numpy as np
        self.device.queue.write_buffer(self.uniform, 0, np.concatenate([
            pad3x4(m), pad3x4(m_prev), list(centre) + [0.0], list(centre_prev) + [0.0],
            [cam['cx'], cam['cy'], cam['scale'], cam.get('aspect', 0.5)],
            [cam['distance'], cam['width'], cam['height'], max(0.0, float(shutter))],
            [scenery.NEAR_M, scenery.FAR_SIZE, scenery.FAR_INK, float(BLUR_SLICES)],
        ]).astype(np.float32))

    def _gains(self, way, shutter, *, has_world, has_vel, has_mesh):
        """What is blurred this frame and how strongly into the craft's uniform: the craft's `way` (x, y), dots, the world's
        `shutter`, the mesh by its corners."""
        from coaxial.model.blocks import numpy as np
        self._frame_id = (self._frame_id + 1) & 1023
        c_gain = min(1.0, max(0.0, (math.hypot(*way) - CRAFT_FROM_PX) / CRAFT_SPAN_PX)) ** CRAFT_POW if has_vel else 0.0
        w_gain = min(1.0, max(0.0, float(shutter) / WORLD_SPAN)) ** WORLD_POW if has_world else 0.0
        self.device.queue.write_buffer(
            self.craft_u, 0,
            np.array([*way, 1.0 if has_vel else 0.0, 1.0 if has_world else 0.0,
                      float(self._frame_id), c_gain, w_gain, 1.0 if has_mesh else 0.0], np.float32))

    def _encode_world(self, enc, clr, acc_v, vbuf, vcount):
        """The world's lines, `vcount` ends in `vbuf`, gathered over the shutter's slices."""
        rp = enc.begin_render_pass(color_attachments=[dict(clr, view=acc_v)])
        rp.set_pipeline(self.acc_pipe)
        rp.set_bind_group(0, self.u_group)
        rp.set_vertex_buffer(0, vbuf)
        rp.draw(vcount, BLUR_SLICES)
        rp.end()


    def close(self):
        super().close()

    def render(self, m, centre, m_prev, centre_prev, cam, width: int, height: int,
               *, gate=None, line_=False, field=None, shutter: float = 0.0,
               craft_vel=None, lit=None, blocked_cells=None, mesh_blur: bool = False,
               blocked_mesh=None):
        """Return `[(dots, ink)]` of fine true-color GPU motion-blur streaks strictly in vacated cells."""
        import wgpu
        from machine.aircraft import grounds
        has_world = float(shutter) > SHUTTER_FROM
        way = (float(craft_vel[0]), float(craft_vel[1])) if craft_vel is not None else (0.0, 0.0)
        w_px, h_px = width * DOTS_X, height * DOTS_Y
        with _lock_of(lit), self._lock:
            if self._shut(lit):
                return []
            spec = mesh_spec(lit, w_px, h_px, chased=gate is not None) if mesh_blur else None
            has_vel = spec is None and lit is not None and math.hypot(*way) >= WAY_FROM_PX
            if _idle(has_world, has_vel, spec):
                return []
            targets = self._targets_for(width, height)
            _at, _mt, _cell_t, dd, dc, acc_v, m_acc_v, _cell_v, ddv, dcv, stage_b, bpr = targets
            cd_t, cc_t, cd_v, cc_v, gen, has_res = self._craft_views(lit, w_px, h_px, dd, dc, ddv, dcv)
            has_vel = has_vel and has_res
            if _idle(has_world, has_vel, spec):
                return []
            vbuf, vcount, temp_vb = self._vb_for(gate, line_, grounds if field is None else field) if has_world else (None, 0, False)
            try:
                if has_world:
                    self._world_view(m, centre, m_prev, centre_prev, cam, shutter)
                self._gains(way, shutter, has_world=has_world, has_vel=has_vel, has_mesh=spec is not None)
                rg = self._res_group_for(width, height, acc_v, m_acc_v, cd_t, cc_t, cd_v, c_col_v=cc_v, gen=gen)
                enc = self.device.create_command_encoder()
                clr = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store, 'clear_value': (0, 0, 0, 0)}
                if has_world:
                    self._encode_world(enc, clr, acc_v, vbuf, vcount)
                if spec is not None:
                    self._encode_mesh(enc, clr, m_acc_v, spec)
                self._resolve(enc, clr, rg, targets, width, height)
                return self._finish_read(stage_b, bpr, width, height, blocked_cells, blocked_mesh)
            finally:
                if temp_vb:
                    destroy(vbuf)


def mesh_blur_for(lit):
    """Lazily attach a shared `MeshBlur` pipeline to `lit` (`gpu.LitRaster`), or return None on CPU."""
    if lit is None or not hasattr(lit, 'device'):
        return None
    with _lock_of(lit):
        if getattr(lit, '_state', [True])[0] is None:
            return None
        mb = getattr(lit, '_world_blur', None) or getattr(lit, '_mesh_blur', None)
        if mb is None:
            mb = lit.attach(MeshBlur(lit.device))
            lit._mesh_blur = mb
    track_raster(lit)
    return mb


def _world_blur_made(lit):
    """The picture's blur by the world's motion laid on `lit`, the mesh's own let go where it had one."""
    old_mb = getattr(lit, '_mesh_blur', None)
    wb = lit.attach(WorldBlur(lit.device))
    lit._world_blur = wb
    if old_mb is not None and hasattr(lit, 'detach'):
        lit.detach(old_mb)
    if old_mb is not None:
        lit._mesh_blur = None
        old_mb.close()
    return wb


def world_blur_for(lit):
    """Lazily attach a shared `WorldBlur` pipeline to `lit` (`gpu.LitRaster`), or return None on CPU."""
    if lit is None or not hasattr(lit, 'device'):
        return None
    with _lock_of(lit):
        if getattr(lit, '_state', [True])[0] is None:
            return None
        wb = getattr(lit, '_world_blur', None)
        if wb is None:
            wb = _world_blur_made(lit)
    track_raster(lit)
    return wb


def mesh_blur_props(lit, width: int, height: int, depth, floor=None, extra_props=(),
                    object_only: bool = True):
    """Universal GPU per-vertex 3D motion-blur layer for `LitRaster` meshes (ignores mouse orbit/zoom)."""
    mb = mesh_blur_for(lit)
    if mb is None:
        return []
    return mb.render_mesh(width, height, lit, mask_vacated(depth), object_only=object_only)
