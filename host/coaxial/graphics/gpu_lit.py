"""Lit 3D Braille mesh rasterizer on a GPU (wgpu) with 16x Super-RGSS Gaussian sub-dot FSAA."""
import threading
from typing import Any
import weakref

from coaxial.errors import RigError
from coaxial.graphics.card import adapter, device_of
from coaxial.graphics.gpu_lit_wgsl import LIT_WGSL as LIT_WGSL, RESOLVE_WGSL
from coaxial.graphics.lit import GLOSS, LAYER_M
from coaxial.graphics.lit_cells import FILL, KEY


def read(queue, texture, width, height, dtype) -> Any:
    """A 4-byte-a-pixel texture back as a `(height, width)` array of `dtype`, raw."""
    from coaxial.model.blocks import numpy as np
    raw = queue.read_texture({'texture': texture},
                             {'offset': 0, 'bytes_per_row': 4 * width, 'rows_per_image': height},
                             (width, height, 1))
    got = np.frombuffer(raw, dtype)
    return got.reshape(height, -1) if got.size else got


def destroy(*items):
    """Release wgpu buffers and textures immediately instead of waiting on GC."""
    for item in items:
        if item is not None and hasattr(item, 'destroy'):
            try:
                item.destroy()
            except Exception:
                pass


def _release_lit(state):
    """Destroy a LitRaster's GPU buffers and textures once, at close() or GC/exit."""
    with state[3]:
        uniform, mesh, targets, _lock, extras, ring = state
        for extra in extras:
            if hasattr(extra, 'close'):
                try:
                    extra.close()
                except Exception:
                    pass
        extras.clear()
        for old in targets.values():
            destroy(*old)
        targets.clear()
        buffers, indices, _count = mesh
        destroy(*buffers, indices, *ring)
        state[1] = ((), None, 0)
        state[5] = ()
        if uniform is not None:
            state[0] = None
            destroy(uniform)


#: The uniform's bytes, and its floats: LIT_WGSL's struct.
UNIFORM_BYTES, UNIFORM_FLOATS = 208, 52


def _colour_targets(wgpu):
    """What a pass of either pipeline writes: a dot's nearness and its colour."""
    return [{'format': wgpu.TextureFormat.r32float}, {'format': wgpu.TextureFormat.rgba8unorm}]


def _lit_pipeline(wgpu, device, layout):
    """The pipeline that lights the mesh, its corners' arrays a buffer each, its uniform by `layout`."""
    shader = device.create_shader_module(code=LIT_WGSL)
    attrs = ((wgpu.VertexFormat.float32x3, 12), (wgpu.VertexFormat.float32x3, 12),
             (wgpu.VertexFormat.float32x2, 8), (wgpu.VertexFormat.uint32, 4))
    return device.create_render_pipeline(
        layout=device.create_pipeline_layout(bind_group_layouts=[layout]),
        vertex={'module': shader, 'entry_point': 'vs', 'buffers': [
            {'array_stride': size, 'step_mode': wgpu.VertexStepMode.vertex,
             'attributes': [{'format': fmt, 'offset': 0, 'shader_location': k}]}
            for k, (fmt, size) in enumerate(attrs)]},
        primitive={'topology': wgpu.PrimitiveTopology.triangle_list,
                   'cull_mode': wgpu.CullMode.none},
        depth_stencil={'format': wgpu.TextureFormat.depth32float,
                       'depth_write_enabled': True,
                       'depth_compare': wgpu.CompareFunction.less},
        fragment={'module': shader, 'entry_point': 'fs', 'targets': _colour_targets(wgpu)})


def _resolve_pipeline(wgpu, device):
    """(the layout, the pipeline) that resolves the sixteen samples' targets to a dot's own."""
    shader = device.create_shader_module(code=RESOLVE_WGSL)
    layout = device.create_bind_group_layout(entries=[
        {'binding': k, 'visibility': wgpu.ShaderStage.FRAGMENT,
         'texture': {'sample_type': kind, 'view_dimension': wgpu.TextureViewDimension.d2, 'multisampled': False}}
        for k, kind in enumerate((wgpu.TextureSampleType.unfilterable_float, wgpu.TextureSampleType.float))])
    return layout, device.create_render_pipeline(
        layout=device.create_pipeline_layout(bind_group_layouts=[layout]),
        vertex={'module': shader, 'entry_point': 'vs', 'buffers': []},
        primitive={'topology': wgpu.PrimitiveTopology.triangle_list,
                   'cull_mode': wgpu.CullMode.none},
        fragment={'module': shader, 'entry_point': 'fs', 'targets': _colour_targets(wgpu)})


def _unit(v):
    """The direction `v`, its length one."""
    from coaxial.model.blocks import numpy as np
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _plane(raw, height, bpr, w4):
    """One plane of the read buffer `raw`, its rows' padding off: `w4` bytes of each `bpr`, its own."""
    from coaxial.model.blocks import numpy as np
    view = raw.reshape(height, bpr)[:, :w4]
    return view.copy() if view.flags.c_contiguous else np.ascontiguousarray(view)


class LitRaster:
    """A mesh posed anew each frame, lit on the GPU with 16x Super-RGSS sub-dot FSAA:
    `raster()` -> `(depth, colour)` arrays at the fine camera's dot samples."""

    def _opened(self, found):
        """The device of the GPU `found`, or of the first there is, its name kept."""
        found = found or adapter()
        if found is None:
            raise RigError('no GPU to draw on')
        device = device_of(found)
        self.name = found.info.get('device', 'GPU')
        return device

    def __init__(self, device=None, found=None, fsaa=True):
        import wgpu
        self.name = 'GPU'
        self.fsaa = bool(fsaa)
        if device is None:
            device = self._opened(found)
        self.device = device
        layout = device.create_bind_group_layout(entries=[{
            'binding': 0, 'visibility': wgpu.ShaderStage.VERTEX | wgpu.ShaderStage.FRAGMENT,
            'buffer': {'type': wgpu.BufferBindingType.uniform}}])
        self.uniform = None
        try:
            self.uniform = device.create_buffer(
                size=UNIFORM_BYTES, usage=wgpu.BufferUsage.UNIFORM | wgpu.BufferUsage.COPY_DST)
            self.group = device.create_bind_group(layout=layout, entries=[{
                'binding': 0, 'resource': {'buffer': self.uniform, 'offset': 0, 'size': UNIFORM_BYTES}}])
            self.pipeline = _lit_pipeline(wgpu, device, layout)
            self.res_layout, self.res_pipeline = _resolve_pipeline(wgpu, device)
        except BaseException:
            destroy(self.uniform)
            raise
        self._mesh: tuple = ((), None, 0)
        self._pos_ring: tuple = ()
        self._pos_slot: int = 0
        self._mesh_hist: list = []
        self._targets: dict = {}
        self._targets_gen: int = 0
        self._lock = threading.RLock()
        self._extras: list = []
        self._last_resolved: tuple | None = None
        self._u_buf: Any = None
        self._u_light: tuple | None = None
        self._state: list = [self.uniform, self._mesh, self._targets, self._lock, self._extras, ()]
        self._finalizer = weakref.finalize(self, _release_lit, self._state)

    def attach(self, resource):
        """Register a device-sharing GPU helper so `close()` releases it cleanly alongside `LitRaster`."""
        with self._lock:
            self._extras.append(resource)
        return resource

    def detach(self, resource):
        """Unregister a superseded GPU helper from `LitRaster`'s cleanup list."""
        with self._lock:
            if resource in self._extras:
                self._extras.remove(resource)

    def _next_place(self, reuse_slot, buffers):
        """The corners' next place of the three first among the buffers, or the one just written again."""
        if not reuse_slot:
            self._pos_slot = (self._pos_slot + 1) % 3
        buffers[0] = self._pos_ring[self._pos_slot]
        self._state[5] = tuple(b for i, b in enumerate(self._pos_ring) if i != self._pos_slot)

    def _laid_anew(self, buffers, indices, wgpu, pos_c, arrays, index):
        """A mesh's buffers made for these sizes, three places to write its corners in turn, the old ones let go."""
        old_buffers, old_indices, old_ring = buffers, indices, self._pos_ring
        v_use = wgpu.BufferUsage.VERTEX | wgpu.BufferUsage.COPY_DST
        created: list = []
        try:
            for _ in range(3):
                created.append(self.device.create_buffer(size=pos_c.nbytes, usage=v_use))
            ring = tuple(created[:3])
            rest = []
            for a in arrays[1:]:
                b = self.device.create_buffer(size=a.nbytes, usage=v_use)
                created.append(b)
                rest.append(b)
            buffers = [ring[0]] + rest
            indices = self.device.create_buffer(
                size=index.nbytes, usage=wgpu.BufferUsage.INDEX | wgpu.BufferUsage.COPY_DST)
            created.append(indices)
        except BaseException:
            destroy(*created)
            raise
        count = len(index)
        self._pos_ring, self._pos_slot, self._mesh_hist = ring, 0, []
        self._mesh = self._state[1] = (buffers, indices, count)
        self._state[5] = ring[1:]
        destroy(*old_buffers[1:], old_indices, *old_ring)
        return buffers, indices, count

    def _upload(self, arrays, index, reuse_slot: bool = False):
        import wgpu
        buffers, indices, count = self._mesh
        pos_c = arrays[0]
        if (not buffers or len(buffers) != len(arrays)
                or any(b.size != a.nbytes for b, a in zip(buffers, arrays))
                or len(index) != count):
            buffers, indices, count = self._laid_anew(buffers, indices, wgpu, pos_c, arrays, index)
        else:
            self._next_place(reuse_slot, buffers)
        for buffer, a in zip(buffers, arrays):
            self.device.queue.write_buffer(buffer, 0, a)
        self.device.queue.write_buffer(indices, 0, index)
        return buffers, indices, count

    def _targets_for(self, width, height, fsaa):
        key = (width, height, bool(fsaa))
        got = self._targets.get(key)
        if got is not None:
            return got
        import wgpu
        out = (wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.COPY_SRC
               | wgpu.TextureUsage.TEXTURE_BINDING)
        hi = wgpu.TextureUsage.RENDER_ATTACHMENT | wgpu.TextureUsage.TEXTURE_BINDING
        for old in self._targets.values():
            destroy(*old)
        self._targets.clear()
        self._targets_gen += 1
        self._last_resolved = None
        created: list = []
        try:
            depth_t = self.device.create_texture(
                size=(width, height, 1), format=wgpu.TextureFormat.r32float, usage=out)
            created.append(depth_t)
            colour_t = self.device.create_texture(
                size=(width, height, 1), format=wgpu.TextureFormat.rgba8unorm, usage=out)
            created.append(colour_t)
            depth_v, colour_v = depth_t.create_view(), colour_t.create_view()
            bpr = ((4 * width + 255) // 256) * 256
            plane_sz = bpr * height
            stage_b = self.device.create_buffer(
                size=max(256, plane_sz * 2),
                usage=wgpu.BufferUsage.COPY_DST | wgpu.BufferUsage.MAP_READ)
            created.append(stage_b)
            if not fsaa:
                z_t = self.device.create_texture(
                    size=(width, height, 1), format=wgpu.TextureFormat.depth32float,
                    usage=wgpu.TextureUsage.RENDER_ATTACHMENT)
                created.append(z_t)
                got = (depth_t, colour_t, z_t, None, None, None, depth_v, colour_v, z_t.create_view(), None, None,
                       stage_b, bpr, plane_sz)
            else:
                depth_hi = self.device.create_texture(
                    size=(width * 4, height * 4, 1), format=wgpu.TextureFormat.r32float, usage=hi)
                created.append(depth_hi)
                colour_hi = self.device.create_texture(
                    size=(width * 4, height * 4, 1), format=wgpu.TextureFormat.rgba8unorm, usage=hi)
                created.append(colour_hi)
                z_hi = self.device.create_texture(
                    size=(width * 4, height * 4, 1), format=wgpu.TextureFormat.depth32float,
                    usage=wgpu.TextureUsage.RENDER_ATTACHMENT)
                created.append(z_hi)
                dh_v, ch_v, zh_v = depth_hi.create_view(), colour_hi.create_view(), z_hi.create_view()
                res_group = self.device.create_bind_group(layout=self.res_layout, entries=[
                    {'binding': 0, 'resource': dh_v}, {'binding': 1, 'resource': ch_v}])
                got = (depth_t, colour_t, z_hi, depth_hi, colour_hi, res_group, depth_v, colour_v, zh_v, dh_v, ch_v,
                       stage_b, bpr, plane_sz)
        except BaseException:
            destroy(*created)
            raise
        self._targets[key] = got
        return got

    def close(self):
        with self._lock:
            self._finalizer()
            self._mesh = ((), None, 0)
            self._pos_ring = ()
            self._mesh_hist = []
            self._last_resolved = None

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()
        return False

    def _view(self, m, cam, centre, reach, lights, *, rig, fsaa):
        """The view `m` about `centre` by `cam`, the `lights` (key, fill) and the `rig` into the card's uniform, LIT_WGSL's
        struct: its array kept, its lights' directions too while they are the same."""
        from coaxial.model.blocks import numpy as np
        ub = self._u_buf
        if ub is None:
            ub = self._u_buf = np.zeros(UNIFORM_FLOATS, np.float32)
        distance = float(cam['distance'])
        near, far = 1.0 / max(1e-3, distance - reach), 1.0 / (distance + reach)
        mf = np.asarray(m, np.float32).ravel()
        ub[0:3], ub[3], ub[4:7], ub[7], ub[8:11], ub[11] = mf[0:3], 0.0, mf[3:6], 0.0, mf[6:9], 0.0
        ub[12], ub[13], ub[14], ub[15] = cam['cx'], cam['cy'], cam['scale'], cam.get('aspect', 0.5)
        ub[16], ub[17], ub[18], ub[19] = distance, int(cam['width']), int(cam['height']), 1.0 if fsaa else 0.0
        ub[20], ub[21], ub[22], ub[23] = near, 1.0 / max(1e-6, near - far), LAYER_M, 0.0
        ub[24:27], ub[27] = centre[0:3], 0.0
        l_key = (tuple(lights[0]), tuple(lights[1]))
        if self._u_light is None or self._u_light[0] != l_key:
            uk, uf = _unit(lights[0]), _unit(lights[1])
            self._u_light = (l_key, np.array([uk[0], uk[1], uk[2], 0.0, uf[0], uf[1], uf[2], GLOSS], np.float32))
        ub[28:36] = self._u_light[1]
        ub[36:52] = 0.0 if rig is None else np.asarray(rig, np.float32)
        assert self.uniform is not None
        self.device.queue.write_buffer(self.uniform, 0, ub)

    def _encode(self, got, mesh, width, height, *, fsaa):
        """The frame's commands: the `mesh` (buffers, indices, how many) drawn into the targets `got` (`_targets_for`) - with
        `fsaa` its sixteen samples side by side, then resolved -, both copied to the buffer it is read from."""
        import wgpu
        (depth_t, colour_t, _z_t, _depth_hi, _colour_hi, res_group,
         depth_v, colour_v, z_v, dh_v, ch_v, stage_b, bpr, plane_sz) = got
        buffers, indices, count = mesh
        encoder = self.device.create_command_encoder()
        clear = {'load_op': wgpu.LoadOp.clear, 'store_op': wgpu.StoreOp.store,
                 'clear_value': (0, 0, 0, 0)}
        rp = encoder.begin_render_pass(
            color_attachments=[dict(clear, view=dh_v if fsaa else depth_v), dict(clear, view=ch_v if fsaa else colour_v)],
            depth_stencil_attachment={'view': z_v, 'depth_clear_value': 1.0,
                                      'depth_load_op': wgpu.LoadOp.clear,
                                      'depth_store_op': wgpu.StoreOp.store})
        rp.set_pipeline(self.pipeline)
        rp.set_bind_group(0, self.group)
        for k, buffer in enumerate(buffers):
            rp.set_vertex_buffer(k, buffer)
        rp.set_index_buffer(indices, wgpu.IndexFormat.uint32)
        if fsaa:
            for s in range(16):
                ox, oy = (s & 3) * width, (s >> 2) * height
                rp.set_viewport(ox, oy, width, height, 0.0, 1.0)
                rp.set_scissor_rect(ox, oy, width, height)
                rp.draw_indexed(count, 1, 0, 0, s)
        else:
            rp.draw_indexed(count)
        rp.end()
        if fsaa:
            rp_res = encoder.begin_render_pass(
                color_attachments=[dict(clear, view=depth_v), dict(clear, view=colour_v)])
            rp_res.set_pipeline(self.res_pipeline)
            rp_res.set_bind_group(0, res_group)
            rp_res.draw(3)
            rp_res.end()
        for texture, offset in ((depth_t, 0), (colour_t, plane_sz)):
            encoder.copy_texture_to_buffer(
                {'texture': texture},
                {'buffer': stage_b, 'offset': offset, 'bytes_per_row': bpr, 'rows_per_image': height},
                (width, height, 1))
        return encoder.finish()

    def _remember(self, mesh, pos_c, m, cam, centre, *, clock, blurred, index):
        """The frame at `clock` kept for the motion blur (`mesh_motion.mesh_spec`), the last of the same clock in its
        place, three at most; with no clock none is kept. The frame's corners sampled up to the last the first
        `blurred` of `index` draw - a posing lays that part first -: a part left sharp, a wingbeat, moves none of the
        samples the mesh's stillness, surge and span are read off."""
        from coaxial.model.blocks import numpy as np
        if clock is None:
            self._mesh_hist.clear()
            return
        buffers, indices, count = mesh
        c_val = float(clock)
        drawn = count if blurred is None else min(count, int(blurred))
        held = len(pos_c) if blurred is None else int(index[:drawn].max(initial=0)) + 1
        stride = max(1, held // 256)
        snap = (buffers[0], buffers[1], buffers[3], indices, drawn, len(pos_c),
                np.asarray(m, np.float32).reshape(3, 3).copy(),
                np.asarray(centre, np.float32).ravel()[:3].copy(),
                (float(cam['cx']), float(cam['cy']), float(cam['scale']),
                 float(cam.get('aspect', 0.5)), float(cam['distance']), float(int(cam['width'])), float(int(cam['height']))),
                c_val, pos_c[:held:stride].copy())
        if self._mesh_hist and abs(c_val - self._mesh_hist[-1][9]) <= 1e-6:
            self._mesh_hist[-1] = snap
            return
        self._mesh_hist.append(snap)
        if len(self._mesh_hist) > 3:
            del self._mesh_hist[:-3]


    def raster(self, positions, normals, uv, material, index, m, cam, *, centre, reach,
               key=KEY, fill=FILL, fsaa=None, clock=None, rig=None, blurred=None):
        """`(depth, colour)`: `(height, width)` f32 `ooz` (0 uncovered) and `(height, width, 4)` u8
        RGB plus sub-dot coverage/screen byte, rendered at pure 16-rooks FSAA when `fsaa` is True.
        `rig`, 16 floats, lights the surfaces from a fixed rig in place of the fill and the rim: ambient,
        sky and key weights, 1; the sky's direction, the spot's peak; the spot's direction (toward its
        light), 1 / (2 sigma^2) of its pool (m); a point on its axis, the specular weight - the directions
        and the point (from `centre`) in the camera's frame. `blurred`, the indices from the first the motion blur
        draws (`gpu_motion`): a craft's own frame, its parts flapping past a frame's sampling left sharp."""
        import wgpu
        from coaxial.model.blocks import numpy as np
        use_fsaa = self.fsaa if fsaa is None else bool(fsaa)
        width, height = int(cam['width']), int(cam['height'])
        pos_c = np.ascontiguousarray(positions, np.float32).reshape(-1, 3)
        nrm_c = np.ascontiguousarray(normals, np.float32).reshape(-1, 3)
        uv_c = np.ascontiguousarray(uv, np.float32).reshape(-1, 2)
        mat_c = np.ascontiguousarray(material, np.uint32).ravel()
        idx_c = np.ascontiguousarray(index, np.uint32).ravel()
        if width <= 0 or height <= 0 or len(pos_c) == 0 or len(idx_c) == 0:
            h0, w0 = max(0, height), max(0, width)
            return np.zeros((h0, w0), np.float32), np.zeros((h0, w0, 4), np.uint8)
        with self._lock:
            if self._state[0] is None:
                raise RigError('the lit raster is closed')
            self._view(m, cam, centre, reach, (key, fill), rig=rig, fsaa=use_fsaa)
            same_clock = bool(clock is not None and self._mesh_hist and abs(float(clock) - self._mesh_hist[-1][9]) <= 1e-6)
            mesh = self._upload([pos_c, nrm_c, uv_c, mat_c], idx_c, reuse_slot=same_clock)
            got = self._targets_for(width, height, use_fsaa)
            self.device.queue.submit([self._encode(got, mesh, width, height, fsaa=use_fsaa)])
            (depth_t, colour_t, *_hi), (depth_v, colour_v), (stage_b, bpr, plane_sz) = got, got[6:8], got[11:]
            self._last_resolved = (width, height, depth_t, colour_t, depth_v, colour_v, self._targets_gen)
            self._remember(mesh, pos_c, m, cam, centre, clock=clock, blurred=blurred, index=idx_c)
            stage_b.map_sync(wgpu.MapMode.READ)
            try:
                mapped: Any = stage_b.read_mapped()
                raw = np.frombuffer(mapped, np.uint8)
                depth = _plane(raw[:plane_sz], height, bpr, width * 4).view(np.float32)
                colour = _plane(raw[plane_sz:plane_sz * 2], height, bpr, width * 4).reshape(height, width, 4)
            finally:
                stage_b.unmap()
        return depth, colour
