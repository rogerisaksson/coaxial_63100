"""WGSL shaders for non-blocky, true-color fine-scanline GPU motion blur on 3D meshes and world."""

WORLD_ACCUM_WGSL = """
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
    @location(2) @interpolate(flat) weight: f32,
};

@vertex
fn vs(@location(0) p: vec3<f32>, @location(1) col_kind: vec4<f32>,
      @builtin(instance_index) k: u32) -> VOut {
    let frac = (f32(k) + 0.5) / max(u.misc.w, 1.0);
    let tau = clamp(frac * u.cam2.w, 0.0, 1.35);
    let ct = mix(u.centre.xyz, u.cprev.xyz, tau);
    let m0_raw = mix(u.m0.xyz, u.mp0.xyz, tau);
    let m1_raw = mix(u.m1.xyz, u.mp1.xyz, tau);
    let m2_raw = mix(u.m2.xyz, u.mp2.xyz, tau);
    // Re-orthonormalize camera basis so shutter > 1 never shears or degenerates world lines.
    let l2 = length(m2_raw);
    let rm2 = select(u.m2.xyz, m2_raw / max(l2, 1e-6), l2 > 1e-6);
    let x0 = cross(m1_raw, rm2);
    let l0 = length(x0);
    let rm0 = select(m0_raw / max(length(m0_raw), 1e-6), x0 / max(l0, 1e-6), l0 > 1e-6);
    let rm1 = cross(rm2, rm0);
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
    // Exponential CRT oscilloscope phosphor decay: visible edge wake, clean rapid tail fade.
    o.weight = exp(-2.25 * frac);
    return o;
}

@fragment
fn fs(i: VOut) -> @location(0) vec4<f32> {
    let size = u.cam2.x / max(i.kind_depth.y, 1e-4);
    let fg = smoothstep(0.14, 0.52, size);
    if (fg < 0.04) { discard; }
    if (i.kind_depth.x > 0.5) {
        if (size < u.misc.y) { discard; }
        let t = clamp((size - u.misc.y) / max(1.0 - u.misc.y, 1e-4), 0.0, 1.0);
        let share = u.misc.z + (1.0 - u.misc.z) * t;
        let w = clamp(i.weight * fg * 1.05, 0.0, 2.0);
        return vec4<f32>(i.col * share * w, w);
    }
    let share = 0.42 + 0.58 * clamp(size, 0.0, 1.0);
    let w = clamp(i.weight * fg * 0.95, 0.0, 2.0);
    return vec4<f32>(i.col * share * w, w);
}
"""

MESH_ACCUM_WGSL = """
struct UMesh {
    m0_0: vec4<f32>, m0_1: vec4<f32>, m0_2: vec4<f32>,
    m1_0: vec4<f32>, m1_1: vec4<f32>, m1_2: vec4<f32>,
    m2_0: vec4<f32>, m2_1: vec4<f32>, m2_2: vec4<f32>,
    c0: vec4<f32>, c1: vec4<f32>, c2: vec4<f32>,
    cam0: vec4<f32>,   // cx0, cy0, scale0, aspect0
    cam0b: vec4<f32>,  // distance0, width, height, dt0
    cam1: vec4<f32>,   // cx1, cy1, scale1, aspect1
    cam1b: vec4<f32>,  // distance1, dt1, slices, span_scale
    cam2: vec4<f32>,   // cx2, cy2, scale2, aspect2
    light: vec4<f32>,  // key.x, key.y, key.z, max_disp_px
    cam2b: vec4<f32>,  // distance2, has_prev2, inv_ref_h, 0
};
@group(0) @binding(0) var<uniform> u: UMesh;

struct MOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) n: vec3<f32>,
    @location(1) gw: vec2<f32>,
    @location(2) @interpolate(flat) material: u32,
};

fn to_view(p: vec3<f32>, c: vec3<f32>, r0: vec3<f32>, r1: vec3<f32>, r2: vec3<f32>) -> vec3<f32> {
    let q = p - c;
    return vec3<f32>(dot(r0, q), dot(r1, q), dot(r2, q));
}

fn to_scr(q: vec3<f32>, cam: vec4<f32>, dist: f32) -> vec2<f32> {
    let w = 1.0 / max(dist - q.z, 0.05);
    return vec2<f32>(cam.x + cam.z * w * q.x, cam.y - cam.z * cam.w * w * q.y);
}

@vertex
fn vs(@location(0) p0: vec3<f32>, @location(1) p1: vec3<f32>, @location(2) p2: vec3<f32>,
      @location(3) n0: vec3<f32>, @location(4) material: u32,
      @builtin(instance_index) k: u32) -> MOut {
    let q0 = to_view(p0, u.c0.xyz, u.m0_0.xyz, u.m0_1.xyz, u.m0_2.xyz);
    let q1 = to_view(p1, u.c1.xyz, u.m1_0.xyz, u.m1_1.xyz, u.m1_2.xyz);
    let q2 = to_view(p2, u.c2.xyz, u.m2_0.xyz, u.m2_1.xyz, u.m2_2.xyz);
    let dt0 = max(u.cam0b.w, 0.012);
    let dt1 = max(u.cam1b.y, 0.012);
    let cw0 = u.cam0b.x - q0.z;
    let cw1 = u.cam1b.x - q1.z;
    let cw2 = u.cam2b.x - q2.z;
    var o: MOut;
    if (cw0 <= 0.12 || cw1 <= 0.12) {
        o.pos = vec4<f32>(0.0, 0.0, -2.0, 1.0);
        o.n = vec3<f32>(0.0, 0.0, 1.0);
        o.gw = vec2<f32>(0.0, 0.0);
        o.material = material;
        return o;
    }
    // Pure viewport/camera-relative 3D (X, Y, Z) motion in scale-invariant viewport-dot units.
    // Camera-locked steady motion cancels identically to ~0; viewport X/Y whips, torque-roll tips,
    // flapping wings, and fast articulated limbs retain exact 3D viewport velocity and acceleration.
    let s0 = to_scr(q0, u.cam0, u.cam0b.x);
    let s1 = to_scr(q1, u.cam1, u.cam1b.x);
    let s2 = to_scr(q2, u.cam2, u.cam2b.x);
    let ds0 = s0 - s1;
    let ds1 = s1 - s2;
    let ds_px = length(ds0);
    let max_jump = 0.45 * max(u.cam0b.y, u.cam0b.z);
    if (ds_px > max_jump) {
        o.pos = vec4<f32>(0.0, 0.0, -2.0, 1.0);
        o.n = vec3<f32>(0.0, 0.0, 1.0);
        o.gw = vec2<f32>(0.0, 0.0);
        o.material = material;
        return o;
    }
    let v_xy = ds0 / dt0;
    let v_xy1 = ds1 / dt1;
    let k0 = u.cam0.z / max(cw0, 0.12);
    let k1 = u.cam1.z / max(cw1, 0.12);
    let k2 = u.cam2.z / max(cw2, 0.12);
    let vz0 = (q0.z * k0 - q1.z * k1) / dt0;
    let vz1 = (q1.z * k1 - q2.z * k2) / dt1;
    let v3 = vec3<f32>(v_xy.x, v_xy.y, vz0 * 0.72);
    let v3_prev = vec3<f32>(v_xy1.x, v_xy1.y, vz1 * 0.72);
    let has_p2 = (u.cam2b.y > 0.5) && (cw2 > 0.12);
    let a3 = select(vec3<f32>(0.0), (v3 - v3_prev) / max(0.5 * (dt0 + dt1), 0.012), has_p2);

    let inv_h = select(1.0 / max(u.cam0b.z, 32.0), u.cam2b.z, u.cam2b.z > 0.0);
    let xy_spd = length(v_xy) * inv_h;
    let xyz_spd = length(v3) * inv_h;
    let xyz_acc = length(a3) * inv_h;

    // Resolution-independent nonlinear gate in viewport-heights/s & /s^2: silent when still,
    // slow, or smoothly camera-locked; activates crisply on viewport X-Y-Z whips, banks & accelerations.
    let g_xyz = pow(clamp((xyz_spd - 0.22) / 0.62, 0.0, 1.0), 1.25);
    let g_xy = pow(clamp((xy_spd - 0.20) / 0.58, 0.0, 1.0), 1.30);
    let moving = select(0.0, 1.0, xyz_spd > 0.08 || xy_spd > 0.07);
    let g_acc = pow(clamp((xyz_acc - 0.95) / 4.40, 0.0, 1.0), 1.12) * moving;
    let v_gain = clamp(max(max(g_xyz, g_xy), 0.95 * g_acc) + 0.30 * g_xyz * g_acc, 0.0, 1.0);

    let slices = max(u.cam1b.z, 1.0);
    let frac = (f32(k) + 0.5) / slices;
    let raw_span = u.cam1b.w * (1.28 + 1.55 * v_gain);
    let span = select(0.0, min(raw_span, u.light.w / max(ds_px, 0.25)), v_gain >= 0.02);
    let tau = frac * span;
    // Bounded strictly-trailing curved path: linear motion trails straight behind, while
    // perpendicular turn curvature bends smoothly by frac^2 (never diverging at tau > 1).
    let lin_disp = -ds0 * tau;
    let dir = select(vec2<f32>(0.0), ds0 / max(ds_px, 1e-4), ds_px > 1e-3);
    let dds_raw = select(vec2<f32>(0.0), ds0 - ds1 * clamp(dt0 / dt1, 0.25, 4.0), has_p2);
    let dds_perp = dds_raw - dir * dot(dds_raw, dir);
    let bend_cap = 0.30 * length(lin_disp);
    let perp_len = length(dds_perp);
    let bend = select(vec2<f32>(0.0), dds_perp * min(1.0, bend_cap / max(perp_len, 1e-4)), perp_len > 1e-4);
    var disp = lin_disp + bend * (0.5 * frac * frac);
    let disp_len = length(disp);
    disp = disp * min(1.0, u.light.w / max(disp_len, 1e-4));
    let s_k = s0 + disp;

    o.pos = vec4<f32>((s_k.x + 0.5) / u.cam0b.y * 2.0 - 1.0,
                      1.0 - (s_k.y + 0.5) / u.cam0b.z * 2.0, 0.5, 1.0);
    o.n = vec3<f32>(dot(u.m0_0.xyz, n0), dot(u.m0_1.xyz, n0), dot(u.m0_2.xyz, n0));
    let e_gain = select(0.0, pow(v_gain, 0.62), v_gain >= 0.02);
    o.gw = vec2<f32>(v_gain, e_gain * exp(-2.10 * frac) * (6.2 / slices));
    o.material = material;
    return o;
}

@fragment
fn fs(i: MOut) -> @location(0) vec4<f32> {
    if (i.gw.x < 0.025) { discard; }
    var palette = array<vec3<f32>, 4>(vec3<f32>(0.58, 0.64, 0.72), vec3<f32>(0.96, 0.79, 0.69),
                                      vec3<f32>(0.80, 0.83, 0.88), vec3<f32>(0.35, 0.85, 1.0));
    let n_len = length(i.n);
    var n = select(vec3<f32>(0.0, 0.0, 1.0), i.n / max(n_len, 1e-6), n_len > 1e-6);
    n = select(n, -n, n.z < 0.0);
    let key = max(dot(n, u.light.xyz), 0.0);
    let rim = pow(1.0 - clamp(n.z, 0.0, 1.0), 3.0);
    var base = palette[min(i.material, 3u)];
    if (i.material >= 16777216u) {
        let c = i.material & 16777215u;
        base = vec3<f32>(f32((c >> 16u) & 255u), f32((c >> 8u) & 255u), f32(c & 255u)) / 255.0;
    }
    var col = base * (0.28 + 0.82 * key) + vec3<f32>(0.72, 0.84, 1.0) * rim * 0.48;
    if (i.material == 3u || (i.material & 536870912u) != 0u) { col = base * (0.75 + 0.25 * key); }
    let peak = max(max(col.r, col.g), col.b);
    if (peak < 0.06) { discard; }
    let w = clamp(i.gw.y, 0.0, 2.0);
    return vec4<f32>(clamp(col, vec3<f32>(0.0), vec3<f32>(1.0)) * w, w);
}
"""

MOTION_RESOLVE_WGSL = """
struct MU {
    vel: vec4<f32>,    // vx_px, vy_px, has_craft_vel, has_world
    phase: vec4<f32>,  // frame_id, craft_gain, world_gain, has_mesh_acc
};
@group(0) @binding(0) var accum_tex: texture_2d<f32>;
@group(0) @binding(1) var craft_depth: texture_2d<f32>;
@group(0) @binding(2) var craft_colour: texture_2d<f32>;
@group(0) @binding(3) var noise_tex: texture_2d<f32>;
@group(0) @binding(4) var<uniform> m_u: MU;
@group(0) @binding(5) var mesh_acc_tex: texture_2d<f32>;

// Spatiotemporal CRT phosphor grain: R2-shifted void-and-cluster blue noise + Jimenez IGN.
fn sto_grain(p: vec2<i32>, f: f32) -> f32 {
    let ox = i32(floor(fract(f * 0.7548776662) * 64.0));
    let oy = i32(floor(fract(f * 0.5698402910) * 64.0));
    let bn = textureLoad(noise_tex, vec2<i32>((p.x + ox) & 63, (p.y + oy) & 63), 0).x;
    let fp = vec2<f32>(p) + vec2<f32>(f * 5.588238, f * 5.588238);
    let ign = fract(52.9829189 * fract(dot(fp, vec2<f32>(0.06711056, 0.00583715))));
    return mix(bn, ign, 0.42);
}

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
    let dims = vec2<i32>(textureDimensions(craft_depth));
    let f_id = m_u.phase.x;
    var bits = array<u32, 8>(1u, 8u, 2u, 16u, 4u, 32u, 64u, 128u);

    // 1. Universal 3D per-vertex mesh CRT oscilloscope phosphor decay (wings, arms, limbs, hulls).
    if (m_u.phase.w > 0.5) {
        var b1_k = 0u; var b1_sc = -1.0; var b1_col = vec3<f32>(0.0); var b1_w = 0.0;
        var b2_k = 0u; var b2_sc = -1.0; var b2_col = vec3<f32>(0.0); var b2_w = 0.0;
        var peak_d = 0.0;
        for (var dy = 0; dy < 4; dy = dy + 1) {
            for (var dx = 0; dx < 2; dx = dx + 1) {
                let p = vec2<i32>(x0 + dx, y0 + dy);
                if (textureLoad(craft_depth, p, 0).x > 0.0) { continue; }
                let ac = textureLoad(mesh_acc_tex, p, 0);
                let ac_a = clamp(ac.a, 0.0, 64.0);
                let ac_rgb = clamp(ac.rgb, vec3<f32>(0.0), vec3<f32>(64.0));
                if (ac_a > 0.025) {
                    let norm_e = clamp(ac_a / 1.25, 0.0, 1.0);
                    let dens = 1.0 - exp(-2.55 * ac_a);
                    let g = sto_grain(p, f_id);
                    let sc = pow(dens, 0.72) - g * 0.74;
                    if (dens > 0.075 && sc > 0.0) {
                        peak_d = max(peak_d, dens);
                        let true_c = min(vec3<f32>(1.0), (ac_rgb / max(ac_a, 1e-5)) * 1.32 + vec3<f32>(0.09));
                        let fade = 0.52 + 0.48 * pow(norm_e, 0.48);
                        let lit_c = min(vec3<f32>(1.0), true_c * fade);
                        let k = u32(dy * 2 + dx);
                        if (sc > b1_sc) {
                            b2_k = b1_k; b2_sc = b1_sc; b2_col = b1_col; b2_w = b1_w;
                            b1_k = k; b1_sc = sc; b1_col = lit_c; b1_w = ac_a;
                        } else if (sc > b2_sc) {
                            b2_k = k; b2_sc = sc; b2_col = lit_c; b2_w = ac_a;
                        }
                    }
                }
            }
        }
        if (b1_sc > 0.0) {
            var m_mask = bits[b1_k];
            var rgb = b1_col * b1_w;
            var wsum = b1_w;
            if (b2_sc > 0.0 && peak_d > 0.24) {
                m_mask = m_mask | bits[b2_k];
                rgb = rgb + b2_col * b2_w;
                wsum = wsum + b2_w;
            }
            let out_c = floor(clamp(rgb / max(wsum, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0)) * 7.0 + 0.5) * (32.0 / 255.0);
            return vec4<f32>(out_c.r, out_c.g, out_c.b + (1.0 / 255.0), f32(m_mask) / 255.0);
        }
    }

    // 2. Fallback 2D velocity craft streak (when caller supplies explicit craft_vel without mesh history).
    if (m_u.vel.z > 0.5 && m_u.phase.y > 0.02) {
        let v = m_u.vel.xy;
        let c_gain = m_u.phase.y;
        var b1_k = 0u; var b1_sc = -1.0; var b1_col = vec3<f32>(0.0); var b1_w = 0.0;
        var b2_k = 0u; var b2_sc = -1.0; var b2_col = vec3<f32>(0.0); var b2_w = 0.0;
        var peak_d = 0.0;
        for (var dy = 0; dy < 4; dy = dy + 1) {
            for (var dx = 0; dx < 2; dx = dx + 1) {
                let p = vec2<i32>(x0 + dx, y0 + dy);
                if (textureLoad(craft_depth, p, 0).x > 0.0) { continue; }
                let g = sto_grain(p, f_id);
                var slin = vec3<f32>(0.0);
                var sw = 0.0;
                for (var s = 1; s <= 10; s = s + 1) {
                    let t = (f32(s) - 0.5 + g * 0.85) / 10.0;
                    let q = clamp(p + vec2<i32>(round(v * t)), vec2<i32>(0, 0), dims - vec2<i32>(1, 1));
                    if (textureLoad(craft_depth, q, 0).x > 0.0) {
                        let cq = textureLoad(craft_colour, q, 0);
                        let w = exp(-2.35 * t);
                        slin = slin + (cq.rgb * cq.rgb) * w;
                        sw = sw + w;
                    }
                }
                if (sw > 0.04) {
                    let dens = (1.0 - exp(-1.95 * sw)) * (0.35 + 0.65 * c_gain);
                    let sc = pow(dens, 0.80) - g * 0.82;
                    if (dens > 0.10 && sc > 0.0) {
                        peak_d = max(peak_d, dens);
                        let true_c = min(vec3<f32>(1.0), sqrt(slin / max(sw, 1e-5)) * 1.25 + vec3<f32>(0.07));
                        let gain = (0.36 + 0.56 * pow(dens, 0.58)) * (0.58 + 0.42 * c_gain);
                        let lit_c = min(vec3<f32>(1.0), true_c * gain);
                        let k = u32(dy * 2 + dx);
                        if (sc > b1_sc) {
                            b2_k = b1_k; b2_sc = b1_sc; b2_col = b1_col; b2_w = b1_w;
                            b1_k = k; b1_sc = sc; b1_col = lit_c; b1_w = sw;
                        } else if (sc > b2_sc) {
                            b2_k = k; b2_sc = sc; b2_col = lit_c; b2_w = sw;
                        }
                    }
                }
            }
        }
        if (b1_sc > 0.0) {
            var c_mask = bits[b1_k];
            var rgb = b1_col * b1_w;
            var wsum = b1_w;
            if (b2_sc > 0.0 && peak_d > 0.34) {
                c_mask = c_mask | bits[b2_k];
                rgb = rgb + b2_col * b2_w;
                wsum = wsum + b2_w;
            }
            let out_c = floor(clamp(rgb / max(wsum, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0)) * 7.0 + 0.5) * (32.0 / 255.0);
            return vec4<f32>(out_c.r, out_c.g, out_c.b + (1.0 / 255.0), f32(c_mask) / 255.0);
        }
    }

    // 3. World & obstacle course stochastic CRT oscilloscope phosphor decay (nonlinear + accel-gated).
    if (m_u.vel.w > 0.5 && m_u.phase.z > 0.02) {
        let w_gain = m_u.phase.z;
        var b1_k = 0u; var b1_sc = -1.0; var b1_col = vec3<f32>(0.0); var b1_w = 0.0;
        var b2_k = 0u; var b2_sc = -1.0; var b2_col = vec3<f32>(0.0); var b2_w = 0.0;
        var peak_d = 0.0;
        for (var dy = 0; dy < 4; dy = dy + 1) {
            for (var dx = 0; dx < 2; dx = dx + 1) {
                let p = vec2<i32>(x0 + dx, y0 + dy);
                let ac = textureLoad(accum_tex, p, 0);
                let ac_a = clamp(ac.a, 0.0, 64.0);
                let ac_rgb = clamp(ac.rgb, vec3<f32>(0.0), vec3<f32>(64.0));
                if (ac_a > 0.04) {
                    let norm_e = clamp(ac_a / 1.6, 0.0, 1.0);
                    let dens = (1.0 - exp(-2.15 * ac_a)) * (0.34 + 0.66 * w_gain);
                    let g = sto_grain(p, f_id + 13.0);
                    let sc = pow(dens, 0.78) - g * 0.78;
                    if (dens > 0.10 && sc > 0.0) {
                        peak_d = max(peak_d, dens);
                        let true_col = ac_rgb / max(ac_a, 1e-5);
                        let fade = (0.48 + 0.52 * pow(norm_e, 0.50)) * (0.65 + 0.35 * w_gain);
                        let lit_c = min(vec3<f32>(1.0), (true_col * 1.15 + vec3<f32>(0.03)) * fade);
                        let k = u32(dy * 2 + dx);
                        if (sc > b1_sc) {
                            b2_k = b1_k; b2_sc = b1_sc; b2_col = b1_col; b2_w = b1_w;
                            b1_k = k; b1_sc = sc; b1_col = lit_c; b1_w = ac_a;
                        } else if (sc > b2_sc) {
                            b2_k = k; b2_sc = sc; b2_col = lit_c; b2_w = ac_a;
                        }
                    }
                }
            }
        }
        if (b1_sc > 0.0) {
            var w_mask = bits[b1_k];
            var rgb = b1_col * b1_w;
            var wsum = b1_w;
            if (b2_sc > 0.0 && peak_d > 0.30) {
                w_mask = w_mask | bits[b2_k];
                rgb = rgb + b2_col * b2_w;
                wsum = wsum + b2_w;
            }
            let out_c = floor(clamp(rgb / max(wsum, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0)) * 7.0 + 0.5) * (32.0 / 255.0);
            return vec4<f32>(out_c.r, out_c.g, out_c.b, f32(w_mask) / 255.0);
        }
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
"""
