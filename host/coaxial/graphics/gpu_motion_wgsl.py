"""WGSL shaders for non-blocky, true-color fine-scanline GPU motion blur on craft and 3D world."""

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
    // Exponential CRT oscilloscope phosphor decay: visible edge wake, clean rapid tail fade.
    o.weight = exp(-2.75 * frac);
    return o;
}

@fragment
fn fs(i: VOut) -> @location(0) vec4<f32> {
    let size = u.cam2.x / max(i.kind_depth.y, 1e-4);
    let fg = smoothstep(0.18, 0.65, size);
    if (fg < 0.04) { discard; }
    if (i.kind_depth.x > 0.5) {
        if (size < u.misc.y) { discard; }
        let t = clamp((size - u.misc.y) / max(1.0 - u.misc.y, 1e-4), 0.0, 1.0);
        let share = u.misc.z + (1.0 - u.misc.z) * t;
        let w = i.weight * fg * 0.95;
        return vec4<f32>(i.col * share * w, w);
    }
    let share = 0.22 + 0.78 * clamp(size, 0.0, 1.0);
    let w = i.weight * fg * 0.78;
    return vec4<f32>(i.col * share * w, w);
}
"""

MOTION_RESOLVE_WGSL = """
struct MU {
    vel: vec4<f32>,    // vx_px, vy_px, has_craft, has_world
    phase: vec4<f32>,  // frame_id, craft_gain, world_gain, 0
};
@group(0) @binding(0) var accum_tex: texture_2d<f32>;
@group(0) @binding(1) var craft_depth: texture_2d<f32>;
@group(0) @binding(2) var craft_colour: texture_2d<f32>;
@group(0) @binding(3) var noise_tex: texture_2d<f32>;
@group(0) @binding(4) var<uniform> m_u: MU;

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

    // 1. Craft stochastic CRT oscilloscope phosphor decay (pure 16x FSAA VRAM read, nonlinear gain).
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
            let out_c = clamp(rgb / max(wsum, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0));
            return vec4<f32>(round(out_c * 8.0) / 8.0, f32(c_mask) / 255.0);
        }
    }

    // 2. World stochastic CRT oscilloscope phosphor decay (nonlinear gain, zero slow-motion halos).
    if (m_u.vel.w > 0.5 && m_u.phase.z > 0.02) {
        let w_gain = m_u.phase.z;
        var b1_k = 0u; var b1_sc = -1.0; var b1_col = vec3<f32>(0.0); var b1_w = 0.0;
        var b2_k = 0u; var b2_sc = -1.0; var b2_col = vec3<f32>(0.0); var b2_w = 0.0;
        var peak_d = 0.0;
        for (var dy = 0; dy < 4; dy = dy + 1) {
            for (var dx = 0; dx < 2; dx = dx + 1) {
                let p = vec2<i32>(x0 + dx, y0 + dy);
                let ac = textureLoad(accum_tex, p, 0);
                if (ac.a > 0.04) {
                    let norm_e = clamp(ac.a / 1.9, 0.0, 1.0);
                    let dens = (1.0 - exp(-1.90 * ac.a)) * (0.28 + 0.72 * w_gain);
                    let g = sto_grain(p, f_id + 13.0);
                    let sc = pow(dens, 0.84) - g * 0.84;
                    if (dens > 0.11 && sc > 0.0) {
                        peak_d = max(peak_d, dens);
                        let true_col = ac.rgb / max(ac.a, 1e-5);
                        let fade = (0.28 + 0.56 * pow(norm_e, 0.60)) * (0.55 + 0.45 * w_gain);
                        let lit_c = true_col * fade;
                        let k = u32(dy * 2 + dx);
                        if (sc > b1_sc) {
                            b2_k = b1_k; b2_sc = b1_sc; b2_col = b1_col; b2_w = b1_w;
                            b1_k = k; b1_sc = sc; b1_col = lit_c; b1_w = ac.a;
                        } else if (sc > b2_sc) {
                            b2_k = k; b2_sc = sc; b2_col = lit_c; b2_w = ac.a;
                        }
                    }
                }
            }
        }
        if (b1_sc > 0.0) {
            var w_mask = bits[b1_k];
            var rgb = b1_col * b1_w;
            var wsum = b1_w;
            if (b2_sc > 0.0 && peak_d > 0.35) {
                w_mask = w_mask | bits[b2_k];
                rgb = rgb + b2_col * b2_w;
                wsum = wsum + b2_w;
            }
            let out_c = clamp(rgb / max(wsum, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0));
            return vec4<f32>(round(out_c * 8.0) / 8.0, f32(w_mask) / 255.0);
        }
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
"""
