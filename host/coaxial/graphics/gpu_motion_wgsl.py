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
    o.weight = exp(-1.35 * frac);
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
@group(0) @binding(0) var accum_tex: texture_2d<f32>;
@group(0) @binding(1) var craft_depth: texture_2d<f32>;
@group(0) @binding(2) var craft_colour: texture_2d<f32>;
@group(0) @binding(3) var noise_tex: texture_2d<f32>;
@group(0) @binding(4) var<uniform> m_u: vec4<f32>; // vx_px, vy_px, has_craft, has_world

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
    var bits = array<u32, 8>(1u, 8u, 2u, 16u, 4u, 32u, 64u, 128u);

    // 1. Craft true-color fine-scanline motion streaks (reads pure 16x FSAA VRAM directly, zero depth edit).
    if (m_u.z > 0.5) {
        var c_mask = 0u;
        var c_lin = vec3<f32>(0.0);
        var c_w = 0.0;
        let v = m_u.xy;
        // Alternating scanline rows dy = 1 and dy = 3 keep streaks hairline-thin (never solid 8-dot blocks).
        for (var dy = 1; dy < 4; dy = dy + 2) {
            for (var dx = 0; dx < 2; dx = dx + 1) {
                let p = vec2<i32>(x0 + dx, y0 + dy);
                if (textureLoad(craft_depth, p, 0).x > 0.0) { continue; }
                var slin = vec3<f32>(0.0);
                var sw = 0.0;
                for (var s = 1; s <= 8; s = s + 1) {
                    let t = f32(s) / 8.0;
                    let q = clamp(p + vec2<i32>(round(v * t)), vec2<i32>(0, 0), dims - vec2<i32>(1, 1));
                    let dq = textureLoad(craft_depth, q, 0).x;
                    if (dq > 0.0) {
                        let cq = textureLoad(craft_colour, q, 0);
                        let w = exp(-1.25 * t);
                        slin = slin + (cq.rgb * cq.rgb) * w;
                        sw = sw + w;
                    }
                }
                if (sw > 0.05) {
                    let dens = 1.0 - exp(-1.65 * sw);
                    let bn = textureLoad(noise_tex, vec2<i32>(p.x & 63, p.y & 63), 0).x;
                    if (dens > 0.12 && pow(dens, 0.80) > bn * 0.80) {
                        let k = u32(dy * 2 + dx);
                        c_mask = c_mask | bits[k];
                        let true_c = sqrt(slin / max(sw, 1e-5));
                        let gain = 0.66 + 0.32 * dens;
                        c_lin = c_lin + min(vec3<f32>(1.0), true_c * gain) * sw;
                        c_w = c_w + sw;
                    }
                }
            }
        }
        if (c_mask != 0u) {
            let rgb = clamp(c_lin / max(c_w, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0));
            return vec4<f32>(round(rgb * 6.0) / 6.0, f32(c_mask) / 255.0);
        }
    }

    // 2. World true-color peak-scanline hairline streaks (max 2 dots/cell on strongest sub-row, zero blocks).
    if (m_u.w > 0.5) {
        var best_dy = 0;
        var best_row_a = 0.0;
        for (var dy = 0; dy < 4; dy = dy + 1) {
            let a0 = textureLoad(accum_tex, vec2<i32>(x0, y0 + dy), 0).a;
            let a1 = textureLoad(accum_tex, vec2<i32>(x0 + 1, y0 + dy), 0).a;
            let ra = a0 + a1;
            if (ra > best_row_a) {
                best_row_a = ra;
                best_dy = dy;
            }
        }
        if (best_row_a > 0.055) {
            var w_mask = 0u;
            var w_rgb = vec3<f32>(0.0);
            var w_sum = 0.0;
            for (var dx = 0; dx < 2; dx = dx + 1) {
                let p = vec2<i32>(x0 + dx, y0 + best_dy);
                let ac = textureLoad(accum_tex, p, 0);
                if (ac.a > 0.055) {
                    let dens = 1.0 - exp(-2.3 * ac.a);
                    let bn = textureLoad(noise_tex, vec2<i32>(p.x & 63, p.y & 63), 0).x;
                    if (dens > 0.16 && pow(dens, 0.85) > bn * 0.80) {
                        let k = u32(best_dy * 2 + dx);
                        w_mask = w_mask | bits[k];
                        let true_col = ac.rgb / max(ac.a, 1e-5);
                        let fade = 0.64 + 0.34 * dens;
                        w_rgb = w_rgb + true_col * fade * ac.a;
                        w_sum = w_sum + ac.a;
                    }
                }
            }
            if (w_mask != 0u) {
                let c = clamp(w_rgb / max(w_sum, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0));
                return vec4<f32>(round(c * 6.0) / 6.0, f32(w_mask) / 255.0);
            }
        }
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
"""
