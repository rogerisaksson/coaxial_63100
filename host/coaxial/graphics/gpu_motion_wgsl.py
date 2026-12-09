"""WGSL shaders for GPU camera-shutter motion blur on 3D world scenery, ground grid, and lit craft."""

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
    let frac = f32(k) / max(u.misc.w - 1.0, 1.0);
    let span = frac - 0.45;
    let tau = span * u.cam2.w;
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
    // Symmetric Gaussian bell curve centered at live frame (tau = 0): optical blur, never a drop shadow.
    o.weight = exp(-5.0 * span * span);
    return o;
}

@fragment
fn fs(i: VOut) -> @location(0) vec4<f32> {
    let size = u.cam2.x / max(i.kind_depth.y, 1e-4);
    // Distance gate: blur foreground/midground rushing objects cleanly while keeping distant horizon calm & fast.
    let fg = smoothstep(0.32, 0.85, size);
    if (fg < 0.04) { discard; }
    if (i.kind_depth.x > 0.5) {
        if (size < u.misc.y) { discard; }
        let t = clamp((size - u.misc.y) / max(1.0 - u.misc.y, 1e-4), 0.0, 1.0);
        let share = u.misc.z + (1.0 - u.misc.z) * t;
        let w = i.weight * fg * 0.90;
        return vec4<f32>(i.col * share * w, w);
    }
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
    var live_lum = -1.0;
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
            let lum = lv.r + lv.g + lv.b;
            if (lv.a > live_prio + 0.1 || (lv.a >= live_prio - 0.1 && lum > live_lum)) {
                live_prio = lv.a;
                live_lum = lum;
                live_rgb = lv.rgb;
            }
        } else {
            let ac = textureLoad(accum_tex, q, 0);
            if (ac.a > 0.12) {
                let dens = 1.0 - exp(-0.90 * ac.a);
                let bn = textureLoad(noise_tex, vec2<i32>(q.x & 63, q.y & 63), 0).x;
                if (dens > 0.22 && pow(dens, 1.30) > bn) {
                    blur_mask = blur_mask | bits[k];
                    let true_col = ac.rgb / max(ac.a, 1e-5);
                    // Preserve luminous object color (0.85..1.0); blue-noise density carries optical fadeout.
                    let fade = 0.85 + 0.15 * dens;
                    blur_rgb = blur_rgb + true_col * fade * ac.a;
                    blur_w = blur_w + ac.a;
                }
            }
        }
    }
    if (live_mask != 0u) {
        let c = clamp(live_rgb, vec3<f32>(0.0), vec3<f32>(1.0));
        return vec4<f32>(round(c * 16.0) / 16.0, f32(live_mask) / 255.0);
    }
    if (blur_mask != 0u) {
        // Snap blur color onto the same 16-step palette as live edges so adjacent runs merge into one ANSI SGR.
        let c = clamp(blur_rgb / max(blur_w, 1e-5), vec3<f32>(0.0), vec3<f32>(1.0));
        return vec4<f32>(round(c * 16.0) / 16.0, f32(blur_mask) / 255.0);
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
"""

CRAFT_BLUR_WGSL = """
@group(0) @binding(0) var depth_in: texture_2d<f32>;
@group(0) @binding(1) var colour_in: texture_2d<f32>;
@group(0) @binding(2) var noise_tex: texture_2d<f32>;
@group(0) @binding(3) var<uniform> blur_u: vec4<f32>; // vx_px, vy_px, 0, 0

struct FOut {
    @location(0) ooz: f32,
    @location(1) colour: vec4<f32>,
};

@vertex
fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4<f32> {
    let x = f32((vi << 1u) & 2u) * 2.0 - 1.0;
    let y = 1.0 - f32(vi & 2u) * 2.0;
    return vec4<f32>(x, y, 0.0, 1.0);
}

fn sub_cov(hand_f: f32, d: f32) -> f32 {
    if (d <= 0.0) { return 0.0; }
    let h = u32(round(hand_f * 255.0));
    let miss = select(h & 15u, min(15u, 255u - h), h >= 240u);
    return f32(16u - miss) / 16.0;
}

@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> FOut {
    let dims = vec2<i32>(textureDimensions(depth_in));
    let p = vec2<i32>(i32(pos.x), i32(pos.y));
    let d0 = textureLoad(depth_in, p, 0).x;
    let c0 = textureLoad(colour_in, p, 0);
    let v = blur_u.xy;
    var sum_lin = vec3<f32>(0.0);
    var sum_cov = 0.0;
    var sum_gw = 0.0;
    var best_d = d0;
    for (var i = -4; i <= 4; i = i + 1) {
        let u_t = f32(i) * 0.25;
        let gw = exp(-3.0 * u_t * u_t);
        sum_gw = sum_gw + gw;
        let q = clamp(p + vec2<i32>(round(v * (u_t * 0.5))), vec2<i32>(0, 0), dims - vec2<i32>(1, 1));
        let dq = textureLoad(depth_in, q, 0).x;
        if (dq > 0.0) {
            let cq = textureLoad(colour_in, q, 0);
            let cov = sub_cov(cq.a, dq);
            let w = cov * gw;
            sum_lin = sum_lin + (cq.rgb * cq.rgb) * w;
            sum_cov = sum_cov + w;
            if (dq > best_d) { best_d = dq; }
        }
    }
    var out: FOut;
    // Preserve 100% of 16x FSAA edge coverage intact while directionally blending linear RGB along motion.
    if (d0 > 0.0) {
        let blurred = sqrt(sum_lin / max(sum_cov, 1e-6));
        out.ooz = d0;
        out.colour = vec4<f32>(mix(c0.rgb, blurred, 0.38), c0.a);
        return out;
    }
    let frac = sum_cov / max(sum_gw, 1e-6);
    if (frac <= 0.14) {
        out.ooz = 0.0;
        out.colour = vec4<f32>(0.0);
        return out;
    }
    let bn = textureLoad(noise_tex, vec2<i32>(p.x & 63, p.y & 63), 0).x;
    if (pow(clamp(frac / 0.65, 0.0, 1.0), 0.90) <= bn) {
        out.ooz = 0.0;
        out.colour = vec4<f32>(0.0);
        return out;
    }
    // Keep blurred fringe luminous (never muddy dark shadow) and sub_h >= 11 (always smooth FSAA regime).
    let rgb = min(vec3<f32>(1.0), sqrt(sum_lin / max(sum_cov, 1e-6)) * 1.06);
    let sub_h = u32(clamp(round(11.0 + 5.0 * clamp(frac * 1.3, 0.0, 1.0)), 11.0, 16.0));
    out.ooz = best_d;
    out.colour = vec4<f32>(rgb, f32(255u - (16u - sub_h)) / 255.0);
    return out;
}
"""
