"""WGSL shaders of the lit GPU mesh raster: its lit pass and its 16x sub-dot resolve."""

LIT_WGSL = """
struct U {
    m0: vec4<f32>, m1: vec4<f32>, m2: vec4<f32>,
    cam: vec4<f32>,
    cam2: vec4<f32>,
    near: vec4<f32>,
    centre: vec4<f32>,
    key: vec4<f32>,
    fill: vec4<f32>,
    rig: vec4<f32>,
    sky: vec4<f32>,
    spot: vec4<f32>,
    spot_at: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: U;

struct VOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) @interpolate(linear) ooz: f32,
    @location(1) @interpolate(linear) n: vec3<f32>,
    @location(2) @interpolate(linear) uv: vec2<f32>,
    @location(3) @interpolate(flat) material: u32,
    @location(4) pc: vec3<f32>,
};

@vertex
fn vs(@location(0) p: vec3<f32>, @location(1) n: vec3<f32>, @location(2) uv: vec2<f32>,
      @location(3) material: u32, @builtin(instance_index) s: u32) -> VOut {
    let su = (s >> 2u) & 3u;
    let sv = s & 3u;
    let ro = vec2<f32>((f32(2u * (4u * su + sv)) - 15.0) / 32.0,
                       (f32(2u * (4u * sv + (3u - su))) - 15.0) / 32.0);
    let off = select(vec2<f32>(0.0, 0.0), ro, u.cam2.w > 0.5);
    let q = p - u.centre.xyz;
    let tx = dot(u.m0.xyz, q);
    let ty = dot(u.m1.xyz, q);
    let tz = dot(u.m2.xyz, q);
    let w = 1.0 / (u.cam2.x - tz);
    let under = 1.0 / (u.cam2.x - tz + select(0.0, u.near.z, (material & 67108864u) != 0u));
    let sx = u.cam.x + u.cam.z * w * tx;
    let sy = u.cam.y - u.cam.z * u.cam.w * w * ty;
    var o: VOut;
    o.pos = vec4<f32>((sx - off.x + 0.5) / u.cam2.y * 2.0 - 1.0,
                      1.0 - (sy - off.y + 0.5) / u.cam2.z * 2.0,
                      clamp((u.near.x - under) * u.near.y, 0.0, 1.0), 1.0);
    o.ooz = w;
    o.n = vec3<f32>(dot(u.m0.xyz, n), dot(u.m1.xyz, n), dot(u.m2.xyz, n));
    o.uv = uv;
    o.material = material;
    o.pc = vec3<f32>(tx, ty, tz);
    return o;
}

struct FOut {
    @location(0) ooz: f32,
    @location(1) colour: vec4<f32>,
};

@fragment
fn fs(i: VOut) -> FOut {
    var palette = array<vec3<f32>, 4>(vec3<f32>(0.58, 0.64, 0.72), vec3<f32>(0.96, 0.79, 0.69),
                                      vec3<f32>(0.80, 0.83, 0.88), vec3<f32>(0.35, 0.85, 1.0));
    var n = normalize(i.n);
    if (n.z < 0.0) { n = -n; }
    let key = max(dot(n, u.key.xyz), 0.0);
    let fill = 0.35 * max(dot(n, u.fill.xyz), 0.0);
    let rim = pow(1.0 - clamp(n.z, 0.0, 1.0), 3.0);
    let lobe = max(dot(n, normalize(u.key.xyz + vec3<f32>(0.0, 0.0, 1.0))), 0.0);
    var spec = pow(lobe, 40.0);
    var base = palette[min(i.material, 3u)];
    var shine = 0.55;
    if (i.material >= 16777216u) {
        let c = i.material & 16777215u;
        base = vec3<f32>(f32((c >> 16u) & 255u), f32((c >> 8u) & 255u), f32(c & 255u)) / 255.0;
        shine = 0.3;
    }
    if ((i.material & 1073741824u) != 0u) {
        base = base * (1.0 + min(i.uv.y, 0.0)) + max(i.uv.y, 0.0) * (vec3<f32>(0.804, 0.855, 0.894) - base);
    }
    if (i.material == 0u) {
        let g = abs(fract(i.uv * vec2<f32>(22.0, 30.0)) - 0.5);
        base = base * (1.0 - 0.5 * smoothstep(0.36, 0.46, max(g.x, g.y)));
    }
    if (i.material == 1u) { shine = 0.12; }
    var edge = 0.8;
    var screen = 1.0;
    if ((i.material & 33554432u) != 0u) { shine = 0.0; edge = 0.15; }
    if ((i.material & 134217728u) != 0u) {
        shine = u.fill.w;
        spec = pow(lobe, 160.0) + pow(lobe, 28.0) / 1.5;
        screen = select(128.0 / 255.0, 0.0, n.x > 0.0);
    }
    if ((i.material & 268435456u) != 0u) {
        screen = select(224.0 / 255.0, screen + 64.0 / 255.0, screen < 1.0);
        edge = 0.3;
    }
    var c = base * (0.10 + 0.85 * key + fill) + vec3<f32>(spec * shine)
            + vec3<f32>(0.55, 0.75, 1.0) * rim * edge;
    if (u.rig.w > 0.5) {
        let rel = i.pc - u.spot_at.xyz;
        let perp = rel - dot(rel, u.spot.xyz) * u.spot.xyz;
        let pool = exp(-dot(perp, perp) * u.spot.w) * max(dot(n, u.spot.xyz), 0.0);
        c = base * (u.rig.x + u.rig.y * (0.5 + 0.5 * dot(n, u.sky.xyz)) + u.rig.z * key + u.sky.w * pool)
            + vec3<f32>(spec * shine * u.spot_at.w);
    }
    if (i.material == 3u || (i.material & 536870912u) != 0u) { c = base * (0.75 + 0.25 * key); }
    var f: FOut;
    f.ooz = i.ooz;
    f.colour = vec4<f32>(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), screen);
    return f;
}
"""

RESOLVE_WGSL = """
@group(0) @binding(0) var depth_hi: texture_2d<f32>;
@group(0) @binding(1) var colour_hi: texture_2d<f32>;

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

@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> FOut {
    let dims = vec2<i32>(textureDimensions(depth_hi)) / 4;
    let p = vec2<i32>(i32(pos.x), i32(pos.y));
    var d_arr = array<f32, 16>(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                               0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    var a_arr = array<u32, 16>(255u, 255u, 255u, 255u, 255u, 255u, 255u, 255u,
                               255u, 255u, 255u, 255u, 255u, 255u, 255u, 255u);
    var sum_lin = vec3<f32>(0.0);
    var sum_w = 0.0;
    var any_hits = 0;
    var best_o = 0.0;
    var best_s = 0u;
    for (var s = 0u; s < 16u; s = s + 1u) {
        let su = s >> 2u;
        let sv = s & 3u;
        let ox = i32(sv) * dims.x;
        let oy = i32(su) * dims.y;
        let q = p + vec2<i32>(ox, oy);
        let d = textureLoad(depth_hi, q, 0).x;
        d_arr[s] = d;
        if (d > 0.0) {
            any_hits = any_hits + 1;
            let c = textureLoad(colour_hi, q, 0);
            let rx = (f32(2u * (4u * su + sv)) - 15.0) / 32.0;
            let ry = (f32(2u * (4u * sv + (3u - su))) - 15.0) / 32.0;
            let gw = exp(-2.0 * (rx * rx + ry * ry));
            sum_lin = sum_lin + (c.rgb * c.rgb) * gw;
            sum_w = sum_w + gw;
            a_arr[s] = u32(round(c.a * 255.0));
            if (d > best_o) {
                best_o = d;
                best_s = s;
            }
        }
    }
    var out: FOut;
    if (any_hits == 0) {
        out.ooz = 0.0;
        out.colour = vec4<f32>(0.0);
        return out;
    }
    var fg_hits = 0;
    var bg_o = 0.0;
    var bg_s = best_s;
    let cut = best_o * 0.96;
    for (var s = 0u; s < 16u; s = s + 1u) {
        let d = d_arr[s];
        if (d >= cut) {
            fg_hits = fg_hits + 1;
        } else if (d > bg_o) {
            bg_o = d;
            bg_s = s;
        }
    }
    var rep_s = best_s;
    if (fg_hits * 3 < any_hits && any_hits > fg_hits) {
        rep_s = bg_s;
    }
    let h_rep = a_arr[rep_s];
    let miss = u32(16 - any_hits);
    let out_h = select(h_rep + miss, 255u - miss, h_rep >= 240u);
    out.ooz = d_arr[rep_s];
    out.colour = vec4<f32>(sqrt(sum_lin / max(sum_w, 1e-12)), f32(out_h) / 255.0);
    return out;
}
"""
