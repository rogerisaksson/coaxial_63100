"""The card's program that moves the air a step on a lattice of cells (`tools.render.ducted`)."""

#: The ways a cell's air goes in a step, the still one first, and each one's weight: the lattice called D3Q19.
WAYS = ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 1, 0), (-1, -1, 0), (1, -1, 0), (-1, 1, 0),
        (1, 0, 1), (-1, 0, -1), (1, 0, -1), (-1, 0, 1), (0, 1, 1), (0, -1, -1), (0, 1, -1), (0, -1, 1))
WEIGHTS = (1 / 3,) + (1 / 18,) * 6 + (1 / 36,) * 12
#: A cell's kinds: air, solid, the wind as it comes in, an open end, air between fins.
AIR, SOLID, WIND, OPEN, FINS = range(5)

#: A step of one cell. The air that comes from a solid neighbour is the cell's own, sent back; the wind's cells keep to the wind; an open end takes the
#: air of the cell inside it at the pressure outside; the rest let what they hold tend to its rest state, as slowly as the air is thin and faster where
#: its eddies shear it (Smagorinsky's); between fins what goes along them is held back by `fin`, and nothing goes across.
STEP = """
struct P { n: vec4<u32>, u: vec4<f32>, fin: vec4<f32>, avg: vec4<u32> };
@group(0) @binding(0) var<storage, read> fi: array<f32>;
@group(0) @binding(1) var<storage, read_write> fo: array<f32>;
@group(0) @binding(2) var<storage, read> kind: array<u32>;
@group(0) @binding(3) var<uniform> p: P;
@group(0) @binding(4) var<storage, read_write> sum: array<vec4<f32>>;
const C = array<vec3<i32>, 19>(%s);
const W = array<f32, 19>(%s);
const BACK = array<u32, 19>(%s);
fn rest(q: i32, r: f32, u: vec3<f32>) -> f32 {
  let c = 3.0 * dot(vec3<f32>(C[q]), u);
  return W[q] * r * (1.0 + c + 0.5 * c * c - 1.5 * dot(u, u));
}
@compute @workgroup_size(8, 8, 4) fn main(@builtin(global_invocation_id) g: vec3<u32>) {
  if (any(g >= p.n.xyz)) { return; }
  let N = p.n.w; let i = g.x + p.n.x * (g.y + p.n.y * g.z); let k = kind[i];
  if (k == 1u) { return; }
  if (k == 2u) { for (var q = 0; q < 19; q++) { fo[u32(q) * N + i] = rest(q, 1.0, p.u.xyz); } return; }
  if (k == 3u) {
    var j = i + p.n.x; if (g.z == 0u) { j = i + p.n.x * p.n.y; }
    var v = vec3<f32>(0.0);
    if (kind[j] != 1u) { for (var q = 0; q < 19; q++) { v += fi[u32(q) * N + j] * vec3<f32>(C[q]); } }
    for (var q = 0; q < 19; q++) { fo[u32(q) * N + i] = rest(q, 1.0, v); }
    return;
  }
  var f: array<f32, 19>; var r = 0.0; var u = vec3<f32>(0.0);
  for (var q = 0; q < 19; q++) {
    let h = vec3<i32>(g) - C[q]; let j = u32(h.x) + p.n.x * (u32(h.y) + p.n.y * u32(h.z));
    var v = fi[u32(q) * N + j]; if (kind[j] == 1u) { v = fi[BACK[q] * N + i]; }
    f[q] = v; r += v; u += v * vec3<f32>(C[q]);
  }
  u /= r;
  var s = array<f32, 6>(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  for (var q = 0; q < 19; q++) {
    let d = f[q] - rest(q, r, u); let c = vec3<f32>(C[q]);
    s[0] += d * c.x * c.x; s[1] += d * c.y * c.y; s[2] += d * c.z * c.z; s[3] += d * c.x * c.y; s[4] += d * c.y * c.z; s[5] += d * c.x * c.z;
  }
  let shear = sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2] + 2.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
  let t0 = p.u.w; let t = 0.5 * (t0 + sqrt(t0 * t0 + 18.0 * 1.4142 * p.fin.w * shear / r));
  var w = u; if (k == 4u) { w = u / (vec3<f32>(1.0) + p.fin.xyz); }
  for (var q = 0; q < 19; q++) { fo[u32(q) * N + i] = f[q] - (f[q] - rest(q, r, u)) / t + rest(q, r, w) - rest(q, r, u); }
  if (p.avg.x == 1u) { sum[i] += vec4<f32>(0.5 * (u + w), 1.0); }
}
""" % (', '.join('vec3<i32>(%d, %d, %d)' % way for way in WAYS), ', '.join('%.9f' % weight for weight in WEIGHTS),
       ', '.join('%du' % WAYS.index((-x, -y, -z)) for x, y, z in WAYS))
