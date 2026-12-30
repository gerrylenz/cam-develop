struct Uniforms {
    view_proj: mat4x4<f32>,
    model: mat4x4<f32>,
    eye_pos: vec4<f32>,
    light_dir: vec4<f32>,
    albedo: vec4<f32>,
    // x: metallic, y: roughness (shaded); edges use fs_unlit
    params: vec4<f32>,
    // M39 wide lines: colour of smooth (tangent) edges
    extra: vec4<f32>,
}

@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    // M44c: vertex colour × albedo (white = none)
    @location(2) color: vec4<f32>,
}

struct VsOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
}

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    let world = u.model * vec4<f32>(in.position, 1.0);
    out.world_pos = world.xyz;
    out.normal = normalize((u.model * vec4<f32>(in.normal, 0.0)).xyz);
    out.color = in.color;
    // M43: depth push along the view ray (same pixel). Positive = away from
    // the eye (rest behind the part), M50: negative = towards the eye
    // (feature highlight in front of the coincident part face).
    // extra = (view forward, push mm); params.z = ortho, params.w = near plane.
    var p = world.xyz;
    if (u.extra.w != 0.0) {
        if (u.params.z > 0.5) {
            p = p + u.extra.xyz * u.extra.w;
        } else {
            let r = p - u.eye_pos.xyz;
            let d = length(r);
            // Perspective depth resolution ≈ 6e-8 · d² / near: stay above it.
            let push = max(abs(u.extra.w), 4.0 * 6e-8 * d * d / max(u.params.w, 1e-6));
            p = p + r / max(d, 1e-6) * (sign(u.extra.w) * push);
        }
    }
    out.clip_position = u.view_proj * vec4<f32>(p, 1.0);
    return out;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let n = normalize(in.normal);
    let l = normalize(-u.light_dir.xyz);
    let v = normalize(u.eye_pos.xyz - in.world_pos);
    let ndotl = max(dot(n, l), 0.0);
    let h = normalize(l + v);

    let metallic = clamp(u.params.x, 0.0, 1.0);
    let roughness = clamp(u.params.y, 0.04, 1.0);

    // Metalness-Blinn: metals keep albedo in the highlight, dielectrics stay white.
    let ambient = mix(0.22, 0.10, metallic);
    let diffuse = mix(0.78, 0.22, metallic);
    let specular = mix(0.18, 0.90, metallic);
    let shininess = mix(160.0, 12.0, roughness);
    let albedo = u.albedo.rgb * in.color.rgb;
    let spec_color = mix(vec3<f32>(1.0), albedo, metallic);

    let spec = pow(max(dot(n, h), 0.0), shininess);
    let plain = albedo * (ambient + diffuse * ndotl) + spec_color * (specular * spec);

    // Metal: what it mirrors makes it look like metal. Marked, coloured and
    // non-metal bodies keep the plain light, their colours mean something.
    let metal = smoothstep(0.2, 0.35, metallic);
    let color = mix(plain, metal_light(n, v, albedo, roughness), metal);
    return vec4<f32>(color, u.albedo.a * in.color.a);
}

// ── Metal in a studio: soft light strips above the viewer's shoulder ──
// The studio goes with the view (x right, y up, z towards the eye), so the
// part gleams from every side.

fn to_view(d: vec3<f32>) -> vec3<f32> {
    let vp = u.view_proj;
    let right = normalize(vec3<f32>(vp[0].x, vp[1].x, vp[2].x));
    let up = normalize(vec3<f32>(vp[0].y, vp[1].y, vp[2].y));
    return vec3<f32>(dot(d, right), dot(d, up), dot(d, cross(right, up)));
}

// A strip of light about `at`, `half` wide to each side, its rim `soft`.
fn light_strip(x: f32, at: f32, half: f32, soft: f32) -> f32 {
    return smoothstep(at - half - soft, at - half + soft, x) * (1.0 - smoothstep(at + half - soft, at + half + soft, x));
}

// Light that comes from the direction `d` (view frame).
fn studio(d: vec3<f32>, roughness: f32) -> vec3<f32> {
    let soft = 0.10 + 0.35 * roughness;
    let k = dot(d, normalize(vec3<f32>(-0.30, 0.88, 0.36)));
    let room = mix(0.16, 0.62, smoothstep(-0.95, 0.9, k));
    let lamps = 0.95 * light_strip(k, 0.80, 0.10, soft)
        + 0.42 * light_strip(k, 0.18, 0.06, soft)
        + 0.22 * light_strip(k, -0.48, 0.08, soft);
    return room * vec3<f32>(0.96, 0.98, 1.03) + lamps * vec3<f32>(1.0, 0.995, 0.98);
}

fn metal_light(n: vec3<f32>, v: vec3<f32>, albedo: vec3<f32>, roughness: f32) -> vec3<f32> {
    let nv = max(dot(n, v), 0.0);
    let mirrored = studio(to_view(reflect(-v, n)), roughness);
    let around = studio(to_view(n), 1.0);
    let rim = 0.5 * pow(1.0 - nv, 5.0);
    return albedo * (0.26 * around + 0.56 * mirrored) + mirrored * (rim * 0.35);
}

@fragment
fn fs_unlit(in: VsOut) -> @location(0) vec4<f32> {
    return u.albedo;
}

// ── M39 — B-Rep edges as screen-space wide lines (one instance per segment) ──
// Uniform use: albedo = sharp edge colour, extra = smooth edge colour,
// params = (viewport w, h in logical px, ortho 0/1, perspective pull fraction),
// light_dir = (view forward, ortho pull distance [mm]).

struct LineIn {
    @location(0) a: vec3<f32>,
    @location(1) b: vec3<f32>,
    // x: width [logical px], y: 1 = sharp, 0 = smooth
    @location(2) style: vec2<f32>,
}

struct LineOut {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) color: vec4<f32>,
}

// Moves a point towards the eye along its view ray: same pixel, slightly in
// front of the surface it lies on (no z-fighting with the shaded mesh).
fn line_pull(p: vec3<f32>) -> vec3<f32> {
    if (u.params.z > 0.5) {
        return p - u.light_dir.xyz * u.light_dir.w;
    }
    return p + (u.eye_pos.xyz - p) * u.params.w;
}

// Screen-space quad corner `vi` (0..5) of the segment a→b (world), `width` in
// logical px; off-screen (clipped) when both ends lie behind the eye.
fn line_quad(wa: vec3<f32>, wb: vec3<f32>, vi: u32, width: f32) -> vec4<f32> {
    var ca = u.view_proj * vec4<f32>(line_pull(wa), 1.0);
    var cb = u.view_proj * vec4<f32>(line_pull(wb), 1.0);
    let eps = 1e-5;
    if (ca.w < eps && cb.w < eps) {
        return vec4<f32>(0.0, 0.0, 2.0, 1.0);
    }
    // Clip the segment at the eye plane so w stays positive.
    if (ca.w < eps) {
        ca = mix(ca, cb, (eps - ca.w) / (cb.w - ca.w));
    }
    if (cb.w < eps) {
        cb = mix(cb, ca, (eps - cb.w) / (ca.w - cb.w));
    }
    let half_vp = 0.5 * u.params.xy;
    let sa = ca.xy / ca.w * half_vp;
    let sb = cb.xy / cb.w * half_vp;
    var d = sb - sa;
    let len = length(d);
    if (len < 1e-6) {
        d = vec2<f32>(1.0, 0.0);
    } else {
        d = d / len;
    }
    let n = vec2<f32>(-d.y, d.x);
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(0.0, -1.0), vec2<f32>(0.0, 1.0), vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(1.0, -1.0),
    );
    let k = corners[vi % 6u];
    let hw = 0.5 * width;
    var c = ca;
    var ext = -1.0;
    if (k.x > 0.5) {
        c = cb;
        ext = 1.0;
    }
    // Half-width sideways plus a half-width cap so polyline joints close.
    let off = (n * k.y * hw + d * ext * hw) / half_vp;
    return vec4<f32>(c.xy + off * c.w, c.z, c.w);
}

@vertex
fn vs_line(@builtin(vertex_index) vi: u32, inst: LineIn) -> LineOut {
    var out: LineOut;
    out.color = mix(u.extra, u.albedo, inst.style.y);
    let wa = (u.model * vec4<f32>(inst.a, 1.0)).xyz;
    let wb = (u.model * vec4<f32>(inst.b, 1.0)).xyz;
    out.clip_position = line_quad(wa, wb, vi, inst.style.x);
    return out;
}

@fragment
fn fs_line(in: LineOut) -> @location(0) vec4<f32> {
    return in.color;
}

// ── M41 — toolpaths in the 3D pass (depth-tested wide lines) ──
// Uniform use: params / light_dir / eye_pos as for edges;
// extra = (cut length along the path [mm], 1 = hide the travelled part, 0, 0).

struct PathIn {
    @location(0) a: vec3<f32>,
    @location(1) b: vec3<f32>,
    @location(2) color: vec4<f32>,
    // x: width [logical px], y: path length at a [mm], z: segment length [mm]
    @location(3) style: vec4<f32>,
}

@vertex
fn vs_path(@builtin(vertex_index) vi: u32, inst: PathIn) -> LineOut {
    var out: LineOut;
    out.color = inst.color;
    var a = inst.a;
    if (u.extra.y > 0.5) {
        let s0 = inst.style.y;
        let l = inst.style.z;
        let cut = u.extra.x;
        if (s0 + l <= cut) {
            // Travelled: hidden.
            out.clip_position = vec4<f32>(0.0, 0.0, 2.0, 1.0);
            return out;
        }
        if (s0 < cut && l > 0.0) {
            // The tool is on this segment: draw only what is ahead of it.
            a = mix(inst.a, inst.b, (cut - s0) / l);
        }
    }
    out.clip_position = line_quad(a, inst.b, vi, inst.style.x);
    return out;
}
