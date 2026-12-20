// Yale BSC5 point stars. Camera-relative infinite-far billboards.
// Reversed-Z: frag_depth near 0 (infinity). Drawn before opaque bodies.

struct StarUniforms {
    view_proj: mat4x4<f32>,
    // x=width_px, y=height_px, z=flux_gain, w=unused
    params: vec4<f32>,
}

@group(0) @binding(0) var<uniform> u: StarUniforms;

struct VsIn {
    @location(0) corner: vec3<f32>,
    @location(1) _n: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) dir: vec3<f32>,
    @location(4) vmag: f32,
    @location(5) rgb: vec3<f32>,
}

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) color: vec3<f32>,
}

@vertex
fn vs_star(in: VsIn) -> VsOut {
    // Direction from camera (camera-relative origin) toward the star.
    let dir = normalize(in.dir);
    // Project the star centre to clip; w from a unit-homogenous point at infinity
    // via a far camera-relative point along dir.
    let far_m = 1.0e9;
    let centre_cam = dir * far_m;
    let clip_c = u.view_proj * vec4<f32>(centre_cam, 1.0);

    // Pixel half-extent from magnitude: brighter → slightly larger, still restrained.
    // mag -1.5 → ~2.6 px radius; mag 6 → ~1.1 px. Sparse points, no bloom.
    let size_px = clamp(2.4 - 0.16 * in.vmag, 1.05, 2.8);
    var out: VsOut;
    if (clip_c.w <= 1e-6) {
        out.clip = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.uv = vec2<f32>(0.0);
        out.color = vec3<f32>(0.0);
        return out;
    }
    let ndc_c = clip_c.xy / clip_c.w;
    let vp = max(u.params.xy, vec2<f32>(1.0));
    let dx = (size_px * in.corner.x) * (2.0 / vp.x);
    let dy = (size_px * in.corner.y) * (2.0 / vp.y);
    out.clip = vec4<f32>(
        (ndc_c.x + dx) * clip_c.w,
        (ndc_c.y + dy) * clip_c.w,
        clip_c.z,
        clip_c.w,
    );
    // Force far depth in case of numerical drift.
    out.clip.z = 0.0;

    // Pogson flux relative to V=0, then gain. Soft clamp so Sirius does not bloom.
    // Pogson flux; mild gamma so mid-magnitude stars stay readable on black
    // without turning Sirius into a washed disc.
    let flux = pow(10.0, -0.4 * in.vmag) * u.params.z;
    let bright = clamp(pow(max(flux, 0.0), 0.72), 0.0, 1.25);
    out.uv = in.uv;
    out.color = in.rgb * bright;
    return out;
}

struct FsOut {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
}

@fragment
fn fs_star(in: VsOut) -> FsOut {
    let r2 = dot(in.uv, in.uv);
    if (r2 > 1.0) {
        discard;
    }
    // Soft core, no bloom halo. Edge falls to ~0 by r=1.
    let core = exp(-2.6 * r2);
    let a = core * (1.0 - r2);
    var out: FsOut;
    out.color = vec4<f32>(in.color * a, a);
    out.depth = 0.0;
    return out;
}
