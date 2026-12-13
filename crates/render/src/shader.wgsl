// Nova-C IM-3 look-dev shader (Phase 3).
// Camera-relative f32 positions; reversed-Z depth (clear 0, GreaterEqual).
// Alpha from albedo.a feathers the NAC patch over the LDEM underlay.
// lighting_mode: 0 = lunar-Lambert underlay, 1 = prelit NAC orthophoto, 2 = lander Lambert,
// 3 = vacuum plume (emissive, UV.v fades alpha toward the tip).
// When surround_half_extent_m > 0, detail_albedo_tex is a site-local surround
// sampled in world east/north over WAC. Outside the square: live WAC (no clamp stretch).

struct FrameUniforms {
    view_proj: mat4x4<f32>,
    sun_dir_world: vec3<f32>,
    _pad0: f32,
    camera_pos_world_f32: vec3<f32>,
    _pad1: f32,
    ambient: f32,
    exposure: f32,
    _pad2: f32,
    _pad3: f32,
};

struct MaterialUniforms {
    lighting_mode: f32,
    detail_strength: f32,
    detail_tiling: f32,
    detail_fade_start_m: f32,
    detail_fade_end_m: f32,
    surround_half_extent_m: f32,
    site_lat_deg: f32,
    site_lon_east_deg: f32,
};

@group(0) @binding(0) var<uniform> frame: FrameUniforms;
@group(1) @binding(0) var albedo_tex: texture_2d<f32>;
@group(1) @binding(1) var albedo_samp: sampler;
@group(1) @binding(2) var<uniform> material: MaterialUniforms;
@group(1) @binding(3) var detail_albedo_tex: texture_2d<f32>;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
};

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) cam_rel: vec3<f32>,
};

const MOON_RADIUS_M: f32 = 1737400.0;

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.normal = in.normal;
    out.uv = in.uv;
    out.cam_rel = in.position;
    return out;
}

fn world_to_east_north(world: vec3<f32>) -> vec2<f32> {
    let r = max(length(world), 1.0);
    let lat = degrees(asin(clamp(world.y / r, -1.0, 1.0)));
    let lon = degrees(atan2(world.z, world.x));
    var dlon = lon - material.site_lon_east_deg;
    if (dlon > 180.0) {
        dlon -= 360.0;
    } else if (dlon < -180.0) {
        dlon += 360.0;
    }
    let cos_lat0 = max(cos(radians(material.site_lat_deg)), 1e-6);
    let north_m = radians(lat - material.site_lat_deg) * MOON_RADIUS_M;
    let east_m = radians(dlon) * MOON_RADIUS_M * cos_lat0;
    return vec2<f32>(east_m, north_m);
}

fn apply_detail(base_rgb: vec3<f32>, uv: vec2<f32>, dist_m: f32) -> vec3<f32> {
    let strength = material.detail_strength;
    if (strength < 0.001 || material.detail_tiling < 0.001) {
        return base_rgb;
    }
    let fade_span = max(material.detail_fade_end_m - material.detail_fade_start_m, 1.0);
    let fade = 1.0 - saturate((dist_m - material.detail_fade_start_m) / fade_span);
    if (fade <= 0.0) {
        return base_rgb;
    }
    let detail = textureSample(detail_albedo_tex, albedo_samp, uv * material.detail_tiling).rgb;
    return mix(base_rgb, base_rgb * (detail * 2.0), strength * fade);
}

// Site-local surround already contains mosaic + continuous blurred-WAC fill in RGB.
// Soft-reject outside the square so ClampToEdge never stretches a border column.
fn apply_surround(wac_rgb: vec3<f32>, cam_rel: vec3<f32>) -> vec3<f32> {
    let half_ext = material.surround_half_extent_m;
    if (half_ext < 1.0) {
        return wac_rgb;
    }
    let world = cam_rel + frame.camera_pos_world_f32;
    let en = world_to_east_north(world);
    let ax = abs(en.x) / half_ext;
    let ay = abs(en.y) / half_ext;
    // Outside square → pure WAC (coarse globe UVs). Inside → surround RGB.
    if (ax >= 1.0 || ay >= 1.0) {
        return wac_rgb;
    }
    let su = en.x / half_ext * 0.5 + 0.5;
    let sv = 0.5 - en.y / half_ext * 0.5;
    let sur = textureSample(detail_albedo_tex, albedo_samp, vec2<f32>(su, sv)).rgb;
    // Soft rim so the square edge is not a hard stamp (~4% of half-extent).
    let rim = saturate(min(1.0 - ax, 1.0 - ay) / 0.04);
    return mix(wac_rgb, sur, rim);
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let n = normalize(in.normal);
    let tex = textureSample(albedo_tex, albedo_samp, in.uv);
    var albedo = tex.rgb;
    let dist_m = length(in.cam_rel);
    let mode = material.lighting_mode;

    // Surround works with prelit NAC-ortho underlay as well as Lambert.
    if (material.surround_half_extent_m > 0.5) {
        albedo = apply_surround(albedo, in.cam_rel);
    }
    if (mode > 0.5 && mode < 1.5) {
        albedo = apply_detail(albedo, in.uv, dist_m);
    }

    let sun = normalize(frame.sun_dir_world);
    let ndotl = max(dot(n, sun), 0.0);

    var color: vec3<f32>;
    var alpha: f32 = tex.a;
    if (mode > 2.5) {
        // Vacuum plume: warm emissive core, alpha fades along UV.v (nozzle→tip).
        let core = vec3<f32>(1.0, 0.82, 0.55);
        let edge = vec3<f32>(0.55, 0.35, 0.18);
        let along = saturate(in.uv.y);
        color = mix(core, edge, along) * (1.35 * frame.exposure);
        alpha = (1.0 - along) * (1.0 - along) * 0.55;
    } else if (mode > 0.5 && mode < 1.5) {
        color = albedo * frame.exposure;
    } else if (mode < 0.5) {
        let view_dir = normalize(-in.cam_rel);
        let ndotv = max(dot(n, view_dir), 0.001);
        let ls = ndotl / max(ndotl + ndotv, 0.001);
        let lit = albedo * (frame.ambient + (1.0 - frame.ambient) * ls);
        color = lit * frame.exposure;
    } else {
        let lit = albedo * (frame.ambient + ndotl);
        color = lit * frame.exposure;
    }
    return vec4<f32>(color, alpha);
}

@fragment
fn fs_nac_stencil(in: VsOut) -> @location(0) vec4<f32> {
    let tex = textureSample(albedo_tex, albedo_samp, in.uv);
    if (tex.a < 0.98) {
        discard;
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
