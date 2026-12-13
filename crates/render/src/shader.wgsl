// Nova-C IM-3 look-dev shader (Phase 3 lighting / shading / plume pass).
// Camera-relative f32 positions; reversed-Z depth (clear 0, GreaterEqual).
// Linear HDR lighting, then restrained filmic tonemap into an sRGB target.
// lighting_mode:
//   0 = lunar-Lambert / Lommel-Seeliger underlay
//   1 = NAC / surround albedo relit with lunar photometric law (not prelit)
//   2 = spacecraft PBR (base color + metallic + roughness + OpenGL normal)
//   3 = vacuum methalox plume (barely visible short core)
//   4 = engine-bell glow (emission; must be tested before mode 3)
// When surround_half_extent_m > 0, detail_albedo_tex is a site-local surround
// sampled in world east/north over WAC.

struct FrameUniforms {
    view_proj: mat4x4<f32>,
    sun_dir_world: vec3<f32>,
    _pad0: f32,
    camera_pos_world_f32: vec3<f32>,
    _pad1: f32,
    ambient: f32,
    exposure: f32,
    shadow_enabled: f32,
    shadow_bias: f32,
    light_view_proj: mat4x4<f32>,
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
    plume_throttle: f32,
    plume_length_m: f32,
    plume_exit_radius_m: f32,
    plume_tan_theta: f32,
    plume_origin_cam: vec3<f32>,
    plume_volumetric: f32,
    plume_axis_cam: vec3<f32>,
    _plume_pad: f32,
};

@group(0) @binding(0) var<uniform> frame: FrameUniforms;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_samp: sampler_comparison;

@group(1) @binding(0) var albedo_tex: texture_2d<f32>;
@group(1) @binding(1) var albedo_samp: sampler;
@group(1) @binding(2) var<uniform> material: MaterialUniforms;
@group(1) @binding(3) var detail_albedo_tex: texture_2d<f32>;
@group(1) @binding(4) var metallic_tex: texture_2d<f32>;
@group(1) @binding(5) var roughness_tex: texture_2d<f32>;
@group(1) @binding(6) var normal_tex: texture_2d<f32>;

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
const PI: f32 = 3.141592653589793;
// Look-dev sun scale: cancels Lambert/PI so sunlit albedo reads near the stills.
const SUN_IRRADIANCE: f32 = 3.8;

@vertex
fn vs_main(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = frame.view_proj * vec4<f32>(in.position, 1.0);
    out.normal = in.normal;
    out.uv = in.uv;
    out.cam_rel = in.position;
    return out;
}

// Depth-only pass for the sun shadow map (same vertex layout).
@vertex
fn vs_shadow(in: VsIn) -> @builtin(position) vec4<f32> {
    return frame.light_view_proj * vec4<f32>(in.position, 1.0);
}

@fragment
fn fs_shadow() {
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

fn apply_surround(wac_rgb: vec3<f32>, cam_rel: vec3<f32>) -> vec3<f32> {
    let half_ext = material.surround_half_extent_m;
    if (half_ext < 1.0) {
        return wac_rgb;
    }
    let world = cam_rel + frame.camera_pos_world_f32;
    let en = world_to_east_north(world);
    let ax = abs(en.x) / half_ext;
    let ay = abs(en.y) / half_ext;
    if (ax >= 1.0 || ay >= 1.0) {
        return wac_rgb;
    }
    let su = en.x / half_ext * 0.5 + 0.5;
    let sv = 0.5 - en.y / half_ext * 0.5;
    let sur = textureSample(detail_albedo_tex, albedo_samp, vec2<f32>(su, sv)).rgb;
    let rim = saturate(min(1.0 - ax, 1.0 - ay) / 0.04);
    return mix(wac_rgb, sur, rim);
}

// Restrained ACES-style filmic tonemap (Narkowicz). Keeps sky black and
// shadow sides dark while allowing metal / bell highlights to go bright.
fn tonemap_filmic(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return saturate((x * (a * x + b)) / (x * (c * x + d) + e));
}

fn sample_shadow(cam_rel: vec3<f32>, ndotl: f32) -> f32 {
    // Shadow factor only; N·L already zeros the unlit hemisphere.
    if (frame.shadow_enabled < 0.5) {
        return 1.0;
    }
    if (ndotl <= 0.0) {
        return 0.0;
    }
    let light_clip = frame.light_view_proj * vec4<f32>(cam_rel, 1.0);
    let ndc = light_clip.xyz / max(light_clip.w, 1e-6);
    // Standard (non-reversed) ortho light clip: z 0 = near, 1 = far.
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, -ndc.y * 0.5 + 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || ndc.z < 0.0 || ndc.z > 1.0) {
        return 1.0;
    }
    let recv = saturate(ndc.z) + frame.shadow_bias;
    var sum = 0.0;
    let texel = 1.0 / 2048.0;
    for (var yi = -1; yi <= 1; yi++) {
        for (var xi = -1; xi <= 1; xi++) {
            let o = vec2<f32>(f32(xi), f32(yi)) * texel;
            sum += textureSampleCompare(shadow_map, shadow_samp, uv + o, recv);
        }
    }
    let raw = sum / 9.0;
    // Feather the ortho square so the map does not stamp a black rectangle on the NAC.
    let edge = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
    let fade = smoothstep(0.0, 0.08, edge);
    return mix(1.0, raw, fade);
}

fn distribution_ggx(n: vec3<f32>, h: vec3<f32>, roughness: f32) -> f32 {
    let a = roughness * roughness;
    let a2 = a * a;
    let nh = max(dot(n, h), 0.0);
    let nh2 = nh * nh;
    let denom = nh2 * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denom * denom, 1e-6);
}

fn geometry_schlick_ggx(nv: f32, roughness: f32) -> f32 {
    let r = roughness + 1.0;
    let k = (r * r) / 8.0;
    return nv / max(nv * (1.0 - k) + k, 1e-6);
}

fn geometry_smith(n: vec3<f32>, v: vec3<f32>, l: vec3<f32>, roughness: f32) -> f32 {
    let nv = max(dot(n, v), 0.0);
    let nl = max(dot(n, l), 0.0);
    return geometry_schlick_ggx(nv, roughness) * geometry_schlick_ggx(nl, roughness);
}

fn fresnel_schlick(cos_theta: f32, f0: vec3<f32>) -> vec3<f32> {
    return f0 + (vec3<f32>(1.0) - f0) * pow(saturate(1.0 - cos_theta), 5.0);
}

// Perturb geometric normal with an OpenGL-tangent normal map via screen-space TBN.
fn apply_normal_map(geom_n: vec3<f32>, cam_rel: vec3<f32>, uv: vec2<f32>) -> vec3<f32> {
    let n_sample = textureSample(normal_tex, albedo_samp, uv).xyz * 2.0 - 1.0;
    // Flat 1x1 default is (0.5,0.5,1) → (0,0,1); skip TBN work.
    if (length(n_sample - vec3<f32>(0.0, 0.0, 1.0)) < 0.02) {
        return geom_n;
    }
    let dp1 = dpdx(cam_rel);
    let dp2 = dpdy(cam_rel);
    let duv1 = dpdx(uv);
    let duv2 = dpdy(uv);
    let n = normalize(geom_n);
    var t = normalize(dp1 * duv2.y - dp2 * duv1.y);
    t = normalize(t - n * dot(n, t));
    let b = cross(n, t);
    let tbn = mat3x3<f32>(t, b, n);
    return normalize(tbn * n_sample);
}

fn lit_lunar(albedo: vec3<f32>, n: vec3<f32>, sun: vec3<f32>, view_dir: vec3<f32>, cam_rel: vec3<f32>) -> vec3<f32> {
    let ndotl = max(dot(n, sun), 0.0);
    let ndotv = max(dot(n, view_dir), 0.001);
    let ls = ndotl / max(ndotl + ndotv, 0.001);
    let shadow = sample_shadow(cam_rel, ndotl);
    // Soften self-shadow so acne does not crush crater floors to pure black.
    let sh = mix(0.12, 1.0, shadow);
    let lit = albedo * (frame.ambient + (1.0 - frame.ambient) * ls * sh) * SUN_IRRADIANCE / PI;
    return lit;
}

fn lit_pbr(albedo: vec3<f32>, n: vec3<f32>, sun: vec3<f32>, view_dir: vec3<f32>, cam_rel: vec3<f32>, uv: vec2<f32>) -> vec3<f32> {
    let metallic = textureSample(metallic_tex, albedo_samp, uv).r;
    let roughness = clamp(textureSample(roughness_tex, albedo_samp, uv).r, 0.04, 1.0);
    let n_mapped = apply_normal_map(n, cam_rel, uv);
    let l = sun;
    let v = view_dir;
    let h = normalize(v + l);
    let ndotl = max(dot(n_mapped, l), 0.0);
    let shadow = sample_shadow(cam_rel, ndotl);
    let f0 = mix(vec3<f32>(0.04), albedo, metallic);
    let d = distribution_ggx(n_mapped, h, roughness);
    let g = geometry_smith(n_mapped, v, l, roughness);
    let f = fresnel_schlick(max(dot(h, v), 0.0), f0);
    let specular = (d * g * f) / max(4.0 * max(dot(n_mapped, v), 0.0) * ndotl + 1e-4, 1e-4);
    let kd = (vec3<f32>(1.0) - f) * (1.0 - metallic);
    let diffuse = kd * albedo / PI;
    let sh = mix(0.18, 1.0, shadow);
    let direct = (diffuse + specular) * ndotl * sh * SUN_IRRADIANCE;
    // No cubemap yet: dim env fill so foil/metal is not a black hole away from the
    // specular spike. Shadow side stays dark; lit side can still read as metal.
    let env = vec3<f32>(0.045) * SUN_IRRADIANCE;
    let ambient_diff = albedo * frame.ambient * (1.0 - metallic);
    let ambient_spec = f0 * env * (1.0 - roughness) * 0.65;
    return ambient_diff + ambient_spec + direct;
}

// Raymarched volumetric plume inside the bounding cone (Medium/High).
// Short dense core near the nozzle only. No Mach diamonds.
fn raymarch_plume(frag_cam: vec3<f32>) -> f32 {
    let ro = vec3<f32>(0.0, 0.0, 0.0);
    let rd = normalize(frag_cam);
    let o = material.plume_origin_cam;
    let ax = normalize(material.plume_axis_cam);
    let len = material.plume_length_m;
    let r0 = material.plume_exit_radius_m;
    let k = material.plume_tan_theta;
    let steps = 24;
    let t_max = length(frag_cam) + len + r0 + 1.0;
    let dt = t_max / f32(steps);
    var sum = 0.0;
    for (var i = 0; i < steps; i++) {
        let t = (f32(i) + 0.5) * dt;
        let p = ro + rd * t;
        let rel = p - o;
        let x = dot(rel, ax);
        if (x >= 0.0 && x <= len) {
            let radial = length(rel - ax * x);
            let rb = r0 + x * k;
            if (radial < rb) {
                let u = x / len;
                let rr = radial / max(rb, 1e-4);
                // Visibility lives in a short near-nozzle core, not the full cone.
                let axial = exp(-u * 8.0) * pow(1.0 - u, 2.0);
                let radial_fall = exp(-5.0 * rr * rr);
                let core = exp(-x / max(r0 * 1.5, 0.05)) * exp(-8.0 * rr * rr);
                sum += (0.004 * axial * radial_fall + 0.010 * core) * dt;
            }
        }
    }
    return sum;
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let geom_n = normalize(in.normal);
    let tex = textureSample(albedo_tex, albedo_samp, in.uv);
    var albedo = tex.rgb;
    let dist_m = length(in.cam_rel);
    let mode = material.lighting_mode;

    if (material.surround_half_extent_m > 0.5) {
        albedo = apply_surround(albedo, in.cam_rel);
    }
    if (mode > 0.5 && mode < 1.5) {
        albedo = apply_detail(albedo, in.uv, dist_m);
    }

    let sun = normalize(frame.sun_dir_world);
    let view_dir = normalize(-in.cam_rel);

    // Mode 4 (engine glow) MUST be tested before mode 3 (plume). The old
    // branch order treated every mode > 2.5 as plume, so glow never ran.
    if (mode > 3.5) {
        let throttle = clamp(material.plume_throttle, 0.0, 1.0);
        let d = length(in.uv * 2.0 - 1.0);
        var g: f32;
        var rgb: vec3<f32>;
        if (in.normal.x < 1.5) {
            // Hot bell core: bright near-white emission inside the nozzle.
            g = pow(saturate(1.0 - d), 1.8) * 2.4 + exp(-d * d * 8.0) * 1.1;
            rgb = vec3<f32>(1.0, 0.98, 0.94);
        } else {
            // Soft halo kept small so it reads as heat, not exhaust.
            g = pow(saturate(1.0 - d), 4.0) * 0.22;
            rgb = vec3<f32>(0.90, 0.94, 1.0);
        }
        g *= throttle;
        // Additive premultiplied; skip tonemap so the bell can bloom bright.
        return vec4<f32>(rgb * g, g);
    } else if (mode > 2.5) {
        // Methalox vacuum plume: technically not very visible.
        // Prandtl-Meyer sets the bound; opacity is a short faint core only.
        let throttle = clamp(material.plume_throttle, 0.0, 1.0);
        let along = saturate(in.uv.y);
        let plume_rgb = vec3<f32>(0.70, 0.78, 0.95);
        var a: f32;
        if (material.plume_volumetric > 0.5) {
            a = raymarch_plume(in.cam_rel) * throttle;
        } else {
            let frac = clamp(in.normal.x, 0.0, 1.0);
            // Only the innermost shells near the nozzle contribute.
            let axial = exp(-along * 10.0) * pow(1.0 - along, 2.5);
            let shell = mix(0.010, 0.0015, frac);
            let gn = normalize(cross(dpdx(in.cam_rel), dpdy(in.cam_rel)));
            let facing = abs(dot(gn, normalize(-in.cam_rel)));
            let soft = smoothstep(0.0, 0.40, facing);
            let core = (1.0 - frac) * (1.0 - frac) * exp(-along * 14.0) * 0.045;
            a = (shell * axial * soft + core) * throttle;
        }
        // Final visibility clamp: methalox barely shows.
        a *= 0.035;
        return vec4<f32>(plume_rgb * a, a);
    } else if (mode > 0.5 && mode < 1.5) {
        // NAC / surround: relight from DEM normals with lunar photometric law.
        let lit = lit_lunar(albedo, geom_n, sun, view_dir, in.cam_rel);
        let color = tonemap_filmic(lit * frame.exposure);
        return vec4<f32>(color, tex.a);
    } else if (mode < 0.5) {
        let lit = lit_lunar(albedo, geom_n, sun, view_dir, in.cam_rel);
        let color = tonemap_filmic(lit * frame.exposure);
        return vec4<f32>(color, tex.a);
    } else {
        // Spacecraft PBR (mode 2).
        let lit = lit_pbr(albedo, geom_n, sun, view_dir, in.cam_rel, in.uv);
        let color = tonemap_filmic(lit * frame.exposure);
        return vec4<f32>(color, tex.a);
    }
}

@fragment
fn fs_nac_stencil(in: VsOut) -> @location(0) vec4<f32> {
    let tex = textureSample(albedo_tex, albedo_samp, in.uv);
    if (tex.a < 0.98) {
        discard;
    }
    return vec4<f32>(0.0, 0.0, 0.0, 0.0);
}
