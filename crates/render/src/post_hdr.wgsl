// Linear HDR Post-Processing Pipeline:
//   1. Clamped Auto-EV compute pass (ignoring pure black space pixels)
//   2. 5-mip Karis-averaged optical bloom (strictly > 1.15 HDR threshold; zero atmosphere)
//   3. Depth-occluded vacuum Sun corona & diffraction glare (9-tap reversed-Z depth test)
//   4. Troy Sobotka AgX filmic tonemap + triangular-PDF IGN dithering

struct AutoEvParams {
    // x = width, y = height, z = auto_ev_enabled (0/1), w = ev_trim_stops
    p0: vec4<f32>,
    // x = target_key_lin, y = adapt_alpha (1.0 = instant), z = min_gain, w = max_gain
    p1: vec4<f32>,
    // x = manual_exposure_mul, y/z/w unused
    p2: vec4<f32>,
};

@group(0) @binding(0) var hdr_in_cs: texture_2d<f32>;
@group(0) @binding(1) var<uniform> ev_u: AutoEvParams;
// ev_state.x = smoothed_gain, ev_state.y = last_avg_lum, ev_state.z = lit_fraction
@group(0) @binding(2) var<storage, read_write> ev_state: vec4<f32>;

@compute @workgroup_size(1, 1, 1)
fn cs_auto_ev() {
    let w = max(i32(ev_u.p0.x), 1);
    let h = max(i32(ev_u.p0.y), 1);
    let trim_mul = pow(2.0, clamp(ev_u.p0.w, -3.0, 3.0));
    let manual_mul = max(ev_u.p2.x, 0.05);

    if (ev_u.p0.z < 0.5) {
        ev_state = vec4<f32>(manual_mul * trim_mul, 0.28, 1.0, 0.0);
        return;
    }

    // 32 x 18 stratified sample grid across the viewport, skipping black space pixels (< 0.003).
    var log_sum: f32 = 0.0;
    var lit_cnt: f32 = 0.0;
    let nx: i32 = 32;
    let ny: i32 = 18;
    for (var gy: i32 = 0; gy < ny; gy = gy + 1) {
        let py = ((gy * 2 + 1) * h) / (ny * 2);
        for (var gx: i32 = 0; gx < nx; gx = gx + 1) {
            let px = ((gx * 2 + 1) * w) / (nx * 2);
            let rgb = textureLoad(hdr_in_cs, vec2<i32>(px, py), 0).rgb;
            let lum = dot(rgb, vec3<f32>(0.2126, 0.7152, 0.0722));
            if (lum > 0.015) {
                // Clamp extreme solar/throat outliers so they don't crush lunar terrain exposure,
                // and skip deep shadow floors (<0.015) so sunlit highlands don't over-expose.
                let l_clamped = clamp(lum, 0.015, 2.2);
                log_sum += log2(l_clamped);
                lit_cnt += 1.0;
            }
        }
    }

    let lit_frac = lit_cnt / f32(nx * ny);
    var target_gain = manual_mul;
    var avg_lum = ev_u.p1.x;
    if (lit_frac > 0.005) {
        avg_lum = exp2(log_sum / lit_cnt);
        let raw_gain = ev_u.p1.x / max(avg_lum, 0.008);
        // Smooth blend toward manual baseline when lit fraction is tiny (crescent/eclipse).
        let cov_w = smoothstep(0.005, 0.06, lit_frac);
        let blended = mix(manual_mul, raw_gain, cov_w);
        target_gain = clamp(blended, ev_u.p1.z, ev_u.p1.w);
    }
    let desired = target_gain * trim_mul;
    let prev = select(desired, ev_state.x, ev_state.x > 1e-4);
    let alpha = clamp(ev_u.p1.y, 0.02, 1.0);
    let smoothed = mix(prev, desired, alpha);
    ev_state = vec4<f32>(smoothed, avg_lum, lit_frac, 0.0);
}

// ============================================================================
// Fullscreen triangle vertex shader shared by bloom & composite passes
// ============================================================================
struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_fullscreen(@builtin(vertex_index) vid: u32) -> VsOut {
    var xy: vec2<f32>;
    if (vid == 0u) {
        xy = vec2<f32>(-1.0, -1.0);
    } else if (vid == 1u) {
        xy = vec2<f32>(3.0, -1.0);
    } else {
        xy = vec2<f32>(-1.0, 3.0);
    }
    var out: VsOut;
    out.pos = vec4<f32>(xy, 0.0, 1.0);
    out.uv = vec2<f32>(xy.x * 0.5 + 0.5, 0.5 - xy.y * 0.5);
    return out;
}

// ============================================================================
// Bloom Prefilter / Downsample / Upsample
// ============================================================================
struct BloomParams {
    // xy = 1.0 / src_size, z = threshold (1.15), w = knee (0.35)
    p0: vec4<f32>,
    // x = filter_radius, y = unused, z = unused, w = unused
    p1: vec4<f32>,
};

@group(0) @binding(0) var bloom_src: texture_2d<f32>;
@group(0) @binding(1) var bloom_samp: sampler;
@group(0) @binding(2) var<uniform> bloom_u: BloomParams;
@group(0) @binding(3) var<storage, read> bloom_ev: vec4<f32>;

fn karis_weight(c: vec3<f32>) -> f32 {
    let l = dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
    return 1.0 / (1.0 + l);
}

fn soft_threshold(c: vec3<f32>, threshold: f32, knee: f32) -> vec3<f32> {
    let br = max(c.r, max(c.g, c.b));
    let rq = clamp(br - threshold + knee, 0.0, 2.0 * knee);
    let rq2 = (rq * rq) / max(4.0 * knee, 1e-5);
    let contrib = max(rq2, br - threshold) / max(br, 1e-5);
    return c * max(contrib, 0.0);
}

@fragment
fn fs_bloom_prefilter(in: VsOut) -> @location(0) vec4<f32> {
    let tx = bloom_u.p0.xy;
    let ev_gain = max(bloom_ev.x, 0.05);
    // 4-tap Karis-averaged box prefilter to suppress fireflies on bright limbs.
    // HDR alpha encodes optical bloom eligibility (1.0 for sky/Sun/terrain/emissives,
    // ~0.08 for non-emissive metallic spacecraft PBR so sunlit struts/panels stay razor-sharp).
    let s0 = textureSampleLevel(bloom_src, bloom_samp, in.uv + vec2<f32>(-0.5, -0.5) * tx, 0.0);
    let s1 = textureSampleLevel(bloom_src, bloom_samp, in.uv + vec2<f32>( 0.5, -0.5) * tx, 0.0);
    let s2 = textureSampleLevel(bloom_src, bloom_samp, in.uv + vec2<f32>(-0.5,  0.5) * tx, 0.0);
    let s3 = textureSampleLevel(bloom_src, bloom_samp, in.uv + vec2<f32>( 0.5,  0.5) * tx, 0.0);
    let c0 = s0.rgb * ev_gain * clamp(s0.a, 0.0, 1.0);
    let c1 = s1.rgb * ev_gain * clamp(s1.a, 0.0, 1.0);
    let c2 = s2.rgb * ev_gain * clamp(s2.a, 0.0, 1.0);
    let c3 = s3.rgb * ev_gain * clamp(s3.a, 0.0, 1.0);
    let w0 = karis_weight(c0);
    let w1 = karis_weight(c1);
    let w2 = karis_weight(c2);
    let w3 = karis_weight(c3);
    let avg = (c0 * w0 + c1 * w1 + c2 * w2 + c3 * w3) / max(w0 + w1 + w2 + w3, 1e-5);
    let t = soft_threshold(avg, bloom_u.p0.z, bloom_u.p0.w);
    return vec4<f32>(min(t, vec3<f32>(20.0)), 1.0);
}

@fragment
fn fs_bloom_down(in: VsOut) -> @location(0) vec4<f32> {
    let tx = bloom_u.p0.xy;
    let uv = in.uv;
    // 13-tap Jiménez downsample filter.
    let a = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-2.0,  2.0) * tx, 0.0).rgb;
    let b = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 0.0,  2.0) * tx, 0.0).rgb;
    let c = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 2.0,  2.0) * tx, 0.0).rgb;
    let d = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-2.0,  0.0) * tx, 0.0).rgb;
    let e = textureSampleLevel(bloom_src, bloom_samp, uv, 0.0).rgb;
    let f = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 2.0,  0.0) * tx, 0.0).rgb;
    let g = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-2.0, -2.0) * tx, 0.0).rgb;
    let h = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 0.0, -2.0) * tx, 0.0).rgb;
    let i = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 2.0, -2.0) * tx, 0.0).rgb;
    let j = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-1.0,  1.0) * tx, 0.0).rgb;
    let k = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 1.0,  1.0) * tx, 0.0).rgb;
    let l = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-1.0, -1.0) * tx, 0.0).rgb;
    let m = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 1.0, -1.0) * tx, 0.0).rgb;
    var sum = e * 0.125;
    sum += (a + c + g + i) * 0.03125;
    sum += (b + d + f + h) * 0.0625;
    sum += (j + k + l + m) * 0.125;
    return vec4<f32>(max(sum, vec3<f32>(0.0)), 1.0);
}

@fragment
fn fs_bloom_up(in: VsOut) -> @location(0) vec4<f32> {
    let tx = bloom_u.p0.xy * bloom_u.p1.x;
    let uv = in.uv;
    // 9-tap tent upsample filter (additively blended onto the next finer bloom mip).
    var sum = textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-1.0,  1.0) * tx, 0.0).rgb * 1.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 0.0,  1.0) * tx, 0.0).rgb * 2.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 1.0,  1.0) * tx, 0.0).rgb * 1.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-1.0,  0.0) * tx, 0.0).rgb * 2.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv, 0.0).rgb * 4.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 1.0,  0.0) * tx, 0.0).rgb * 2.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>(-1.0, -1.0) * tx, 0.0).rgb * 1.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 0.0, -1.0) * tx, 0.0).rgb * 2.0;
    sum += textureSampleLevel(bloom_src, bloom_samp, uv + vec2<f32>( 1.0, -1.0) * tx, 0.0).rgb * 1.0;
    return vec4<f32>(sum / 16.0, 1.0);
}

// ============================================================================
// Final HDR Composite: Sun Occluded Glare + Bloom + AgX Tonemap + IGN Dither
// ============================================================================
struct CompositeParams {
    // xy = viewport size (px), z = bloom_strength, w = sun_on_screen (1.0 if in front of cam)
    p0: vec4<f32>,
    // xy = sun_screen_uv [0..1], z = sun_radius_px, w = sun_glare_strength
    p1: vec4<f32>,
    // x = dither_enabled (1.0), y = frame_index, z = agx_punch, w = unused
    p2: vec4<f32>,
};

@group(0) @binding(0) var comp_hdr: texture_2d<f32>;
@group(0) @binding(1) var comp_bloom: texture_2d<f32>;
@group(0) @binding(2) var comp_depth: texture_depth_2d;
@group(0) @binding(3) var comp_samp: sampler;
@group(0) @binding(4) var<uniform> comp_u: CompositeParams;
@group(0) @binding(5) var<storage, read> comp_ev: vec4<f32>;

// Troy Sobotka's AgX default contrast approximation (fitted 6th-order polynomial).
fn agx_default_contrast_approx(x: vec3<f32>) -> vec3<f32> {
    let x2 = x * x;
    let x4 = x2 * x2;
    return 15.5 * x4 * x2
        - 40.14 * x4 * x
        + 31.96 * x4
        - 6.868 * x2 * x
        + 0.4298 * x2
        + 0.1191 * x
        - 0.00232;
}

fn tonemap_agx(val_in: vec3<f32>) -> vec3<f32> {
    let val = max(val_in, vec3<f32>(0.0));
    // AgX inset matrix (column-major in WGSL).
    let agx_mat = mat3x3<f32>(
        vec3<f32>(0.842479062253094,  0.0423282422610123, 0.0423756549057051),
        vec3<f32>(0.0784335999999992, 0.878468636469772,  0.0784336),
        vec3<f32>(0.0792237451477643, 0.0791661274605434, 0.879142973793104),
    );
    let agx_mat_inv = mat3x3<f32>(
        vec3<f32>( 1.19687900512017,   -0.0528968517574562, -0.0529716355144438),
        vec3<f32>(-0.0980208811401368,  1.15190312990417,   -0.0980434501171241),
        vec3<f32>(-0.0990297440797205, -0.0989611768448433,  1.15107367264116),
    );
    let min_ev: f32 = -12.47393;
    let max_ev: f32 = 4.026069;

    var c = agx_mat * val;
    c = clamp(log2(max(c, vec3<f32>(1e-10))), vec3<f32>(min_ev), vec3<f32>(max_ev));
    c = (c - min_ev) / (max_ev - min_ev);
    c = agx_default_contrast_approx(c);
    c = agx_mat_inv * c;
    // Slight punch look: keep warm lunar chromaticity crisp while preserving smooth highlight roll-off.
    let luma = dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
    c = mix(vec3<f32>(luma), c, 1.06);
    // AgX polynomial outputs perceptual sRGB-like curve; convert back to linear for Rgba8UnormSrgb target.
    return pow(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
}

fn linear_to_srgb_exact(c: vec3<f32>) -> vec3<f32> {
    let lo = c * 12.92;
    let hi = 1.055 * pow(max(c, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.4)) - 0.055;
    return select(hi, lo, c <= vec3<f32>(0.0031308));
}

fn srgb_to_linear_exact(s: vec3<f32>) -> vec3<f32> {
    let lo = s / 12.92;
    let hi = pow(max((s + 0.055) / 1.055, vec3<f32>(0.0)), vec3<f32>(2.4));
    return select(hi, lo, s <= vec3<f32>(0.04045));
}

// Interleaved Gradient Noise (Jiménez 2014) -> triangular PDF in [-1, +1].
fn ign_tri(pix: vec2<f32>) -> f32 {
    let n1 = fract(52.9829189 * fract(dot(pix, vec2<f32>(0.06711056, 0.00583715))));
    let n2 = fract(52.9829189 * fract(dot(pix + vec2<f32>(5.588238, 17.1319), vec2<f32>(0.06711056, 0.00583715))));
    return n1 - n2;
}

// 9-tap reversed-Z depth test across the 0.53-deg solar disc. Returns fraction [0..1] unoccluded.
fn sample_sun_visibility(sun_uv: vec2<f32>, r_px: f32, vp: vec2<f32>) -> f32 {
    if (sun_uv.x < -0.15 || sun_uv.x > 1.15 || sun_uv.y < -0.15 || sun_uv.y > 1.15) {
        return 0.0;
    }
    let offsets = array<vec2<f32>, 9>(
        vec2<f32>( 0.0,   0.0),
        vec2<f32>( 0.65,  0.0),
        vec2<f32>(-0.65,  0.0),
        vec2<f32>( 0.0,   0.65),
        vec2<f32>( 0.0,  -0.65),
        vec2<f32>( 0.46,  0.46),
        vec2<f32>(-0.46,  0.46),
        vec2<f32>( 0.46, -0.46),
        vec2<f32>(-0.46, -0.46),
    );
    let max_coord = vec2<i32>(i32(vp.x) - 1, i32(vp.y) - 1);
    let sun_px = sun_uv * vp;
    var vis: f32 = 0.0;
    var valid: f32 = 0.0;
    for (var i: i32 = 0; i < 9; i = i + 1) {
        let p = sun_px + offsets[i] * max(r_px, 1.5);
        if (p.x >= 0.0 && p.x < vp.x && p.y >= 0.0 && p.y < vp.y) {
            let ic = clamp(vec2<i32>(i32(p.x), i32(p.y)), vec2<i32>(0), max_coord);
            let d = textureLoad(comp_depth, ic, 0);
            // Reversed-Z: sky/infinity == 0.0; any terrain or spacecraft writes d > 0.0.
            if (d <= 1e-6) {
                vis += 1.0;
            }
            valid += 1.0;
        }
    }
    if (valid < 0.5) {
        return 0.0;
    }
    return vis / valid;
}

@fragment
fn fs_hdr_composite(in: VsOut) -> @location(0) vec4<f32> {
    let vp = max(comp_u.p0.xy, vec2<f32>(1.0));
    let ev_gain = max(comp_ev.x, 0.05);
    let hdr = textureSampleLevel(comp_hdr, comp_samp, in.uv, 0.0).rgb * ev_gain;
    let bloom = textureSampleLevel(comp_bloom, comp_samp, in.uv, 0.0).rgb * comp_u.p0.z;

    var glare = vec3<f32>(0.0);
    if (comp_u.p0.w > 0.5 && comp_u.p1.w > 0.001) {
        let sun_uv = comp_u.p1.xy;
        let r_px = comp_u.p1.z;
        let vis = sample_sun_visibility(sun_uv, r_px, vp);
        if (vis > 0.001) {
            let d_px = (in.uv - sun_uv) * vp;
            let dist = length(d_px);
            let ang = atan2(d_px.y, d_px.x);
            // Crisp vacuum camera lens corona + thin, short, warm-cored 6-ray aperture diffraction starburst.
            let inner_corona = exp(-dist / max(r_px * 4.5, 16.0)) * 0.65;
            let outer_corona = exp(-dist / max(r_px * 11.0, 42.0)) * 0.075
                * (1.0 - smoothstep(max(r_px * 30.0, 130.0), max(r_px * 48.0, 210.0), dist));
            let spike_ang = pow(abs(cos(ang * 3.0 + 0.25)), 110.0);
            let spike_rad = exp(-dist / max(r_px * 8.5, 38.0))
                * (1.0 - smoothstep(max(r_px * 36.0, 165.0), max(r_px * 52.0, 240.0), dist));
            let ray6 = spike_ang * spike_rad * 0.42;
            let core_warm = vec3<f32>(1.00, 0.92, 0.78);
            let tail_tint = vec3<f32>(1.00, 0.96, 0.88);
            let tint = mix(core_warm, tail_tint, smoothstep(0.0, max(r_px * 18.0, 75.0), dist));
            glare = tint * (inner_corona + outer_corona + ray6) * vis * comp_u.p1.w;
        }
    }

    let linear_tm = tonemap_agx(hdr + bloom + glare);
    var out_lin = linear_tm;
    if (comp_u.p2.x > 0.5) {
        // Apply triangular-PDF ±0.5/255 IGN dithering in sRGB space so dark shadow ramps never band.
        let srgb = linear_to_srgb_exact(linear_tm);
        let d = ign_tri(in.pos.xy) * (0.65 / 255.0);
        // Keep pure vacuum black strictly 0 so black space never gets noisy speckles.
        let non_black = smoothstep(0.0015, 0.008, max(srgb.r, max(srgb.g, srgb.b)));
        out_lin = srgb_to_linear_exact(clamp(srgb + vec3<f32>(d * non_black), vec3<f32>(0.0), vec3<f32>(1.0)));
    }
    return vec4<f32>(out_lin, 1.0);
}
