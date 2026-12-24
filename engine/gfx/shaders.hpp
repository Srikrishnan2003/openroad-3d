#pragma once

#ifdef __ANDROID__
#define ORR_GLSL_VERT_HDR "#version 300 es\nprecision highp float;\nprecision highp int;\n"
#define ORR_GLSL_FRAG_HDR "#version 300 es\nprecision highp float;\nprecision highp int;\n"
#else
#define ORR_GLSL_VERT_HDR "#version 330 core\n"
#define ORR_GLSL_FRAG_HDR "#version 330 core\n"
#endif

namespace orr::shaders {

// Full-screen atmospheric sky dome (zero skybox textures!)
inline constexpr const char* kSkyVert = ORR_GLSL_VERT_HDR R"GLSL(
out vec2 vNdc;
void main() {
    vec2 pos[3] = vec2[](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    vNdc = pos[gl_VertexID];
    gl_Position = vec4(vNdc, 0.9999, 1.0);
}
)GLSL";

inline constexpr const char* kSkyFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec2 vNdc;
out vec4 FragColor;

uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform vec3 uCamFwd;
uniform float uTanHalfFov;
uniform float uAspect;
uniform vec3 uSunDir;
uniform vec3 uSkyZenith;
uniform vec3 uSkyHorizon;
uniform float uNightFactor;

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

void main() {
    vec3 dir = normalize(uCamFwd + uCamRight * (vNdc.x * uAspect * uTanHalfFov) + uCamUp * (vNdc.y * uTanHalfFov));
    float elev = clamp(dir.y, 0.0, 1.0);

    vec3 col = mix(uSkyHorizon, uSkyZenith, pow(max(elev, 0.0001), 0.55));

    // Warm horizon glow around sunrise/sunset
    float sunDot = max(dot(dir, normalize(uSunDir)), 0.0);
    float sunsetBand = exp(-abs(uSunDir.y) * 5.0) * (1.0 - smoothstep(0.0, 0.45, elev));
    col += vec3(0.95, 0.42, 0.14) * sunsetBand * (sunDot * sunDot) * 0.65;

    // Crisp sun disk + halo when above horizon
    float sunMask = smoothstep(-0.08, 0.05, uSunDir.y);
    float halo = pow(max(sunDot, 0.0001), 24.0) * 0.55 + pow(max(sunDot, 0.0001), 256.0) * 1.4;
    float disk = smoothstep(0.9991, 0.9996, sunDot) * 2.2;
    col += vec3(1.0, 0.92, 0.72) * (halo + disk) * sunMask;

    // Moon opposite the sun
    vec3 moonDir = -normalize(uSunDir);
    float moonDot = max(dot(dir, moonDir), 0.0);
    float moonDisk = smoothstep(0.9992, 0.9996, moonDot) * smoothstep(-0.05, 0.1, moonDir.y);
    col += vec3(0.82, 0.88, 1.0) * (moonDisk * 1.3 + pow(max(moonDot, 0.0001), 48.0) * 0.15 * uNightFactor);

    // Subtle procedural night stars (zero texture!)
    if (uNightFactor > 0.05 && dir.y > 0.02) {
        vec2 suv = floor((dir.xz / (dir.y + 0.25)) * 190.0);
        float s = hash21(suv);
        if (s > 0.9968) {
            float twinkle = (s - 0.9968) / 0.0032;
            col += vec3(0.88, 0.93, 1.0) * twinkle * uNightFactor * smoothstep(0.02, 0.28, dir.y) * 1.1;
        }
    }

    // Soft atmospheric clouds using simple trigonometric domain-warp noise
    if (dir.y > 0.03) {
        vec2 cp = dir.xz / (dir.y + 0.18) * 1.6;
        float c = sin(cp.x * 1.7 + sin(cp.y * 1.3)) * cos(cp.y * 1.5 - cos(cp.x * 1.1));
        c = smoothstep(0.28, 0.85, c * 0.5 + 0.5);
        float fade = smoothstep(0.03, 0.22, dir.y) * (1.0 - smoothstep(0.55, 1.0, dir.y) * 0.3);
        vec3 cloudCol = mix(uSkyHorizon * 1.12, vec3(1.0, 0.95, 0.88), clamp(uSunDir.y + 0.35, 0.0, 1.0));
        cloudCol *= (1.0 - uNightFactor * 0.72);
        col = mix(col, cloudCol, c * fade * 0.35);
    }

    // Slightly darker ground bounce below horizon
    if (dir.y < 0.0) {
        col = mix(uSkyHorizon, uSkyHorizon * 0.65, clamp(-dir.y * 4.0, 0.0, 1.0));
    }

    FragColor = vec4(col, 1.0);
}
)GLSL";

// Procedural biome-blended terrain shader with slope cliffs, altitude snowline,
// micro grain detail, live day/night lighting, and headlight glow.
inline constexpr const char* kTerrainVert = ORR_GLSL_VERT_HDR R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec4 aBiomeW; // meadow, desert, alpine, volcanic

uniform mat4 uViewProj;
uniform vec2 uOriginOffset;

out vec3 vWorldPos;
out vec3 vNormal;
out vec4 vBiomeW;

void main() {
    vec3 lp = vec3(aPos.x - uOriginOffset.x, aPos.y, aPos.z - uOriginOffset.y);
    vWorldPos = lp;
    vNormal = aNormal;
    vBiomeW = aBiomeW;
    gl_Position = uViewProj * vec4(lp, 1.0);
}
)GLSL";

inline constexpr const char* kTerrainFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec3 vWorldPos;
in vec3 vNormal;
in vec4 vBiomeW;
out vec4 FragColor;

uniform vec3 uCamPos;
uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform vec3 uCarPos;
uniform vec3 uCarFwd;
uniform float uNightFactor;
uniform float uSnowCover;
uniform vec2 uOriginOffset;
uniform int uNumAiLights;
uniform vec4 uAiLightPos[12]; // xyz = local pos, w = kind (0=head, 1=brake, 2=pursuit red, 3=pursuit blue, 4=amber hazard)
uniform vec4 uAiLightDir[12]; // xyz = fwd dir, w = intensity

float hash21(vec2 p) {
    p = fract(p * vec2(234.34, 435.345));
    p += dot(p, p + 34.23);
    return fract(p.x * p.y);
}

float noise2(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

void main() {
    // True flat per-face normal for crisp low-poly hillside/cliff shading (zero extra VRAM!)
    vec3 flatN = normalize(cross(dFdx(vWorldPos), dFdy(vWorldPos)));
    vec3 smoothN = normalize(vNormal);
    vec3 N = (dot(flatN, smoothN) >= 0.0) ? flatN : -flatN;
    float h = vWorldPos.y;
    float slope = 1.0 - clamp(N.y, 0.0, 1.0);
    vec2 worldXZ = vWorldPos.xz + uOriginOffset;

    // Multi-scale procedural surface grain (replaces multi-MB terrain textures!)
    float grain = noise2(worldXZ * 0.06) * 0.65 + noise2(worldXZ * 0.24) * 0.35;

    vec3 cMeadow     = mix(vec3(0.11, 0.19, 0.09), vec3(0.18, 0.27, 0.13), grain);
    vec3 cDesert     = mix(vec3(0.32, 0.19, 0.13), vec3(0.45, 0.27, 0.19), grain);
    vec3 cNeonCity   = mix(vec3(0.08, 0.10, 0.15), vec3(0.13, 0.15, 0.21), grain);
    vec3 cIndustrial = mix(vec3(0.14, 0.15, 0.17), vec3(0.23, 0.23, 0.22), grain);

    vec3 albedo = cMeadow * vBiomeW.x + cDesert * vBiomeW.y + cNeonCity * vBiomeW.z + cIndustrial * vBiomeW.w;

    // Cliff rock blending on steep slopes (cool muted slate/sandstone)
    vec3 cliffCol = mix(vec3(0.18, 0.17, 0.16), vec3(0.28, 0.24, 0.21), grain);
    albedo = mix(albedo, cliffCol, smoothstep(0.18, 0.44, slope));

    // Alpine & volcanic snowline (+ gentle global snowfall dusting in snow weather)
    float snowFactor = smoothstep(105.0, 148.0, h + (grain - 0.5) * 18.0) * (1.0 - smoothstep(0.36, 0.58, slope));
    snowFactor *= (vBiomeW.z + vBiomeW.w * 0.55);
    snowFactor = max(snowFactor, uSnowCover * (1.0 - smoothstep(0.38, 0.65, slope)) * (0.55 + 0.45 * grain));
    albedo = mix(albedo, vec3(0.68, 0.71, 0.75), clamp(snowFactor, 0.0, 1.0));

    // Subtle volcanic lava glow near the distant volcano crater
    float vd = length(worldXZ - vec2(3900.0, 3700.0));
    float lavaGlow = (1.0 - smoothstep(120.0, 360.0, vd)) * smoothstep(235.0, 295.0, h) * vBiomeW.w;

    // Hemisphere ambient + directional sun/moon lighting
    float ndl = max(dot(N, normalize(uLightDir)), 0.0);
    vec3 amb = mix(uAmbientGround, uAmbientSky, N.y * 0.5 + 0.5);
    vec3 col = albedo * (amb + uLightColor * ndl * 1.15);
    col += vec3(1.0, 0.32, 0.04) * lavaGlow * 1.8;

    // Live car headlights pool at dusk/night
    if (uNightFactor > 0.05) {
        vec3 toFrag = vWorldPos - (uCarPos + uCarFwd * 2.0 + vec3(0.0, 0.8, 0.0));
        float dist = length(toFrag);
        vec3 dir = toFrag / max(dist, 0.001);
        float cone = smoothstep(0.72, 0.96, dot(dir, uCarFwd));
        float atten = 1.0 / (1.0 + dist * dist * 0.0014);
        col += albedo * vec3(1.0, 0.93, 0.78) * cone * atten * uNightFactor * 3.0;
    }

    // Dynamic AI headlights, brake/hazard pools & flashing red/blue pursuit light-bar canyon bounces!
    for (int i = 0; i < 12; ++i) {
        if (i >= uNumAiLights) break;
        vec4 lp = uAiLightPos[i];
        vec4 ld = uAiLightDir[i];
        vec3 toF = vWorldPos - lp.xyz;
        float distSq = dot(toF, toF);
        if (distSq > 2025.0) continue; // fast 45m reject
        float dist = sqrt(max(distSq, 0.001));
        vec3 dir = toF / dist;
        float kind = lp.w;
        if (kind < 0.5) {
            if (uNightFactor > 0.05) {
                float cone = smoothstep(0.76, 0.97, dot(dir, ld.xyz));
                float att = 1.0 / (1.0 + distSq * 0.012);
                col += albedo * vec3(1.0, 0.92, 0.74) * cone * att * uNightFactor * ld.w * 0.85;
            }
        } else if (kind < 1.5) {
            float att = 1.0 / (1.0 + distSq * 0.16);
            col += albedo * vec3(1.0, 0.14, 0.10) * att * ld.w * (0.18 + 0.35 * uNightFactor);
        } else if (kind < 3.5) {
            // Localized flashing red/blue emergency strobe catching nearby canyon walls & embankments
            vec3 ec = (kind < 2.5) ? vec3(1.0, 0.12, 0.14) : vec3(0.14, 0.48, 1.0);
            float att = 1.0 / (1.0 + distSq * 0.065);
            col += albedo * ec * att * ld.w * (0.28 + 0.52 * uNightFactor);
        } else {
            float att = 1.0 / (1.0 + distSq * 0.11);
            col += albedo * vec3(1.0, 0.58, 0.08) * att * ld.w * (0.22 + 0.42 * uNightFactor);
        }
    }

    // Exponential squared fog into horizon sky color
    float camDist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-pow(max(camDist * uFogDensity, 0.0001), 1.75));
    col = mix(col, uFogColor, clamp(fog, 0.0, 1.0));

    FragColor = vec4(col, 1.0);
}
)GLSL";

// Procedural highway road shader (asphalt grain, white edge lines, yellow center dashes, curbs,
// plus dynamic wet-road sky/headlight puddle reflections & light snow dusting!)
inline constexpr const char* kRoadVert = ORR_GLSL_VERT_HDR R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv; // u: -1..+1 across road (+shoulder beyond +-1), v: meters along loop

uniform mat4 uViewProj;
uniform vec2 uOriginOffset;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUv;

void main() {
    vec3 lp = vec3(aPos.x - uOriginOffset.x, aPos.y, aPos.z - uOriginOffset.y);
    vWorldPos = lp;
    vNormal = aNormal;
    vUv = aUv;
    gl_Position = uViewProj * vec4(lp, 1.0);
}
)GLSL";

inline constexpr const char* kRoadFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUv;
out vec4 FragColor;

uniform vec3 uCamPos;
uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform vec3 uCarPos;
uniform vec3 uCarFwd;
uniform float uNightFactor;
uniform float uWetness;
uniform float uSnowCover;
uniform vec2 uOriginOffset;
uniform float uTunnelFactor;
uniform int uNumAiLights;
uniform vec4 uAiLightPos[12]; // xyz = local pos, w = kind (0=head, 1=brake, 2=pursuit red, 3=pursuit blue, 4=amber hazard)
uniform vec4 uAiLightDir[12]; // xyz = fwd dir, w = intensity

float hash21(vec2 p) {
    p = fract(p * vec2(127.1, 311.7));
    p += dot(p, p + 19.19);
    return fract(p.x * p.y);
}

float noise2(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

void main() {
    float u = abs(vUv.x);
    float v = vUv.y;
    vec2 worldXZ = vWorldPos.xz + uOriginOffset;

    // Two non-aligned smooth asphalt octaves (37 deg rotation + irrational 1.73x ratio) -> ZERO checkerboard moire!
    const mat2 kRot37 = mat2(0.7986355, -0.6018150, 0.6018150, 0.7986355);
    float octA = noise2(worldXZ * 1.15);
    float octB = noise2((kRot37 * worldXZ) * (1.15 * 1.73));
    float fine = noise2((kRot37 * worldXZ) * 6.91);
    float grain = octA * 0.45 + octB * 0.35 + fine * 0.20;
    float patchNoise = sin(worldXZ.x * 0.17 + octA * 0.9) * cos(worldXZ.y * 0.13 - octB * 0.7) * 0.5 + 0.5;
    vec3 asphalt = mix(vec3(0.055, 0.058, 0.064), vec3(0.095, 0.098, 0.105), grain * 0.62 + patchNoise * 0.38);
    float baseRoughTex = 0.72;
    vec3 nPerturb = vec3(0.0);

    // Subtle tire wear tracks
    float wear = exp(-((u - 0.42) * 7.0) * ((u - 0.42) * 7.0)) * 0.022;
    asphalt -= vec3(wear);

    // Wet asphalt darkens & forms mirror-like puddle patches (near-zero roughness!)
    float puddleField = sin(worldXZ.x * 0.11 + patchNoise * 2.4) * cos(worldXZ.y * 0.095 - patchNoise * 1.1) * 0.5 + 0.5;
    float puddle = smoothstep(0.42, 0.80, puddleField);
    float wet = clamp(uWetness * (0.45 + 0.75 * puddle), 0.0, 1.0);
    float puddleMask = uWetness * puddle;
    asphalt *= (1.0 - wet * 0.42 - puddleMask * 0.14);

    vec3 albedo = asphalt;

    // Solid weathered white edge lines near u = 0.88 (crisp anti-aliased edge)
    float edgeLine = smoothstep(0.835, 0.855, u) * (1.0 - smoothstep(0.915, 0.935, u));
    albedo = mix(albedo, vec3(0.62, 0.63, 0.65), edgeLine);

    // Sharper, longer muted amber-yellow center dashes
    float centerMask = 1.0 - smoothstep(0.020, 0.032, u);
    float fv = fract(v / 17.5);
    float dash = smoothstep(0.32, 0.34, fv) * (1.0 - smoothstep(0.82, 0.84, fv));
    albedo = mix(albedo, vec3(0.66, 0.52, 0.15), centerMask * dash);

    // Muted racing red/off-white curbs on outer shoulder (u > 0.98)
    float curbMask = smoothstep(0.96, 1.0, u);
    float stripe = step(0.5, fract(v / 5.0));
    vec3 curbCol = mix(vec3(0.46, 0.12, 0.11), vec3(0.62, 0.61, 0.58), stripe);
    albedo = mix(albedo, curbCol, curbMask);

    // Light snow dusting along road edges during snow weather
    float edgeSnow = uSnowCover * smoothstep(0.55, 1.02, u) * (0.45 + 0.55 * patchNoise);
    albedo = mix(albedo, vec3(0.66, 0.69, 0.74), clamp(edgeSnow * 0.75, 0.0, 0.85));

    // Lighting + rain-driven road roughness (near-zero 0.04 in wet puddles!) & Fresnel sky reflection!
    vec3 N = normalize(vNormal + nPerturb);
    vec3 L = normalize(uLightDir);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);
    float ndl = max(dot(N, L), 0.0);
    float roadRough = mix(baseRoughTex, 0.04, wet);
    float shininess = mix(240.0, 20.0, roadRough);
    float specAmt = mix(0.18, 1.48, wet) * (1.0 - uNightFactor * 0.18);
    float spec = pow(max(dot(N, H), 0.0001), shininess) * specAmt;

    vec3 amb = mix(uAmbientGround, uAmbientSky, 0.75);
    vec3 col = albedo * (amb + uLightColor * ndl * 1.15) + uLightColor * spec;
    // Warm overhead tunnel ceiling pool glow when driving inside highway tunnels
    if (uTunnelFactor > 0.05) {
        float pool = 0.5 + 0.5 * sin(v * 0.52);
        col += albedo * vec3(1.0, 0.78, 0.44) * uTunnelFactor * (0.35 + 0.65 * pool) * 0.55;
    }

    // Fresnel mirror sheen from the wet road & puddle patches
    float fresnel = pow(max(1.0 - max(dot(N, V), 0.0), 0.0001), mix(3.0, 2.2, puddleMask));
    vec3 reflSky = mix(uFogColor, uAmbientSky * 1.55, 0.44);
    col = mix(col, reflSky, clamp((wet * fresnel * 0.68) + (puddleMask * fresnel * 0.34), 0.0, 0.78));

    // Reflective painted markings + headlight beam at night
    if (uNightFactor > 0.05) {
        vec3 toFrag = vWorldPos - (uCarPos + uCarFwd * 2.1 + vec3(0.0, 0.75, 0.0));
        float dist = length(toFrag);
        vec3 dir = toFrag / max(dist, 0.001);
        float cone = smoothstep(0.75, 0.97, dot(dir, uCarFwd));
        float atten = 1.0 / (1.0 + dist * dist * 0.0009);
        float paintBoost = 1.0 + (edgeLine + centerMask * dash) * 1.25 + wet * 0.45;
        col += albedo * vec3(1.0, 0.94, 0.80) * cone * atten * uNightFactor * 1.85 * paintBoost;
    }

    // Dynamic AI traffic headlights, crimson brake pools, amber wreck hazards & red/blue pursuit reflections!
    for (int i = 0; i < 12; ++i) {
        if (i >= uNumAiLights) break;
        vec4 lp = uAiLightPos[i];
        vec4 ld = uAiLightDir[i];
        vec3 toF = vWorldPos - lp.xyz;
        float distSq = dot(toF, toF);
        if (distSq > 2209.0) continue; // fast 47m reject
        float dist = sqrt(max(distSq, 0.001));
        vec3 dir = toF / dist;
        float kind = lp.w;
        float puddleGlint = 1.0 + wet * 0.65 + puddleMask * 0.95;
        if (kind < 0.5) {
            if (uNightFactor > 0.05) {
                float cone = smoothstep(0.78, 0.97, dot(dir, ld.xyz));
                float att = 1.0 / (1.0 + distSq * 0.0085);
                vec3 hCol = vec3(1.0, 0.91, 0.72) * cone * att * uNightFactor * ld.w;
                col += (albedo * 1.25 + vec3(0.16, 0.14, 0.10) * (wet * 0.45 + puddleMask * 0.85)) * hCol;
            }
        } else if (kind < 1.5) {
            float att = 1.0 / (1.0 + distSq * 0.14);
            float rearBias = 0.45 + 0.55 * smoothstep(-0.2, 0.9, -dot(dir, ld.xyz));
            vec3 bCol = vec3(1.0, 0.10, 0.06) * att * rearBias * ld.w * (0.28 + 0.55 * uNightFactor);
            col += (albedo * 1.15 + vec3(0.24, 0.02, 0.02) * puddleGlint) * bCol;
        } else if (kind < 3.5) {
            vec3 ec = (kind < 2.5) ? vec3(1.0, 0.08, 0.14) : vec3(0.10, 0.50, 1.0);
            float att = 1.0 / (1.0 + distSq * 0.065);
            vec3 pCol = ec * att * ld.w * (0.32 + 0.58 * uNightFactor);
            col += (albedo * 1.10 + ec * (0.18 * puddleGlint)) * pCol;
        } else {
            float att = 1.0 / (1.0 + distSq * 0.095);
            vec3 aCol = vec3(1.0, 0.56, 0.05) * att * ld.w * (0.32 + 0.55 * uNightFactor);
            col += (albedo * 1.10 + vec3(0.26, 0.14, 0.02) * puddleGlint) * aCol;
        }
    }

    float camDist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-pow(max(camDist * uFogDensity, 0.0001), 1.75));
    col = mix(col, uFogColor, clamp(fog, 0.0, 1.0));

    FragColor = vec4(col, 1.0);
}
)GLSL";

// Solid/instanced mesh shader (car, rivals with paint swap, wheels, trees, rocks, glowing streetlamps)
inline constexpr const char* kMeshVert = ORR_GLSL_VERT_HDR R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;
layout(location = 3) in vec2 aMat; // x = emissive, y = roughness

// Per-instance attributes (used when uInstanced == 1)
layout(location = 4) in vec3 iPos;
layout(location = 5) in vec2 iYawScale; // x = yaw radians, y = uniform scale
layout(location = 6) in float iTint;

uniform mat4 uViewProj;
uniform mat4 uModel;
uniform int uInstanced;
uniform vec2 uOriginOffset;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vLocalPos;
out vec3 vLocalNorm;
out vec3 vColor;
out vec2 vMat;

void main() {
    vec4 worldPos;
    vec3 worldNorm;
    vec3 col = aColor;

    if (uInstanced == 1) {
        float c = cos(iYawScale.x);
        float s = sin(iYawScale.x);
        float sc = iYawScale.y;
        vec3 lp = aPos * sc;
        worldPos = vec4(
            lp.x * c + lp.z * s + (iPos.x - uOriginOffset.x),
            lp.y + iPos.y,
            -lp.x * s + lp.z * c + (iPos.z - uOriginOffset.y),
            1.0
        );
        worldNorm = normalize(vec3(
            aNormal.x * c + aNormal.z * s,
            aNormal.y,
            -aNormal.x * s + aNormal.z * c
        ));
        // Subtle per-instance color variation without storing extra RGB bytes
        col *= (0.86 + iTint * 0.28);
    } else {
        worldPos = uModel * vec4(aPos, 1.0);
        worldNorm = normalize(mat3(uModel) * aNormal);
    }

    vWorldPos = worldPos.xyz;
    vNormal = worldNorm;
    vLocalPos = aPos;
    vLocalNorm = normalize(aNormal);
    vColor = col;
    vMat = aMat;
    gl_Position = uViewProj * worldPos;
}
)GLSL";

inline constexpr const char* kMeshFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vLocalPos;
in vec3 vLocalNorm;
in vec3 vColor;
in vec2 vMat; // x = emissive, y = roughness
out vec4 FragColor;

uniform vec3 uCamPos;
uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform vec3 uSkyZenith;
uniform vec3 uSkyHorizon;
uniform vec3 uAmbientSky;
uniform vec3 uAmbientGround;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform float uWetness;
uniform vec3 uCarPos;
uniform vec3 uCarFwd;
uniform float uNightFactor;
uniform float uBrakeLight;
uniform float uHazardBlink;
uniform float uHeadlightDim;
uniform int uBlinkerDir;     // -1 = right, 0 = off, +1 = left
uniform float uPursuitStrobe;// 0..1 alternating red/blue strobe phase
uniform vec3 uPursuitLightPos;
uniform vec3 uPursuitLightColor;
uniform vec3 uTintColor;
uniform int uReplacePaint;
uniform int uDetailMode; // 0 = prop/generic, 1 = car body, 2 = building, 3 = car bumper/hood, 4 = pursuit light bar
uniform vec2 uOriginOffset;

float hash21(vec2 p) {
    p = fract(p * vec2(127.1, 311.7));
    p += dot(p, p + 19.19);
    return fract(p.x * p.y);
}

void main() {
    float emissive = vMat.x;
    float baseRough = clamp(vMat.y, 0.04, 1.0);
    float upFacing = smoothstep(0.65, 0.90, vLocalNorm.y);
    // Rain lowers surface roughness cohesively across cars, roofs, guardrails & metal!
    float wetBoost = (uDetailMode == 1 || uDetailMode == 3) ? 0.42 : mix(0.68, 0.24, upFacing);
    float effRough = mix(baseRough, max(0.04, baseRough * wetBoost), uWetness);
    float gloss = 1.0 - effRough;

    vec3 N = normalize(vNormal);
    vec3 L = normalize(uLightDir);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 H = normalize(L + V);
    vec3 R = reflect(-V, N);
    float ndl = max(dot(N, L), 0.0);
    float ndv = max(dot(N, V), 0.0);
    float ndh = max(dot(N, H), 0.0);

    vec3 base = vColor;
    // Swap crimson body paint faces on AI rival cars so multiple colorful rivals share 3 recipes!
    if (uReplacePaint == 1 && emissive < 0.1 && vColor.r > 0.7 && vColor.g < 0.3 && vColor.b < 0.25) {
        base = uTintColor;
    } else if (uReplacePaint == 0) {
        base = vColor * uTintColor;
    }

    bool isCarPaint = (uDetailMode == 1 || uDetailMode == 3) && emissive < 0.1 && baseRough < 0.28;
    // Restrain base paint reflectance into grounded physical range (preserves uReplacePaint sentinel above!)
    if (isCarPaint) {
        float lum = dot(base, vec3(0.2126, 0.7152, 0.0722));
        base = mix(vec3(lum), base, 0.84) * 0.74;
    }

    // -------------------------------------------------------------------------
    // Procedural UV/math normal-perturbed beveled panel seams (ZERO textures!)
    // -------------------------------------------------------------------------
    if (uDetailMode == 1 || uDetailMode == 3) {
        if (isCarPaint) {
            float seamMask = 0.0;
            vec3 seamGrad = vec3(0.0);
            if (abs(vLocalNorm.x) > 0.55) {
                // Vertical door seams + belt-line crease + lower side-skirt gap
                float dzA = vLocalPos.z - 0.88;
                float dzB = vLocalPos.z + 0.08;
                float dzC = vLocalPos.z + 0.96;
                float dyH = vLocalPos.y - 0.88;
                float dyS = vLocalPos.y - 0.43;
                float sA = 1.0 - smoothstep(0.006, 0.022, abs(dzA));
                float sB = 1.0 - smoothstep(0.006, 0.022, abs(dzB));
                float sC = 1.0 - smoothstep(0.006, 0.022, abs(dzC));
                float sH = 1.0 - smoothstep(0.006, 0.024, abs(dyH));
                float sS = 1.0 - smoothstep(0.006, 0.024, abs(dyS));
                seamMask = clamp(sA + sB + sC + sH * 0.70 + sS * 0.85, 0.0, 1.0);
                // Beveled normal bend toward each gap edge
                seamGrad.z += sign(dzA) * sA + sign(dzB) * sB + sign(dzC) * sC;
                seamGrad.y += sign(dyH) * sH * 0.7 + sign(dyS) * sS * 0.9;
            } else if (vLocalNorm.y > 0.55 && abs(vLocalPos.z) > 0.82) {
                // Hood & trunk side/front panel gaps
                float dxH = abs(vLocalPos.x) - 0.62;
                float dzF = vLocalPos.z - 1.78;
                float dzR = vLocalPos.z + 1.80;
                float sx = 1.0 - smoothstep(0.006, 0.022, abs(dxH));
                float sf = 1.0 - smoothstep(0.006, 0.022, abs(dzF));
                float sr = 1.0 - smoothstep(0.006, 0.022, abs(dzR));
                seamMask = clamp(sx + sf + sr, 0.0, 1.0);
                seamGrad.x += sign(vLocalPos.x) * sign(dxH) * sx;
                seamGrad.z += sign(dzF) * sf + sign(dzR) * sr;
            }
            if (seamMask > 0.001) {
                base *= (1.0 - seamMask * 0.48);
                N = normalize(N + seamGrad * 0.28);
                R = reflect(-V, N);
                ndl = max(dot(N, L), 0.0);
                ndv = max(dot(N, V), 0.0);
                ndh = max(dot(N, H), 0.0);
            }
        }
        // Dark front honeycomb grille & splitter vents with subtle normal bevel
        if (emissive < 0.1 && baseRough > 0.75 && vLocalNorm.z > 0.7 && abs(vLocalPos.x) < 0.62) {
            float hx = sin(vLocalPos.x * 84.0 + vLocalPos.y * 44.0);
            float hy = sin(vLocalPos.x * 84.0 - vLocalPos.y * 44.0);
            float cell = smoothstep(0.16, 0.46, abs(hx * hy));
            base *= mix(0.32, 1.20, cell);
            N = normalize(N + vec3(hx * 0.14, hy * 0.14, 0.0));
            ndl = max(dot(N, L), 0.0);
        }
        // Procedural EU-style license plate strip & subtle character ticks on white plate coves
        if (emissive < 0.1 && vColor.r > 0.85 && vColor.g > 0.85 && vColor.b > 0.85 && abs(vLocalNorm.z) > 0.7) {
            base = vec3(0.66, 0.67, 0.69); // muted real plate reflectance
            float edgeX = abs(vLocalPos.x);
            bool isLeftBand = (vLocalNorm.z < 0.0) ? (vLocalPos.x > 0.185) : (vLocalPos.x < -0.185);
            if (isLeftBand && edgeX < 0.255) {
                base = vec3(0.07, 0.19, 0.48); // muted EU blue band
            } else if (edgeX < 0.175) {
                float tick = step(0.46, fract(vLocalPos.x * 16.0)) * step(0.32, fract((vLocalPos.y + 0.5) * 14.0));
                float border = step(0.245, edgeX);
                base = mix(base, vec3(0.08, 0.09, 0.12), max(tick * 0.68, border));
            }
        }
    }

    // -------------------------------------------------------------------------
    // Two-layer automotive clearcoat over metallic base coat vs matte roughness
    // -------------------------------------------------------------------------
    vec3 amb = mix(uAmbientGround, uAmbientSky, N.y * 0.5 + 0.5);
    vec3 specTerm = vec3(0.0);
    if (isCarPaint) {
        // Broad metallic base coat tinted slightly toward body paint + razor-sharp colorless clearcoat!
        float metallicLobe = pow(max(ndh, 0.0001), 38.0) * (0.44 + uWetness * 0.12);
        float clearcoatLobe = pow(max(ndh, 0.0001), 360.0) * (1.35 + uWetness * 0.35);
        vec3 baseTint = mix(vec3(1.0), normalize(base + vec3(0.02)), 0.55);
        specTerm = uLightColor * (baseTint * metallicLobe + vec3(clearcoatLobe));
    } else {
        float shininess = mix(12.0, 220.0, gloss * gloss);
        float specStrength = mix(0.05, 0.85, gloss * gloss) + uWetness * 0.22 * gloss;
        specTerm = uLightColor * (pow(max(ndh, 0.0001), shininess) * specStrength);
    }
    vec3 col = base * (amb + uLightColor * ndl * 1.18) + specTerm * (1.0 - emissive);

    // Procedural 3-color sky reflection (zenith, horizon, ground) tied to day/night cycle!
    vec3 envCol;
    if (R.y >= 0.0) {
        envCol = mix(uSkyHorizon, uSkyZenith, pow(max(R.y, 0.0001), 0.55));
    } else {
        envCol = mix(uSkyHorizon, uAmbientGround * 0.72, clamp(-R.y * 3.8, 0.0, 1.0));
    }
    float sunRefl = pow(max(dot(R, L), 0.0001), isCarPaint ? 240.0 : mix(14.0, 140.0, gloss * gloss));
    envCol += uLightColor * sunRefl * (isCarPaint ? 1.35 : (0.24 + 0.75 * gloss));

    float isGlass = 1.0 - smoothstep(0.05, 0.11, baseRough);
    float f0 = isCarPaint ? 0.052 : mix(0.03, 0.18, isGlass);
    float fresnel = f0 + (1.0 - f0) * pow(max(1.0 - ndv, 0.0001), isCarPaint ? 4.2 : mix(3.5, 4.2, isGlass));
    float reflCap = isCarPaint ? (0.58 + uWetness * 0.18) : mix(0.36 + uWetness * 0.18, 0.74, isGlass);
    float reflAmt = clamp(fresnel * gloss * gloss * (isCarPaint ? (0.92 + uWetness * 0.22) : mix(0.56 + uWetness * 0.24, 1.05, isGlass)), 0.0, reflCap) * (1.0 - emissive);
    col = mix(col, envCol, reflAmt);

    // Live car headlights illuminate trees, rocks, rivals, and buildings at night
    if (uNightFactor > 0.05 && emissive < 0.2) {
        vec3 toFrag = vWorldPos - (uCarPos + uCarFwd * 2.0 + vec3(0.0, 0.85, 0.0));
        float dist = length(toFrag);
        vec3 dir = toFrag / max(dist, 0.001);
        float cone = smoothstep(0.76, 0.96, dot(dir, uCarFwd));
        float atten = 1.0 / (1.0 + dist * dist * 0.0018);
        col += base * vec3(1.0, 0.93, 0.78) * cone * atten * uNightFactor * 2.6;
    }

    // Active pursuit interceptor flashing red/blue emergency bounce across nearby cars & tunnel/bridge walls!
    if (emissive < 0.2 && dot(uPursuitLightColor, uPursuitLightColor) > 0.01) {
        vec3 toFragP = vWorldPos - uPursuitLightPos;
        float distSqP = dot(toFragP, toFragP);
        if (distSqP < 1225.0) {
            float attP = 1.0 / (1.0 + distSqP * 0.038);
            float ndlP = max(dot(N, -toFragP / max(sqrt(distSqP), 0.001)), 0.12);
            col += base * uPursuitLightColor * attP * ndlP * (0.38 + 0.68 * uNightFactor);
        }
    }

    // -------------------------------------------------------------------------
    // Emissive lamps, rounded-rect car lights, hazard/blinker flashers, pursuit strobe & window grids!
    // -------------------------------------------------------------------------
    if (uDetailMode == 4 && emissive > 0.35) {
        // Flashing red/blue roof pursuit interceptor light bar!
        bool isRedSide = (vLocalPos.x < 0.0);
        bool flashOn = isRedSide ? (uPursuitStrobe < 0.5) : (uPursuitStrobe >= 0.5);
        vec3 strobeCol = isRedSide ? vec3(1.0, 0.14, 0.14) : vec3(0.14, 0.58, 1.0);
        col = flashOn ? (strobeCol * 3.4) : (strobeCol * 0.25);
    } else if (emissive > 0.78) {
        // Subtle rounded-rect halo shaping on headlights (modulated by uHeadlightDim for wrecked cars!)
        float lampBoost = mix(0.65, 2.9, uNightFactor) * uHeadlightDim;
        if (uDetailMode == 1) {
            vec2 lf = fract(vLocalPos.xy * 5.0) - 0.5;
            float core = 1.0 - smoothstep(0.28, 0.55, length(lf));
            lampBoost *= (0.85 + 0.35 * core);
        }
        col = mix(col * mix(0.35, 1.0, uHeadlightDim), base * lampBoost,
                  clamp((uNightFactor * 0.90 + 0.28) * uHeadlightDim, 0.0, 1.0));
    } else if (emissive > 0.35) {
        float brakeBoost = 0.65 + uBrakeLight * 2.3 + uNightFactor * 0.85;
        if (uDetailMode == 1 || uDetailMode == 3) {
            // Crisp dual horizontal LED bar detail inside taillights
            float bar = smoothstep(0.25, 0.70, abs(sin(vLocalPos.y * 42.0)));
            brakeBoost *= (0.82 + 0.38 * bar);
        }
        col = mix(col, base * brakeBoost, clamp(uBrakeLight * 0.88 + uNightFactor * 0.52 + 0.16, 0.0, 1.0));
    } else if (emissive > 0.20) {
        if (uDetailMode == 2 && abs(vLocalNorm.y) < 0.6) {
            // Crisp procedural facade window grid (ZERO PNG textures!)
            float hu = (abs(vLocalNorm.x) > abs(vLocalNorm.z)) ? vLocalPos.z : vLocalPos.x;
            float hv = vLocalPos.y;
            vec2 gUv = vec2(hu / 1.55, hv / 2.25);
            vec2 cell = floor(gUv);
            vec2 f = fract(gUv);
            // Mullion border: crisp concrete piers & floor spandrels around rounded window panes
            float wx = smoothstep(0.14, 0.20, f.x) * (1.0 - smoothstep(0.80, 0.86, f.x));
            float wy = smoothstep(0.20, 0.27, f.y) * (1.0 - smoothstep(0.76, 0.83, f.y));
            float winMask = wx * wy;
            float sillLine = 1.0 - smoothstep(0.0, 0.09, abs(f.y - 0.16));

            // Deterministic per-window interior light hash (warm amber / cool cyan / neon magenta / unlit)
            float h = hash21(cell + floor((vWorldPos.xz + uOriginOffset) * 0.06) * 17.3);
            vec3 dayGlass = mix(vec3(0.14, 0.21, 0.31), envCol, 0.62);
            vec3 warmGlow = vec3(1.0, 0.78, 0.42) * (1.25 + 0.65 * fract(h * 11.7));
            vec3 coolGlow = vec3(0.42, 0.88, 1.0) * (1.15 + 0.55 * fract(h * 7.3));
            vec3 neonMag  = vec3(0.98, 0.32, 0.78) * (1.05 + 0.45 * fract(h * 19.1));
            vec3 unlitNight = mix(vec3(0.04, 0.06, 0.10), envCol * 0.45, 0.45);
            vec3 nightWin = (h > 0.62) ? warmGlow : ((h > 0.44) ? coolGlow : ((h > 0.34) ? neonMag : unlitNight));
            float litOn = smoothstep(0.08, 0.64, uNightFactor);
            vec3 paneCol = mix(dayGlass, nightWin, litOn);

            vec3 concreteWall = base * (amb + uLightColor * ndl * 1.15) * (1.0 - sillLine * 0.22);
            col = mix(concreteWall, paneCol, winMask);
        } else {
            // Non-window roof/glass band fallback
            vec3 dayGlass = mix(vec3(0.16, 0.24, 0.34), envCol, 0.55);
            vec3 nightWin = base * (1.1 + 0.5 * fract(vWorldPos.y * 0.31));
            col = mix(dayGlass, nightWin, smoothstep(0.12, 0.72, uNightFactor));
        }
    }

    // Bug fix: NEVER apply to uDetailMode==3 (hood/bumpers) or side fender sheet metal!
    // Require forward/rear-facing lamp surface (abs(vLocalNorm.z) > 0.65) so fenders stay pure body paint.
    if (uDetailMode == 1 && (uHazardBlink > 0.05 || uBlinkerDir != 0)) {
        bool onLampBand = abs(vLocalNorm.z) > 0.65 && abs(vLocalPos.z) > 1.78 && vLocalPos.y > 0.56 && vLocalPos.y < 0.69;
        bool onCornerX = abs(vLocalPos.x) > 0.58;
        bool sideOk = (uHazardBlink > 0.05) ||
                      (uBlinkerDir > 0 && vLocalPos.x > 0.58) ||
                      (uBlinkerDir < 0 && vLocalPos.x < -0.58);
        if (onLampBand && onCornerX && sideOk) {
            float pulse = (uHazardBlink > 0.05) ? uHazardBlink : 1.0;
            col = mix(col, vec3(1.0, 0.52, 0.06) * 2.0, clamp(pulse * 0.85, 0.0, 0.90));
        }
    }

    float camDist = length(vWorldPos - uCamPos);
    float fog = 1.0 - exp(-pow(max(camDist * uFogDensity, 0.0001), 1.75));
    col = mix(col, uFogColor, clamp(fog, 0.0, 1.0));

    FragColor = vec4(col, 1.0);
}
)GLSL";

// Procedural 3D FX shader for skidmarks (mode 0), soft smoke/dust puffs (mode 1),
// and grounding contact shadows (mode 2)! Zero sprite/shadow PNGs!
inline constexpr const char* kFxVert = ORR_GLSL_VERT_HDR R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aColor;

uniform mat4 uViewProj;

out vec2 vUv;
out vec4 vColor;

void main() {
    vUv = aUv;
    vColor = aColor;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
)GLSL";

inline constexpr const char* kFxFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec2 vUv;
in vec4 vColor;
out vec4 FragColor;

uniform int uSoftCircle;

void main() {
    float alpha = vColor.a;
    if (uSoftCircle == 1) {
        vec2 d = vUv * 2.0 - 1.0;
        float r2 = dot(d, d);
        if (r2 > 1.0) discard;
        alpha *= (1.0 - r2) * (1.0 - r2);
    } else if (uSoftCircle == 2) {
        // Analytical contact shadow: soft-edged dark chassis footprint + 4 tight wheel-edge AO pools!
        vec2 d = vUv * 2.0 - 1.0;
        vec2 ad = abs(d);
        float dist = pow(max(pow(max(ad.x, 0.0001), 2.8) + pow(max(ad.y, 0.0001), 2.8), 0.0001), 1.0 / 2.8);
        if (dist > 1.0) discard;
        float core = 1.0 - smoothstep(0.32, 0.98, dist);
        // Tighter darkening directly under all 4 tire contact patches (front/rear, left/right)
        vec2 wDist = (ad - vec2(0.56, 0.56)) / vec2(0.24, 0.22);
        float tireAo = exp(-dot(wDist, wDist) * 1.45) * 0.42;
        alpha = clamp(alpha * core + tireAo * alpha * 1.35, 0.0, 0.92);
    }
    FragColor = vec4(vColor.rgb, alpha);
}
)GLSL";

// Zero-VBO procedural weather shader (320 falling rain streaks stretched by car velocity or snowflakes via gl_VertexID!)
inline constexpr const char* kWeatherVert = ORR_GLSL_VERT_HDR R"GLSL(
uniform mat4 uViewProj;
uniform vec3 uCamPos;
uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform vec3 uCarVel;
uniform float uTime;
uniform int uIsSnow; // 0 = rain, 1 = snow

out float vAlpha;
out vec2 vQuadUv;

float hash1(float n) { return fract(sin(n * 127.1 + 311.7) * 43758.5453123); }

void main() {
    int id = gl_VertexID / 6;
    int corner = gl_VertexID % 6;
    float fid = float(id);

    // 2 triangles per rain/snow billboard quad
    vec2 uvs[6] = vec2[](
        vec2(0.0, 0.0), vec2(1.0, 0.0), vec2(1.0, 1.0),
        vec2(0.0, 0.0), vec2(1.0, 1.0), vec2(0.0, 1.0)
    );
    vec2 uv = uvs[corner];
    vQuadUv = uv;

    // Wrap droplets inside a 70x28x70m box following the camera
    vec3 box = vec3(70.0, 28.0, 70.0);
    float fallSpeed = (uIsSnow == 1) ? (3.2 + hash1(fid + 3.1) * 2.4) : (26.0 + hash1(fid + 3.1) * 10.0);
    vec3 base = vec3(
        hash1(fid + 1.3) * box.x,
        hash1(fid + 2.7) * box.y,
        hash1(fid + 4.9) * box.z
    );
    if (uIsSnow == 1) {
        base.x += sin(uTime * 1.1 + fid * 0.7) * 2.2;
        base.z += cos(uTime * 0.9 + fid * 1.1) * 2.2;
    } else {
        base.x += uTime * 3.5; // slight wind slant
    }
    base.y -= uTime * fallSpeed;

    vec3 rel = mod(base - uCamPos + box * 0.5, box) - box * 0.5;
    vec3 worldCenter = uCamPos + rel;

    vec3 offset;
    if (uIsSnow == 1) {
        offset = uCamRight * ((uv.x - 0.5) * 0.14) + uCamUp * ((uv.y - 0.5) * 0.14);
        vAlpha = (1.0 - smoothstep(14.0, 35.0, length(rel))) * 0.85;
    } else {
        // Stretch rain streak directly along relative velocity (turns rain into horizontal warp streaks at high speed!)
        vec3 relVel = vec3(3.5, -fallSpeed, 0.0) - uCarVel * 0.78;
        float speedMag = length(relVel);
        vec3 streakDir = relVel / max(speedMag, 0.001);
        vec3 sideDir = normalize(cross(streakDir, normalize(worldCenter - uCamPos + vec3(0.0, 0.001, 0.0))));
        float camDist = length(rel);
        float streakLen = clamp(speedMag * 0.062, 1.15, 4.6);
        // Thinned width (~40% slimmer than 0.032) + near-lens fade to eliminate foreground slashes!
        float nearFade = smoothstep(5.0, 12.0, camDist);
        float farFade = 1.0 - smoothstep(18.0, 35.0, camDist);
        offset = sideDir * ((uv.x - 0.5) * 0.019) + streakDir * ((uv.y - 0.5) * streakLen);
        vAlpha = nearFade * farFade * (0.34 + clamp(speedMag / 150.0, 0.0, 0.22));
    }
    vec3 pos = worldCenter + offset;
    gl_Position = uViewProj * vec4(pos, 1.0);
}
)GLSL";

inline constexpr const char* kWeatherFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in float vAlpha;
in vec2 vQuadUv;
out vec4 FragColor;

uniform int uIsSnow;
uniform float uIntensity;

void main() {
    float a = vAlpha * uIntensity;
    vec3 col = vec3(0.76, 0.84, 0.94);
    if (uIsSnow == 1) {
        vec2 d = vQuadUv * 2.0 - 1.0;
        float r2 = dot(d, d);
        if (r2 > 1.0) discard;
        a *= (1.0 - r2);
        col = vec3(0.96, 0.98, 1.0);
    }
    FragColor = vec4(col, a);
}
)GLSL";

// Zero-VBO full-screen radial speed-lines pass (faint streaks from corners/edges above ~65% max speed!)
inline constexpr const char* kSpeedLinesVert = ORR_GLSL_VERT_HDR R"GLSL(
out vec2 vUv;
void main() {
    vec2 pos[3] = vec2[](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    vUv = pos[gl_VertexID] * 0.5 + 0.5;
    gl_Position = vec4(pos[gl_VertexID], 0.0, 1.0);
}
)GLSL";

inline constexpr const char* kSpeedLinesFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec2 vUv;
out vec4 FragColor;

uniform float uSpeedFactor;   // 0 below ~65% max speed, 1 at top speed / boost
uniform float uCrashFlash;    // 0..1 fast warm/red flash on violent impact
uniform float uCrashVignette; // 0..1 persistent slow-mo dark-crimson tunnel framing
uniform float uTime;
uniform float uAspect;

float hash1(float n) { return fract(sin(n * 127.1 + 311.7) * 43758.5453123); }

void main() {
    if (uSpeedFactor <= 0.01 && uCrashFlash <= 0.01 && uCrashVignette <= 0.01) discard;
    vec2 d = (vUv - 0.5) * 2.0;
    vec2 ds = vec2(d.x * uAspect * 0.62, d.y);
    float r = length(ds);

    vec3 outCol = vec3(0.0);
    float outAlpha = 0.0;

    // 1. Faint radial speed streaks around corners/edges above ~65% max speed
    if (uSpeedFactor > 0.01 && r > 0.52) {
        float ang = atan(ds.y, ds.x);
        float sector = floor((ang + 3.14159265) * 14.0);
        float rnd = hash1(sector);
        float ray = pow(max(sin(ang * 44.0 + rnd * 12.0), 0.0), 10.0);
        float pulse = 0.55 + 0.45 * sin(r * 14.0 - uTime * (26.0 + rnd * 14.0) + rnd * 20.0);
        float mask = smoothstep(0.54, 1.18, r);
        outCol = vec3(0.92, 0.96, 1.0);
        outAlpha = ray * pulse * mask * uSpeedFactor * 0.28;
    }

    // 2. Burnout / GTA 6 Impact Time: warm/red edge flash + moody desaturated tunnel vignette
    if (uCrashVignette > 0.01 || uCrashFlash > 0.01) {
        float edge = smoothstep(0.32, 1.25, length(d));
        float vigA = edge * uCrashVignette * 0.52;
        vec3 vigCol = mix(vec3(0.18, 0.14, 0.14), vec3(0.86, 0.22, 0.12), uCrashFlash);
        float flashA = uCrashFlash * (0.28 + 0.22 * edge);
        float combA = clamp(vigA + flashA, 0.0, 0.72);
        if (combA > outAlpha) {
            outCol = mix(outCol, vigCol, clamp(combA / max(outAlpha + combA, 0.001), 0.0, 1.0));
            outAlpha = clamp(outAlpha + combA * (1.0 - outAlpha), 0.0, 0.76);
        }
    }

    if (outAlpha <= 0.005) discard;
    FragColor = vec4(outCol, outAlpha);
}
)GLSL";

// Zero-VBO single-pass NFSMW (2005) / GTA:SA radial speed blur + high-speed visual grade (<= 8 taps!)
inline constexpr const char* kRadialBlurVert = ORR_GLSL_VERT_HDR R"GLSL(
out vec2 vUv;
void main() {
    vec2 pos[3] = vec2[](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    vUv = pos[gl_VertexID] * 0.5 + 0.5;
    gl_Position = vec4(pos[gl_VertexID], 0.0, 1.0);
}
)GLSL";

inline constexpr const char* kRadialBlurFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec2 vUv;
out vec4 FragColor;

uniform sampler2D uSceneTex;
uniform vec2 uFocusCenter;  // screen vanishing point / car focus (e.g. 0.5, 0.44)
uniform float uBlurStrength;// 0..1 ramped from ~60% top speed + boost/near-miss pulse
uniform float uAspect;
uniform float uBoostFactor;    // 0..1 nitro intensity hint
uniform int uEnableBlur;       // 0 or 1
uniform int uEnableGrade;      // 0 or 1
uniform float uTunnelFactor;   // 0..1 inside highway tunnel (warm->cool exposure shift)
uniform float uLightningFlash; // 0..1 rain-storm lightning flash

float hash21(vec2 p) {
    p = fract(p * vec2(127.1, 311.7));
    p += dot(p, p + 19.19);
    return fract(p.x * p.y);
}

// Filmic ACES approximation (Narkowicz 2015): rich sunlit highlights, deep punchy shadows!
vec3 acesFilm(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    vec3 col;
    vec2 dir = vUv - uFocusCenter;
    float rDist = length(vec2(dir.x * uAspect * 0.68, dir.y));
    if (uBlurStrength <= 0.008 || uEnableBlur == 0) {
        // Zero-cost fast path at low speed (single tap!)
        col = texture(uSceneTex, vUv).rgb;
    } else {
        // Keep the center of the road razor-sharp for weaving through tight gaps!
        float radMask = smoothstep(0.14, 0.70, rDist);
        float jitter = hash21(gl_FragCoord.xy) - 0.5;
        vec2 maxOff = dir * (uBlurStrength * radMask * (0.138 + uBoostFactor * 0.045));

        vec3 accum = vec3(0.0);
        // 8 fast jittered/stepped taps along radial direction (mobile-safe, zero banding!)
        for (int i = 0; i < 8; ++i) {
            float t = clamp((float(i) + jitter * 0.65) / 7.0, 0.0, 1.0);
            vec2 suv = clamp(vUv - maxOff * t, vec2(0.001), vec2(0.999));
            accum += texture(uSceneTex, suv).rgb;
        }
        col = accum * 0.125;
    }

    // Subtle distance-scaled cool desaturated aerial perspective near horizon band
    float horizonBand = exp(-pow(abs(vUv.y - 0.50) * 4.4, 2.0));
    col = mix(col, mix(col, vec3(0.46, 0.52, 0.60), 0.16), horizonBand * (1.0 - uTunnelFactor * 0.85));

    // Brief warm-to-cool exposure shift inside highway tunnels
    if (uTunnelFactor > 0.01) {
        vec3 tunTint = mix(vec3(1.06, 0.99, 0.90), vec3(0.86, 0.95, 1.10), uTunnelFactor);
        col *= tunTint * (1.04 + uTunnelFactor * 0.12);
    }

    // Rain-storm lightning flash illumination (sky-biased so road & vehicles stay crisp and dramatic!)
    if (uLightningFlash > 0.01) {
        float skyMask = smoothstep(0.32, 0.85, vUv.y);
        col = col * (1.0 + uLightningFlash * (0.24 + 0.48 * skyMask))
            + vec3(0.52, 0.64, 0.88) * uLightningFlash * skyMask * 0.28;
    }

    // Always-on subtle optical dashcam edge vignette (deepens gently at high speed!)
    float baseEdge = smoothstep(0.42, 1.18, rDist);
    float vig = 1.0 - baseEdge * (0.18 + uBlurStrength * 0.22);
    if (uEnableGrade == 1 && uBlurStrength > 0.008) {
        vec3 warmGrade = mix(vec3(1.04, 1.00, 0.94), vec3(1.01, 1.02, 1.06), uBoostFactor * 0.42);
        col *= mix(vec3(1.0), warmGrade, uBlurStrength * 0.52);
    }
    col *= vig;

    // Restrained ACES Filmic tone mapping: smooth highlight roll-off toward natural warm white
    col = acesFilm(col * 1.04);

    FragColor = vec4(col, 1.0);
}
)GLSL";

// Minimal 2D colored quad shader for HUD panels and built-in 5x7 bitmap font
inline constexpr const char* kHudVert = ORR_GLSL_VERT_HDR R"GLSL(
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec4 aColor;

uniform vec2 uScreenSize;

out vec4 vColor;

void main() {
    vec2 ndc = (aPos / uScreenSize) * 2.0 - 1.0;
    ndc.y = -ndc.y; // top-left origin in pixels
    vColor = aColor;
    gl_Position = vec4(ndc, 0.0, 1.0);
}
)GLSL";

inline constexpr const char* kHudFrag = ORR_GLSL_FRAG_HDR R"GLSL(
in vec4 vColor;
out vec4 FragColor;
void main() {
    FragColor = vColor;
}
)GLSL";

} // namespace orr::shaders
