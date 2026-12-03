#version 330

// Haganav color grade. Our own code (see assets/CREDITS.md).
//
// It runs once per screen pixel, over the finished world image, before the
// HUD is drawn. The steps and numbers come from docs/art-direction.md.
// The same math, with tests, is in src/core/color_grade.cpp. Keep the two
// files in step: change one, change the other.

// From raylib's default vertex shader.
in vec2 fragTexCoord;

uniform sampler2D texture0; // the world image
uniform vec2 resolution;    // its size in pixels
uniform uint frame;         // the render frame number; it seeds the grain

out vec4 finalColor;

// Step 1: desaturate.
const float kDesaturateAmount = 0.25;
const vec3 kLumaWeights = vec3(0.30, 0.59, 0.11);
// Step 2: multiply by #e2dbcf.
const vec3 kTint = vec3(226.0, 219.0, 207.0) / 255.0;
// Step 3: film grain, gray 128 +/- 35 (out of 255), overlay at 35%.
const float kGrainMid = 128.0 / 255.0;
const float kGrainSpread = 35.0 / 255.0;
const float kGrainStrength = 0.35;
// Step 4: vignette, in window heights from the center.
const float kVignetteStart = 0.40;
const float kVignetteEnd = 0.95;
const vec3 kVignetteColor = vec3(15.0, 12.0, 10.0) / 255.0;
const float kVignetteAlpha = 0.4;

// The "lowbias32" integer hash by Chris Wellons (public domain).
// Same as core::grade::hash32.
uint hash32(uint x) {
    x ^= x >> 16u;
    x *= 0x7feb352du;
    x ^= x >> 15u;
    x *= 0x846ca68bu;
    x ^= x >> 16u;
    return x;
}

// Same as core::grade::grainValue.
float grainValue(uint x, uint y, uint f) {
    uint h = hash32(x + hash32(y + hash32(f)));
    float unit = float(h >> 8u) / 16777216.0;
    return kGrainMid + (2.0 * unit - 1.0) * kGrainSpread;
}

// Same as core::grade::overlay, for three channels at once.
vec3 overlay(vec3 base, float blend) {
    vec3 dark = 2.0 * base * blend;
    vec3 bright = 1.0 - 2.0 * (1.0 - base) * (1.0 - blend);
    // step() gives 1 where base <= 0.5, else 0.
    return mix(bright, dark, step(base, vec3(0.5)));
}

// Same as core::grade::vignetteAlpha.
float vignetteAlpha(float fromCenter) {
    float ramp = (fromCenter - kVignetteStart) / (kVignetteEnd - kVignetteStart);
    return kVignetteAlpha * clamp(ramp, 0.0, 1.0);
}

void main() {
    vec3 c = texture(texture0, fragTexCoord).rgb;

    // 1. Desaturate.
    float gray = dot(c, kLumaWeights);
    c = mix(c, vec3(gray), kDesaturateAmount);

    // 2. Multiply by the tint.
    c *= kTint;

    // 3. Film grain. gl_FragCoord is the pixel center, so its whole part
    //    is the pixel's column and row, counted from the bottom-left.
    uvec2 pixel = uvec2(gl_FragCoord.xy);
    float grain = grainValue(pixel.x, pixel.y, frame);
    c = mix(c, overlay(c, grain), kGrainStrength);

    // 4. Vignette.
    float fromCenter = length(gl_FragCoord.xy - 0.5 * resolution) / resolution.y;
    c = mix(c, kVignetteColor, vignetteAlpha(fromCenter));

    // Alpha 1: the graded image fully replaces what was on the screen.
    finalColor = vec4(c, 1.0);
}
