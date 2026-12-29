#version 450

layout(location = 0) in vec3 worldNormal;
layout(location = 1) in vec3 worldPosition;
layout(location = 2) in vec2 uv;
layout(location = 3) flat in uint drawFlags;
layout(location = 4) in vec4 materialColor;
layout(location = 5) in vec3 cameraWorldPos;
layout(location = 0) out vec4 outColor;

const uint FLAG_SELECTED = 1u << 0u;
const uint FLAG_ACTIVE = 1u << 1u;
const uint FLAG_MODIFIER_ERROR = 1u << 2u;
const uint FLAG_UV_CHECKER = 1u << 3u;

void main() {
    vec3 n = normalize(worldNormal);
    vec3 lightDir = normalize(vec3(-0.42, 0.78, 0.46));
    float diffuse = max(dot(n, lightDir), 0.0);
    float hemi = 0.5 + 0.5 * n.y;
    vec3 viewDir = normalize(cameraWorldPos - worldPosition);
    float cavity = clamp(1.0 - abs(dFdx(dot(n, viewDir))) * 2.2, 0.78, 1.0);
    float studio = (0.22 + 0.58 * diffuse + 0.20 * hemi) * cavity;
    vec3 color = materialColor.rgb * studio;

    if ((drawFlags & FLAG_UV_CHECKER) != 0u) {
        vec2 checkerUv = floor(fract(uv) * 12.0);
        float checker = mod(checkerUv.x + checkerUv.y, 2.0);
        color *= mix(vec3(0.72), vec3(1.10), checker);
    }
    if ((drawFlags & FLAG_SELECTED) != 0u) color = mix(color, vec3(1.0, 0.48, 0.08), 0.18);
    if ((drawFlags & FLAG_ACTIVE) != 0u) color = mix(color, vec3(1.0, 0.68, 0.22), 0.12);
    if ((drawFlags & FLAG_MODIFIER_ERROR) != 0u) color = mix(color, vec3(0.95, 0.08, 0.055), 0.62);
    outColor = vec4(color, materialColor.a);
}
