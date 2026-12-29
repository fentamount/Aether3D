#version 450

layout(set = 0, binding = 0, std140) uniform FrameBlock {
    mat4 viewProj;
    mat4 invViewProj;
    vec4 cameraWorldPosAndTime;
    vec4 viewportSizeAndInv;
} frameData;

layout(push_constant) uniform GridParams {
    vec4 params; // x=cell size, y=major interval, z=fade distance, w=opacity
} pc;

layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 outColor;

float gridLine(vec2 coordinate, float spacing) {
    vec2 derivative = fwidth(coordinate / spacing);
    vec2 line = abs(fract(coordinate / spacing - 0.5) - 0.5) / max(derivative, vec2(1e-5));
    return 1.0 - min(min(line.x, line.y), 1.0);
}

void main() {
    vec2 ndc = uv * 2.0 - 1.0;
    vec4 nearH = frameData.invViewProj * vec4(ndc, 0.0, 1.0);
    vec4 farH = frameData.invViewProj * vec4(ndc, 1.0, 1.0);
    vec3 nearP = nearH.xyz / max(abs(nearH.w), 1e-6) * sign(nearH.w);
    vec3 farP = farH.xyz / max(abs(farH.w), 1e-6) * sign(farH.w);
    vec3 ray = normalize(farP - nearP);
    if (abs(ray.y) < 1e-5) discard;
    float t = -nearP.y / ray.y;
    if (t < 0.0) discard;

    vec3 world = nearP + ray * t;
    float fadeDistance = max(pc.params.z, 1e-3);
    float distanceFade = clamp(1.0 - length(world.xz - frameData.cameraWorldPosAndTime.xz) / fadeDistance,
                                0.0, 1.0);
    float minor = gridLine(world.xz, max(pc.params.x, 1e-4));
    float major = gridLine(world.xz, max(pc.params.x * pc.params.y, 1e-4));
    float alpha = max(minor * 0.20, major * 0.46) * distanceFade * pc.params.w;
    vec3 color = mix(vec3(0.105, 0.12, 0.145), vec3(0.34, 0.37, 0.42), alpha);
    if (abs(world.x) < pc.params.x * 0.012) color = mix(color, vec3(0.78, 0.22, 0.19), 0.78 * distanceFade);
    if (abs(world.z) < pc.params.x * 0.012) color = mix(color, vec3(0.18, 0.43, 0.86), 0.78 * distanceFade);
    gl_FragDepth = gl_FragCoord.z;
    outColor = vec4(color, alpha);
}
