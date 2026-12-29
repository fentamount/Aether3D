#version 450

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUv;

layout(set = 0, binding = 0, std140) uniform FrameBlock {
    mat4 viewProj;
    mat4 invViewProj;
    vec4 cameraWorldPosAndTime;
    vec4 viewportSizeAndInv;
} frameData;

layout(set = 0, binding = 1, std140) uniform DrawBlock {
    mat4 modelMatrix;
    mat4 normalMatrix;
    vec4 baseColor;
    uint flags;
    uint pad0;
    uint pad1;
    uint pad2;
} drawData;

layout(location = 0) out vec3 worldNormal;
layout(location = 1) out vec3 worldPosition;
layout(location = 2) out vec2 uv;
layout(location = 3) flat out uint drawFlags;
layout(location = 4) out vec4 materialColor;
layout(location = 5) out vec3 cameraWorldPos;

void main() {
    vec4 world = drawData.modelMatrix * vec4(inPosition, 1.0);
    worldPosition = world.xyz;
    worldNormal = normalize((drawData.normalMatrix * vec4(inNormal, 0.0)).xyz);
    uv = inUv;
    drawFlags = drawData.flags;
    materialColor = drawData.baseColor;
    cameraWorldPos = frameData.cameraWorldPosAndTime.xyz;
    gl_Position = frameData.viewProj * world;
}
