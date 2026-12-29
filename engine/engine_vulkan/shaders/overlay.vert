#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec4 inColor;
layout(location = 0) out vec4 color;

layout(push_constant) uniform OverlayPushConstants {
    mat4 viewProj;
    float depthBias;
    float pad0;
    float pad1;
    float pad2;
} pc;

void main() {
    gl_Position = pc.viewProj * vec4(inPos, 1.0);
    gl_Position.z += pc.depthBias * gl_Position.w;
    color = inColor;
}
