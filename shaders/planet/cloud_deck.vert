#version 450
#extension GL_GOOGLE_include_directive : require
#include "input_structures.glsl"
#include "planet/cube_face.glsl"
#include "atmosphere/include/body_frame.glsl"

layout(push_constant) uniform DeckPush
{
    vec4 center_radius;
    vec4 rotation;
    float polar_scale;
    float opacity;
    int face;
    uint object_id;
} pc;

layout(location = 0) out vec2 uv;
layout(location = 1) out vec3 pos;
layout(location = 2) out vec3 normal;

void main()
{
    // One instanced triangle strip per row of this cube face.
    uv = vec2(gl_VertexIndex / 2, gl_InstanceIndex + (gl_VertexIndex & 1)) / 64.0;
    vec3 dir = cubesphere_face_uv_to_direction(pc.face, uv);
    vec3 scale = vec3(1.0, pc.polar_scale, 1.0);
    normal = body_to_world(pc.rotation, normalize(dir / scale));
    pos = pc.center_radius.xyz + pc.center_radius.w * body_to_world(pc.rotation, dir * scale);
    gl_Position = sceneData.viewproj * vec4(pos, 1.0);
}
