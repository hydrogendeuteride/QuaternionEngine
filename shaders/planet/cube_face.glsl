vec3 cubesphere_face_uv_to_direction(int faceIndex, vec2 uv01)
{
    vec2 uv = clamp(uv01, vec2(0.0), vec2(1.0)) * 2.0 - 1.0;
    vec3 dir = vec3(0.0, 0.0, 1.0);
    switch (faceIndex)
    {
        case 0: dir = vec3(1.0, -uv.y, -uv.x); break;
        case 1: dir = vec3(-1.0, -uv.y, uv.x); break;
        case 2: dir = vec3(uv.x, 1.0, uv.y); break;
        case 3: dir = vec3(uv.x, -1.0, -uv.y); break;
        case 4: dir = vec3(uv.x, -uv.y, 1.0); break;
        case 5: dir = vec3(-uv.x, -uv.y, -1.0); break;
        default: break;
    }
    return normalize(dir);
}
