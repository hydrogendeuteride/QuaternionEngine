// Linear sRGB to BT.2020, with D65 white in both spaces.
const mat3 to2020 = mat3(0.627404, 0.069097, 0.016391,
                         0.329283, 0.919540, 0.088013,
                         0.043313, 0.011363, 0.895596);

vec3 hdr10(vec3 nits)
{
    vec3 y = clamp(nits / 10000.0, 0.0, 1.0);
    vec3 p = pow(y, vec3(2610.0 / 16384.0));
    return pow((3424.0 / 4096.0 + (2413.0 / 128.0) * p) /
               (1.0 + (2392.0 / 128.0) * p), vec3(2523.0 / 32.0));
}
