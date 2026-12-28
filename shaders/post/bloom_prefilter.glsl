vec3 bloom_prefilter(vec3 c, float threshold)
{
    // Soft threshold before averaging so subpixel highlights survive.
    float m = max(max(c.r, c.g), c.b);
    float knee = max(threshold * 0.5, 1e-5);
    float s = clamp(m - threshold + knee, 0.0, 2.0 * knee);
    float excess = max(m - threshold, s * s / (4.0 * knee));
    // A dense core should not wash out all the surrounding stars.
    return c * (excess / max(m, 1e-5)) / (1.0 + excess / 12.0);
}
