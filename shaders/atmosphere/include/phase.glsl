float phase_rayleigh(float cosTheta)
{
    return (3.0 / (16.0 * PI)) * (1.0 + cosTheta * cosTheta);
}

float phase_mie_hg(float cosTheta, float g)
{
    float g2 = g * g;
    float d = max(1.0 + g2 - 2.0 * g * cosTheta, 1e-4);
    return (1.0 / (4.0 * PI)) * (1.0 - g2) / (d * sqrt(d));
}

// Concentrate the blue band in a separate forward lobe when the profile specifies one.
vec3 phase_mie(float cosTheta, float g, float blueG)
{
    float broad = phase_mie_hg(cosTheta, g);
    return vec3(broad, broad, phase_mie_hg(cosTheta, blueG));
}
