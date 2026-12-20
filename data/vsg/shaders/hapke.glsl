// Scattering of light by a particulate surface such as a regolith, after Hapke, with shadow hiding and macroscopic
// roughness but without coherent backscatter (https://doi.org/10.1002/2013JE004580). It sends much of the light back to
// where it came from: ground is brightest with the light behind the viewer, and a full disk is as bright at its edge.

layout(set = MATERIAL_DESCRIPTOR_SET, binding = 15) uniform HapkeMaterial
{
    vec4 particles;  // single scattering albedo, shape and weight of the two lobes, amplitude of the opposition effect
    vec4 surface;    // width of the opposition effect, porosity factor, tangent of the roughness angle, scale
} hapke;

// Tangent-like terms of the roughness correction, for the cosine and sine of an angle to the normal
vec2 hapkeSlopes(float cosine, float sine)
{
    float x = cosine / (max(sine, 1e-4) * hapke.surface.z);
    return exp(vec2(-2.0 * x, -x * x) * RECIPROCAL_PI);
}

// Light scattered on average after the first time
float hapkeMultiple(float cosine)
{
    float w = hapke.particles.x, x = cosine / hapke.surface.y;
    float gamma = sqrt(1.0 - w), r0 = (1.0 - gamma) / (1.0 + gamma);
    return 1.0 / (1.0 - w * x * (r0 + (0.5 - r0 * x) * log((1.0 + x) / x)));
}

// Brightness of white ground for the cosines of incidence, emission and phase. The scale makes it that of a diffuse
// surface where the light comes in at 30 degrees and is seen from straight above, as maps of the Moon's color have it.
float hapkeBrightness(float cosI, float cosE, float cosG)
{
    float w = hapke.particles.x, b = hapke.particles.y, c = hapke.particles.z, tanTheta = hapke.surface.z;
    float sinI = sqrt(max(1.0 - cosI * cosI, 0.0)), sinE = sqrt(max(1.0 - cosE * cosE, 0.0));
    float cosPsi = clamp((cosG - cosI * cosE) / max(sinI * sinE, 1e-5), -1.0, 1.0);
    float psi = acos(cosPsi) * RECIPROCAL_PI, sinHalf2 = 0.5 * (1.0 - cosPsi);
    float f = exp(-2.0 * sqrt((1.0 - cosPsi) / max(1.0 + cosPsi, 1e-5)));

    // Rough ground shows the facets that lean to the light and the eye, and hides some from each
    float chi = 1.0 / sqrt(1.0 + PI * tanTheta * tanTheta);
    vec2 slopesI = hapkeSlopes(cosI, sinI), slopesE = hapkeSlopes(cosE, sinE);
    float etaI = chi * (cosI + sinI * tanTheta * slopesI.y / (2.0 - slopesI.x));
    float etaE = chi * (cosE + sinE * tanTheta * slopesE.y / (2.0 - slopesE.x));
    float mu0, mu, lesser;
    if (cosI >= cosE) {
        float share = tanTheta / (2.0 - slopesE.x - psi * slopesI.x);
        mu0 = cosI + sinI * share * (cosPsi * slopesE.y + sinHalf2 * slopesI.y);
        mu = cosE + sinE * share * (slopesE.y - sinHalf2 * slopesI.y);
        lesser = cosI / etaI;
    } else {
        float share = tanTheta / (2.0 - slopesI.x - psi * slopesE.x);
        mu0 = cosI + sinI * share * (slopesI.y - sinHalf2 * slopesE.y);
        mu = cosE + sinE * share * (cosPsi * slopesI.y + sinHalf2 * slopesE.y);
        lesser = cosE / etaE;
    }
    mu0 = max(chi * mu0, 1e-5);
    mu = max(chi * mu, 1e-5);
    float seen = mu / etaE * cosI / etaI * chi / (1.0 - f + f * chi * lesser);

    float b2 = b * b;
    float phase = 0.5 * (1.0 - b2) * ((1.0 + c) * pow(1.0 - 2.0 * b * cosG + b2, -1.5) + (1.0 - c) * pow(1.0 + 2.0 * b * cosG + b2, -1.5));
    float tanHalfG = sqrt(max(1.0 - cosG, 0.0) / max(1.0 + cosG, 1e-5));
    float opposition = 1.0 + hapke.particles.w / (1.0 + tanHalfG / hapke.surface.x);
    return hapke.surface.w * mu0 / (mu0 + mu) * (phase * opposition + hapkeMultiple(mu0) * hapkeMultiple(mu) - 1.0) * seen;
}
