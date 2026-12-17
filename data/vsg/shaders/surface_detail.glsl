// Detail of a ground surface too fine for its mesh: relief, drawn by tilting the normal, and variation of color.
// Both are functions of the place on the ground, x and y of the mesh with z up, so they stay put whatever mesh is drawn.

layout(set = MATERIAL_DESCRIPTOR_SET, binding = 14) uniform SurfaceDetail
{
    vec4 relief;      // longest wavelength (m), octaves, RMS slope of an octave, darkening of the hollows
    vec4 tone;        // longest wavelength (m), octaves, variation of brightness, unused
    vec4 patchColor;  // color of patches of other ground (linear), and how strongly they show
} detail;

uint detailHash(ivec2 cell, int salt)
{
    uint h = uint(cell.x) * 0x8da6b343u + uint(cell.y) * 0xd8163841u + uint(salt) * 0xcb1ab31fu;
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    return h ^ (h >> 16);
}

vec2 detailGradient(ivec2 cell, int salt)
{
    float angle = float(detailHash(cell, salt) & 0xffffu) * (6.28318531 / 65536.0);
    return vec2(cos(angle), sin(angle));
}

// Gradient noise on a unit lattice, about in [-0.7, 0.7]: its slopes along x and y, and its value
vec3 detailNoise(vec2 p, int salt)
{
    ivec2 cell = ivec2(floor(p));
    vec2 f = fract(p);
    vec2 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    vec2 du = 30.0 * f * f * (f * (f - 2.0) + 1.0);
    vec2 ga = detailGradient(cell, salt);
    vec2 gb = detailGradient(cell + ivec2(1, 0), salt);
    vec2 gc = detailGradient(cell + ivec2(0, 1), salt);
    vec2 gd = detailGradient(cell + ivec2(1, 1), salt);
    float a = dot(ga, f);
    float b = dot(gb, f - vec2(1.0, 0.0));
    float c = dot(gc, f - vec2(0.0, 1.0));
    float d = dot(gd, f - vec2(1.0, 1.0));
    float k = a - b - c + d;
    vec2 slope = ga + u.x * (gb - ga) + u.y * (gc - ga) + u.x * u.y * (ga - gb - gc + gd) + du * (u.yx * k + vec2(b, c) - a);
    return vec3(slope, a + u.x * (b - a) + u.y * (c - a) + u.x * u.y * k);
}

// How much of an octave a pixel can show: all of it from five pixels to a wavelength, none from two
float detailWeight(float wavelength, float pixel)
{
    return smoothstep(2.0, 5.0, wavelength / pixel);
}

// Turn of the lattice from one octave to the next, so they do not line up
const mat2 detailTurn = mat2(0.8, 0.6, -0.6, 0.8);

// Color the ground, and find what to add to its unit normal (eye space)
void surfaceDetail(inout vec3 color, out vec3 normalOffset)
{
    vec2 place = modelPos.xy;
    vec2 across = dFdx(place), down = dFdy(place);
    float pixel = max(0.5 * (length(across) + length(down)), 1e-6);

    vec2 slope = vec2(0.0);
    float hollow = 0.0;
    float wavelength = detail.relief.x;
    mat2 turn = mat2(1.0);
    for (int i = 0; i < int(detail.relief.y); ++i)
    {
        float weight = detailWeight(wavelength, pixel);
        if (weight <= 0.0) break;
        vec3 noise = detailNoise(turn * place / wavelength, i);
        // Squared toward both extremes, which leaves flats between lumps and pits
        float shape = 2.0 * abs(noise.z);
        slope += weight * 2.5 * shape * (noise.xy * turn);
        hollow += weight * noise.z * abs(noise.z);
        wavelength *= 0.5;
        turn = detailTurn * turn;
    }
    float standing = 1.0 - detailFlattening;
    slope *= standing * detail.relief.z;
    float tone = standing * detail.relief.w * hollow;

    float patches = 0.0;
    wavelength = detail.tone.x;
    turn = mat2(1.0);
    for (int i = 0; i < int(detail.tone.y); ++i)
    {
        float weight = detailWeight(wavelength, pixel);
        if (weight <= 0.0) break;
        float noise = detailNoise(turn * place / wavelength, 64 + i).z;
        tone += weight * detail.tone.z * noise;
        patches += weight * noise * exp2(-0.5 * float(i));
        wavelength *= 0.4;
        turn = detailTurn * turn;
    }

    color = mix(color, detail.patchColor.rgb, detail.patchColor.a * smoothstep(-0.1, 0.5, patches));
    color *= max(1.0 + tone, 0.0);
    normalOffset = mat3(pc.modelView) * vec3(-slope, 0.0);
}
