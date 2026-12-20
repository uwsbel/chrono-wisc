// Detail of a ground surface too fine for its mesh: relief, drawn by tilting the normal, small pits, clods that stand on
// the ground and cast shadows, and variation of color. All are functions of the place on the ground, x and y of the mesh
// with z up, so they stay put whatever mesh is drawn.

layout(set = MATERIAL_DESCRIPTOR_SET, binding = 14) uniform SurfaceDetail
{
    vec4 relief;      // longest wavelength (m), octaves, RMS slope of an octave, darkening of the hollows
    vec4 tone;        // longest wavelength (m), octaves, variation of brightness, unused
    vec4 patchColor;  // color of patches of other ground (linear), and how strongly they show
    vec4 clods;       // largest diameter (m), sizes, share of the places taken, unused
    vec4 pits;        // the same for pits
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

// Four random numbers of a cell, from 0 to 1
vec4 detailRandom(ivec2 cell, int salt)
{
    uint h = detailHash(cell, salt);
    uint k = h * 0x9e3779b1u;
    return vec4(uvec4(h, h >> 16, k, k >> 16) & 0xffffu) / 65535.0;
}

// Cells are at least so many times as wide as what stands in them
const float clodCells = 4.0, pitCells = 1.8;
const float clodHeight = 0.5 / clodCells;  // of the highest, in cells
const int maxPits = 8;

// The place on the ground or on a clod that the fragment shows, with the height over the mesh. Set by surfaceDetail
vec3 detailPlace;
vec3 detailGround;     // the normal of the ground without its detail, in the frame of the mesh
float detailPixel;     // width of a pixel there
float detailStanding;  // share of the relief that is not pressed flat
vec3 detailPits[maxPits];  // the pits there, from the largest size on, and how many
int detailPitCount = 0;

// Find the clod that a ray from a place on the ground or a clod leaves last, if it passes through any: where that is (with the
// height over the ground), the normal there, and a random number of the clod. Clods are balls cut by a few planes. Low rays
// are raised, to be above all clods before they have crossed half a cell.
bool detailClod(vec3 from, vec3 ray, out vec3 hit, out vec3 normal, out float shade)
{
    // In a frame sheared so that the ground is level
    vec3 level = vec3(ray.xy, dot(ray, detailGround) / max(detailGround.z, 0.1));
    level.z = max(level.z, 0.3 * length(level.xy));
    level = normalize(level);
    float farthest = 0.0;
    float cellSize = detail.clods.x * clodCells;
    mat2 turn = mat2(1.0);
    for (int i = 0; i < int(detail.clods.y); ++i)
    {
        if (detailWeight(cellSize / clodCells, 0.5 * detailPixel) <= 0.0) break;
        vec2 start = turn * from.xy / cellSize;
        vec2 way = turn * level.xy;
        ivec2 cell = ivec2(floor(start)), side = ivec2(sign(way));
        // Which of the next cells the ray gets to before it is above the highest clods
        bvec2 crosses = notEqual(ivec2(floor(start + way * (clodHeight / level.z))), cell);
        for (int k = 0; k < 4; ++k)
        {
            if ((k & 1) > int(crosses.x) || (k >> 1) > int(crosses.y)) continue;
            ivec2 at = cell + side * ivec2(k & 1, k >> 1);
            vec4 random = detailRandom(at, 128 + i);
            if (random.x > detail.clods.z) continue;
            float size = mix(0.35, 1.0, random.y * random.y) / clodCells;
            vec2 center = vec2(at) + mix(vec2(0.5 * size), vec2(1.0 - 0.5 * size), random.zw);
            float radius = 0.5 * size * cellSize;
            radius *= detailStanding * detailWeight(2.0 * radius, 0.5 * detailPixel);
            vec3 toCenter = vec3(center * turn * cellSize, 0.0) - from;
            float middle = dot(toCenter, level);
            float inside = radius * radius - dot(toCenter, toCenter) + middle * middle;
            if (inside <= 0.0) continue;
            float enters = middle - sqrt(inside), leaves = middle + sqrt(inside);
            vec3 outward = (leaves * level - toCenter) / radius;
            for (int plane = 0; plane < 5; ++plane)
            {
                // Four sides that lean in, at uneven angles round it, and the top
                vec4 uneven = fract(random * (7.3 + 5.1 * float(plane)));
                float angle = 1.5708 * (float(plane) + 0.8 * uneven.x) + 6.2832 * random.z;
                float lean = plane == 4 ? 1.2 + 0.5 * uneven.y : 0.2 + 0.7 * uneven.y;
                vec3 facing = vec3(cos(lean) * vec2(cos(angle), sin(angle)), sin(lean));
                float depth = (plane == 4 ? 0.45 : 0.6) + 0.3 * uneven.z;
                float along = dot(facing, level), meets = (depth * radius + dot(facing, toCenter)) / along;
                if (along > 0.0)
                {
                    if (meets < leaves) { leaves = meets; outward = facing; }
                }
                else
                    enters = max(enters, meets);
            }
            if (leaves <= max(max(farthest, enters), 0.05 * radius)) continue;
            farthest = leaves;
            normal = outward;
            shade = random.w;
        }
        cellSize *= 0.5;
        turn = detailTurn * turn;
    }
    hit = from + farthest * level;
    return farthest > 0.0;
}

// The pit of one size that a place is in or at the rim of: the way from its center in radii, and its depth in radii
vec3 detailPit(vec2 place, mat2 turn, float cellSize, int salt)
{
    vec2 p = turn * place / cellSize;
    ivec2 cell = ivec2(floor(p));
    vec4 random = detailRandom(cell, salt);
    float radius = 0.5 * mix(0.4, 1.0, random.y * random.y) / pitCells;
    vec2 center = vec2(cell) + mix(vec2(1.5 * radius), vec2(1.0 - 1.5 * radius), random.zw);
    // Most are worn shallow
    float depth = random.x > detail.pits.z ? 0.0 : mix(0.12, 0.4, pow(random.x / detail.pits.z, 2.0));
    return vec3((p - center) / radius, depth * detailStanding * detailWeight(2.0 * radius * cellSize, detailPixel));
}

// Color the ground, and tilt its unit normal (eye space). `toEye` is the unit vector to the eye.
void surfaceDetail(vec3 toEye, inout vec3 color, inout vec3 n)
{
    vec2 across = dFdx(modelPos.xy), down = dFdy(modelPos.xy);
    float pixel = max(0.5 * (length(across) + length(down)), 1e-6);
    mat3 frame = mat3(pc.modelView);
    detailPixel = pixel;
    detailStanding = 1.0 - detailFlattening;
    detailPlace = vec3(modelPos.xy, 0.0);
    detailGround = n * frame;

    float tone = 0.0;
    vec3 hit, clodNormal;
    float shade;
    bool clod = detailClod(detailPlace, toEye * frame, hit, clodNormal, shade);
    if (clod)
    {
        detailPlace = hit;
        tone += 0.3 * (shade - 0.5);
    }
    vec2 place = detailPlace.xy;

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
    slope *= detailStanding * detail.relief.z;
    tone += detailStanding * detail.relief.w * hollow;

    if (!clod)
    {
        float cellSize = detail.pits.x * pitCells;
        turn = mat2(1.0);
        for (int i = 0; i < min(int(detail.pits.y), maxPits); ++i)
        {
            if (detailWeight(cellSize / pitCells, pixel) <= 0.0) break;
            vec3 pit = detailPit(place, turn, cellSize, 192 + i);
            detailPits[detailPitCount++] = vec3(pit.xy * turn, pit.z);
            float t = length(pit.xy);
            float rim = smoothstep(0.75, 1.05, t);
            slope += pit.z * (2.0 * (1.0 - rim) - 0.4 * rim * (1.0 - smoothstep(1.05, 1.5, t)) / max(t, 1e-3)) * (pit.xy * turn);
            cellSize *= 0.5;
            turn = detailTurn * turn;
        }
    }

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
    if (clod)
        n = normalize(frame * vec3(clodNormal.xy + detailGround.xy / max(detailGround.z, 0.1) * clodNormal.z - slope, clodNormal.z));
    else
        n = normalize(n - frame * vec3(slope, 0.0));
}

// Share of the light from a direction that clods and the rims of pits let through, to where the normal is `n` (eye space)
float surfaceDetailSunlight(vec3 toLight, vec3 n)
{
    if (dot(toLight, n) <= 0.0) return 1.0;  // dark in any case
    vec3 ray = toLight * mat3(pc.modelView);
    float rise = dot(ray, detailGround) / max(detailGround.z, 0.1);
    vec3 hit, normal;
    float shade;
    if (detailClod(detailPlace, ray, hit, normal, shade)) return 0.0;

    float light = 1.0;
    float run = max(length(ray.xy), 1e-4);
    for (int i = 0; i < detailPitCount; ++i)
    {
        vec3 pit = detailPits[i];
        float below = 1.0 - dot(pit.xy, pit.xy);
        if (below > 0.0 && pit.z > 0.0)
        {
            // How much steeper than the ray it is up to the rim, in a bowl that is a paraboloid
            float toward = dot(pit.xy, ray.xy / run);
            float over = pit.z * (sqrt(toward * toward + below) + toward) - rise / run;
            light *= 1.0 - smoothstep(-0.03, 0.03, over);
        }
    }
    return light;
}
