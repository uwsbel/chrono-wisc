#ifndef CH_PLANET_MATH_H
#define CH_PLANET_MATH_H

// The few helpers the module's sources share, internal to the library: angles and blends, positions on a sphere,
// and the lattice hash of the procedural fields. Vectors are Chrono's.
//
// Every angle conversion inside the library goes through util::deg2rad and util::rad2deg, so that one position has one
// set of bits wherever it is computed. Installed headers cannot include this file and use Chrono's CH_DEG_TO_RAD.

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "chrono/core/ChVector3.h"
#include "chrono/utils/ChConstants.h"

namespace chrono {
namespace planet {

namespace util {

// Left unparenthesized on purpose. Folding the constant (as CH_DEG_TO_RAD does) changes the last bit and moves
// hashed cells.
constexpr double deg2rad(double deg) {
    return deg * CH_PI / 180.0;
}
constexpr double rad2deg(double rad) {
    return rad * 180.0 / CH_PI;
}

// Meters along a great circle per degree of arc, on a sphere of the given radius. Unparenthesized like deg2rad.
constexpr double metersPerDegree(double radius) {
    return radius * CH_PI / 180.0;
}

// Linear interpolation, unclamped.
constexpr double lerp(double a, double b, double t) {
    return a + t * (b - a);
}
constexpr float lerp(float a, float b, float t) {
    return a + t * (b - a);
}

// Hermite and quintic eases on a t already in [0, 1].
constexpr double smoothstep01(double t) {
    return t * t * (3.0 - 2.0 * t);
}
constexpr float smoothstep01(float t) {
    return t * t * (3.0f - 2.0f * t);
}
constexpr double smootherstep01(double t) {
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}
constexpr float smootherstep01(float t) {
    return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

// Grids with fewer samples than this are evaluated on the calling thread: spreading smaller ones costs more than it saves.
constexpr size_t kParallelMinSamples = 256 * 256;

// Longitude folded into [-180, 180).
inline double wrapLongitude(double lonDeg) {
    double shifted = std::fmod(lonDeg + 180.0, 360.0);
    if (shifted < 0.0) {
        shifted += 360.0;
    }
    return shifted - 180.0;
}

// Whether two longitude ranges (degrees, each given west to east) share a longitude, on either side of the dateline.
inline bool longitudesOverlap(double west, double east, double otherWest, double otherEast) {
    for (double turn : {0.0, 360.0, -360.0}) {
        if (!(east + turn < otherWest || west + turn > otherEast)) {
            return true;
        }
    }
    return false;
}

// cos(lat) with a floor, for anything that divides by it: the floor is met a millionth of the radius from a pole, some
// meters on a planet.
constexpr double kMinCosLat = 1e-6;
inline double cosLatClamped(double latDeg) {
    return std::max(kMinCosLat, std::cos(deg2rad(latDeg)));
}

// Geographic position in degrees.
struct LonLat {
    double lon, lat;
};

// The point under a planet-centered position, at any altitude.
inline LonLat lonLatOf(double x, double y, double z) {
    const double r = std::sqrt(x * x + y * y + z * z);
    const double s = r > 0.0 ? std::clamp(z / r, -1.0, 1.0) : 0.0;
    return {rad2deg(std::atan2(y, x)), rad2deg(std::asin(s))};
}

// Inverse of lonLatOf: the planet-centered position at a distance from the center.
inline ChVector3d pointOnSphere(double lonDeg, double latDeg, double radius) {
    const double lam = deg2rad(lonDeg), phi = deg2rad(latDeg);
    const double rcp = radius * std::cos(phi);
    return ChVector3d(rcp * std::cos(lam), rcp * std::sin(lam), radius * std::sin(phi));
}

// Orthonormal right-handed east, north, up at a point, in planet-centered coordinates.
struct EnuFrame {
    ChVector3d east, north, up;
};

// Frame at a lon/lat. Ill-defined at the poles.
inline EnuFrame enuAt(double lonDeg, double latDeg) {
    const double lam = deg2rad(lonDeg), phi = deg2rad(latDeg);
    const double sl = std::sin(lam), cl = std::cos(lam);
    const double sp = std::sin(phi), cp = std::cos(phi);
    return {ChVector3d(-sl, cl, 0.0), ChVector3d(-sp * cl, -sp * sl, cp), ChVector3d(cp * cl, cp * sl, sp)};
}

// Outward unit vector at a lon/lat, the up of enuAt.
inline ChVector3d dirFromLonLat(double lonDeg, double latDeg) {
    return enuAt(lonDeg, latDeg).up;
}

}  // namespace util

// Grid-cell hash and octave fade shared by the procedural fields. They run per sample per octave.
namespace field {

// A hash salt offset by a field seed. Seed 0 leaves the salt unchanged.
constexpr int seeded(int salt, int seed) {
    return static_cast<int>(static_cast<unsigned>(salt) + static_cast<unsigned>(seed) * 1000003u);
}

// Deterministic 32-bit hash of a grid cell and a salt.
inline unsigned hash32(int x, int y, int salt) {
    unsigned h = static_cast<unsigned>(x) * 374761393u ^ static_cast<unsigned>(y) * 668265263u ^ static_cast<unsigned>(salt) * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

// hash32 mapped onto [0, 1).
inline float hash01(int x, int y, int salt) {
    return hash32(x, y, salt) / 4294967296.f;
}

// floor() for doubles within int range.
inline int fastFloor(double x) {
    const int i = static_cast<int>(x);
    return i - (x < i ? 1 : 0);
}

// The weight in [0, 1] of an octave as its features become resolvable: 0 with fewer than zeroBelowSamples samples
// across a feature, 1 from fullAtSamples (which must be the larger).
inline double resolutionFade(double samplesAcrossFeature, double zeroBelowSamples, double fullAtSamples) {
    if (samplesAcrossFeature < zeroBelowSamples) {
        return 0.0;
    }
    return util::smoothstep01(std::min(1.0, (samplesAcrossFeature - zeroBelowSamples) / (fullAtSamples - zeroBelowSamples)));
}

// The fade of a crater or a rock bed: gone with fewer than 2 samples across it, in full from 4.
constexpr double kFadeZeroSamples = 2.0, kFadeFullSamples = 4.0;

// The share of a feature `sizeDeg` across that ground of the given resolution (ChElevationSampler::GetResolution) does
// not show: what is left of it to add to that ground. 1 where the resolution is infinite.
inline double shareMissing(double sizeDeg, double resolutionDeg) {
    return 1.0 - resolutionFade(sizeDeg / resolutionDeg, kFadeZeroSamples, kFadeFullSamples);
}

// C1 bump on |t| < 1, peak 1 at t = 0.
inline double bump(double t) {
    const double u = 1.0 - t * t;
    return (u > 0.0) ? u * u : 0.0;
}

}  // namespace field

}  // namespace planet
}  // namespace chrono

#endif
