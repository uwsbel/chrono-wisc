#include "chrono_planet/lod/TileBounds.h"

#include <algorithm>
#include <cmath>

#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

namespace {

// A tile narrower than this share of its height, on the ground at its center, splits in latitude only. At 1/sqrt(2)
// both kinds of split leave children between 0.71 and 1.41 of square.
constexpr double kThinAspect = 0.70710678118654752;

// Clips a tile to +-90 latitude and wraps its center longitude.
TileBounds clampAtPoles(TileBounds b) {
    b.centerLatDeg = std::clamp(b.centerLatDeg, -90.0, 90.0);
    if (b.centerLatDeg + b.halfHeightDeg > 90.0) {
        b.halfHeightDeg = 90.0 - b.centerLatDeg;
    }
    if (b.centerLatDeg - b.halfHeightDeg < -90.0) {
        b.halfHeightDeg = b.centerLatDeg + 90.0;
    }
    b.centerLonDeg = util::wrapLongitude(b.centerLonDeg);
    return b;
}

}  // namespace

int childCount(const TileBounds& b) {
    const double widthOverHeight = b.halfWidthDeg * std::cos(util::deg2rad(b.centerLatDeg)) / b.halfHeightDeg;
    return widthOverHeight < kThinAspect ? 2 : 4;
}

std::array<TileBounds, 4> childBounds(const TileBounds& b) {
    const double hw = b.halfWidthDeg * 0.5, hh = b.halfHeightDeg * 0.5;
    if (childCount(b) == 2) {
        return {{clampAtPoles({b.centerLonDeg, b.centerLatDeg + hh, b.halfWidthDeg, hh}), clampAtPoles({b.centerLonDeg, b.centerLatDeg - hh, b.halfWidthDeg, hh}), {}, {}}};
    }
    return {{clampAtPoles({util::wrapLongitude(b.centerLonDeg + hw), b.centerLatDeg + hh, hw, hh}),
             clampAtPoles({util::wrapLongitude(b.centerLonDeg - hw), b.centerLatDeg + hh, hw, hh}),
             clampAtPoles({util::wrapLongitude(b.centerLonDeg + hw), b.centerLatDeg - hh, hw, hh}),
             clampAtPoles({util::wrapLongitude(b.centerLonDeg - hw), b.centerLatDeg - hh, hw, hh})}};
}

double distanceToBounds(const TileBounds& b, const ChVector3d& cameraM, double minElev, double maxElev, double sphereRadiusM) {
    // Clamp lon/lat to the rectangle and radius to the elevation range, then take the chord.
    const util::LonLat cam = util::lonLatOf(cameraM.x(), cameraM.y(), cameraM.z());
    const double camR = cameraM.Length();
    const double elev = std::clamp(camR - sphereRadiusM, std::min(minElev, maxElev), std::max(minElev, maxElev));
    const double lat = std::clamp(cam.lat, b.centerLatDeg - b.halfHeightDeg, b.centerLatDeg + b.halfHeightDeg);
    const double lon = util::wrapLongitude(b.centerLonDeg + std::clamp(util::wrapLongitude(cam.lon - b.centerLonDeg), -b.halfWidthDeg, b.halfWidthDeg));
    const ChVector3d surf = util::pointOnSphere(lon, lat, sphereRadiusM + elev);
    return (cameraM - surf).Length();
}

}  // namespace planet
}  // namespace chrono
