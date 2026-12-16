#ifndef CH_PLANET_TILE_BOUNDS_H
#define CH_PLANET_TILE_BOUNDS_H

#include <array>

#include "chrono/core/ChVector3.h"

namespace chrono {
namespace planet {

// A tile's rectangle of longitude and latitude: its center and half extents, all in degrees.
struct TileBounds {
    double centerLonDeg, centerLatDeg, halfWidthDeg, halfHeightDeg;
};

// How many tiles a tile splits into. Four, as a quadtree's, where it is about as wide as tall on the ground.
// Toward a pole a tile of equal degrees each way grows thin, its width shrinking as the cosine of its latitude:
// there it splits in two, north and south, keeping its width, until its children are about square again. So a
// tile's cells stay within a factor of 1.4 of square at any latitude, where a plain quadtree's are 12 times taller
// than wide at 85 degrees. A tile's level still counts the halvings of its height.
[[nodiscard]] int childCount(const TileBounds& b);

// The tiles a tile splits into: NE, NW, SW, SE; or north, south where childCount is two (the last two are then unused).
[[nodiscard]] std::array<TileBounds, 4> childBounds(const TileBounds& b);

// Chord distance from a camera position (meters) to the nearest point of the tile's elevation shell
// on a sphere of the given radius.
[[nodiscard]] double distanceToBounds(const TileBounds& b, const ChVector3d& cameraM, double minElev, double maxElev, double sphereRadiusM);

}  // namespace planet
}  // namespace chrono

#endif  // CH_PLANET_TILE_BOUNDS_H
