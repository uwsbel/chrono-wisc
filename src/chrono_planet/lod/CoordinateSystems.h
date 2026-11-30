#ifndef CH_PLANET_COORDINATESYSTEMS_H
#define CH_PLANET_COORDINATESYSTEMS_H

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

// The lon/lat coordinate system, with position and tile-bounds types in degrees.
struct CH_PLANET_API Spherical {
    // A point on the sphere, in degrees.
    struct Position {
        double lon, lat;
    };

    // Geographic center and half extents, all in degrees.
    struct Boundary {
        double centerLonDeg, centerLatDeg, halfWidthDeg, halfHeightDeg;
    };
};

class SphericalTraits;

}  // namespace planet
}  // namespace chrono

#endif   // CH_PLANET_COORDINATESYSTEMS_H
