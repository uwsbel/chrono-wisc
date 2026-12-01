// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: bgwitt
// =============================================================================

#include <algorithm>
#include <cmath>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/lod/ChLodCriterion.h"
#include "chrono_planet/lod/SphericalCoordinates.h"

namespace chrono {
namespace planet {

double ChLodTile::DistanceTo(const ChVector3d& point) const {
    return SphericalTraits::distanceToBounds(Spherical::Boundary{center_lon, center_lat, half_width, half_height}, point, min_elevation, max_elevation, body_radius);
}

bool ChLodTile::Overlaps(double min_lon, double min_lat, double max_lon, double max_lat) const {
    if (center_lat + half_height < min_lat || center_lat - half_height > max_lat)
        return false;
    // In longitude, compare centers the short way round
    const double width = min_lon <= max_lon ? max_lon - min_lon : max_lon + 360.0 - min_lon;
    const double between = std::abs(util::wrapLongitude(center_lon - (min_lon + 0.5 * width)));
    return between <= half_width + 0.5 * width;
}

}  // namespace planet
}  // namespace chrono
