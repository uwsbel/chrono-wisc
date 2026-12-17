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
//
// A picture of the ground from above, and where on the planet it lies.
//
// =============================================================================

#ifndef CH_GROUND_IMAGE_H
#define CH_GROUND_IMAGE_H

#include <string>

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// An image of the ground seen from above (aerial or orbital imagery) over a longitude/latitude rectangle, north up:
/// its left edge at min_lon, its top edge at max_lat, and its pixels evenly spaced in longitude and latitude. A
/// renderer drapes it over the terrain inside the rectangle; it has no part in the physics. A terrain file names
/// one under "Imagery" (see ChPlanetTerrainFile).
struct CH_PLANET_API ChGroundImage {
    std::string file;                    ///< image file (JPEG or PNG)
    double min_lon = 0, min_lat = 0;     ///< west and south edges (degrees)
    double max_lon = 0, max_lat = 0;     ///< east and north edges (degrees)

    /// True if there is no image.
    bool IsEmpty() const { return file.empty(); }
    /// True if a point lies in the rectangle.
    bool Contains(double lon_deg, double lat_deg) const { return lon_deg >= min_lon && lon_deg <= max_lon && lat_deg >= min_lat && lat_deg <= max_lat; }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
