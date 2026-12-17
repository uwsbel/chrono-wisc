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

#include "terraingen/terraingen.h"

#include "chrono_planet/terraingen/ChTerrainGenRocks.h"

namespace chrono {
namespace planet {

std::vector<ChRockInstance> ChTerrainGenRocks::Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const {
    std::vector<ChRockInstance> rocks;
    if (!(max_lon > min_lon) || !(max_lat > min_lat))
        return rocks;
    // A grid over the rectangle at the spacing asked, or coarser for a rectangle too large for that
    const double pixel = std::max(m_spacing / m_meters_per_degree, std::max(max_lon - min_lon, max_lat - min_lat) / 16384.0);
    terraingen::Bounds2d box;
    box.minX = min_lon;
    box.minY = min_lat;
    box.maxX = max_lon;
    box.maxY = max_lat;
    const terraingen::BoulderFeatures found = m_terrain->Boulders(terraingen::RasterGrid::Covering(box, pixel), m_spacing);
    for (size_t k = 0; k < found.boulders.Size(); ++k) {
        const terraingen::Boulder boulder = found.boulders.At(k);
        if (!boulder.model || 0.5 * boulder.diameter < min_radius || boulder.x < min_lon || boulder.x >= max_lon || boulder.y < min_lat || boulder.y >= max_lat)
            continue;
        ChRockInstance rock;
        rock.id = boulder.id;
        rock.lon = boulder.x;
        rock.lat = boulder.y;
        rock.radius = static_cast<float>(0.5 * boulder.diameter);
        rock.yaw = static_cast<float>(boulder.yaw);
        rock.tilt = static_cast<float>(boulder.tilt);
        rock.tilt_azimuth = static_cast<float>(boulder.tiltAzimuth);
        rock.bury_fraction = static_cast<float>(boulder.burial);
        rock.shape_index = static_cast<std::uint16_t>((boulder.id * 0x9E3779B97F4A7C15ull) >> 48);
        rocks.push_back(rock);
    }
    return rocks;
}

}  // namespace planet
}  // namespace chrono
