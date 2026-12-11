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
#include <stdexcept>

#include "terraingen/terraingen.h"

#include "chrono_planet/terraingen/ChTerrainGenRocks.h"

namespace chrono {
namespace planet {

ChTerrainGenRocks::ChTerrainGenRocks(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain, double spacing, double max_radius)
    : m_terrain(std::move(terrain)), m_meters_per_degree(body.GetMetersPerDegree()), m_spacing(spacing), m_max_radius(max_radius) {
    if (!m_terrain || !(spacing > 0) || !(max_radius > 0))
        throw std::invalid_argument("ChTerrainGenRocks: needs a terrain, and a positive spacing and max_radius");
}

std::vector<ChRockInstance> ChTerrainGenRocks::Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const {
    std::vector<ChRockInstance> out;
    if (!(max_lon > min_lon) || !(max_lat > min_lat))
        return out;
    // A grid over the rectangle at the spacing asked, or coarser for a rectangle too large for that
    const double extent = std::max(max_lon - min_lon, max_lat - min_lat);
    const double pixel = std::max(m_spacing / m_meters_per_degree, extent / 16384.0);
    terraingen::Bounds2d box;
    box.minX = min_lon;
    box.minY = min_lat;
    box.maxX = max_lon;
    box.maxY = max_lat;
    const terraingen::BoulderFeatures found = m_terrain->Boulders(terraingen::RasterGrid::Covering(box, pixel), m_spacing);
    for (size_t k = 0; k < found.boulders.Size(); ++k) {
        const terraingen::Boulder boulder = found.boulders.At(k);
        if ((m_models_only && !boulder.model) || 0.5 * boulder.diameter < min_radius)
            continue;
        // Half-open on the max edges, as every rock field
        if (boulder.x < min_lon || boulder.x >= max_lon || boulder.y < min_lat || boulder.y >= max_lat)
            continue;
        ChRockInstance rock;
        rock.id = boulder.id;
        rock.lonDeg = boulder.x;
        rock.latDeg = boulder.y;
        rock.radiusM = static_cast<float>(0.5 * boulder.diameter);
        rock.yawRad = static_cast<float>(boulder.yaw);
        rock.tiltRad = static_cast<float>(boulder.tilt);
        rock.tiltAzRad = static_cast<float>(boulder.tiltAzimuth);
        rock.buryFrac = static_cast<float>(boulder.burial);
        rock.meshId = static_cast<std::uint16_t>((boulder.id * 0x9E3779B97F4A7C15ull) >> 48);
        out.push_back(rock);
    }
    return out;
}

}  // namespace planet
}  // namespace chrono
