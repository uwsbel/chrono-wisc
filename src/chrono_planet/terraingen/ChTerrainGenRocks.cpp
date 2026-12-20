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

#include "terraingen/terraingen.h"

#include "chrono/utils/ChConstants.h"

#include "chrono_planet/core/ParallelFor.h"
#include "chrono_planet/terraingen/ChTerrainGenRocks.h"

namespace chrono {
namespace planet {

namespace {

// The side (m) of the squares that a query is cut into, each listed on a thread of its own.
const double kQueryCell = 100.0;

}  // namespace

std::vector<ChRockInstance> ChTerrainGenRocks::Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const {
    std::vector<ChRockInstance> rocks;
    if (!(max_lon > min_lon) || !(max_lat > min_lat))
        return rocks;

    // TerrainGen lists every boulder of a rectangle on one thread, whatever the size asked, which takes seconds for a
    // few hundred meters. A boulder does not depend on the rectangle asked, so cells give the same boulders.
    const double mid_lat = 0.5 * (min_lat + max_lat);
    const double cos_lat = std::max(std::cos(mid_lat * CH_DEG_TO_RAD), 1e-6);
    const int columns = std::clamp(static_cast<int>(std::ceil((max_lon - min_lon) * m_meters_per_degree * cos_lat / kQueryCell)), 1, 64);
    const int rows = std::clamp(static_cast<int>(std::ceil((max_lat - min_lat) * m_meters_per_degree / kQueryCell)), 1, 64);
    std::vector<std::vector<ChRockInstance>> cells(static_cast<size_t>(columns) * rows);
    ParallelFor(columns * rows, [&](int k) {
        const int column = k % columns, row = k / columns;
        // (the last cell ends at the rectangle's own bound)
        const double lon0 = min_lon + (max_lon - min_lon) * column / columns, lon1 = column + 1 == columns ? max_lon : min_lon + (max_lon - min_lon) * (column + 1) / columns;
        const double lat0 = min_lat + (max_lat - min_lat) * row / rows, lat1 = row + 1 == rows ? max_lat : min_lat + (max_lat - min_lat) * (row + 1) / rows;
        // A grid over the cell at the spacing asked, or coarser for a cell too large for that
        const double pixel = std::max(m_spacing / m_meters_per_degree, std::max(lon1 - lon0, lat1 - lat0) / 16384.0);
        terraingen::Bounds2d box;
        box.minX = lon0;
        box.minY = lat0;
        box.maxX = lon1;
        box.maxY = lat1;
        const terraingen::BoulderFeatures found = m_terrain->Boulders(terraingen::RasterGrid::Covering(box, pixel), m_spacing);
        for (size_t n = 0; n < found.boulders.Size(); ++n) {
            const terraingen::Boulder boulder = found.boulders.At(n);
            if (!boulder.model || 0.5 * boulder.diameter < min_radius || boulder.x < lon0 || boulder.x >= lon1 || boulder.y < lat0 || boulder.y >= lat1)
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
            cells[k].push_back(rock);
        }
    });
    for (const auto& cell : cells)
        rocks.insert(rocks.end(), cell.begin(), cell.end());
    return rocks;
}

}  // namespace planet
}  // namespace chrono
