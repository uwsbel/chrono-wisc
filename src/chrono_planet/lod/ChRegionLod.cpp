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

#include <stdexcept>

#include "chrono_planet/lod/ChRegionLod.h"

namespace chrono {
namespace planet {

ChRegionLod::ChRegionLod(double min_lon, double min_lat, double max_lon, double max_lat, int level)
    : m_min_lon(min_lon), m_min_lat(min_lat), m_max_lon(max_lon), m_max_lat(max_lat), m_level(level) {
    if (!(min_lat <= max_lat) || level < 0)
        throw std::invalid_argument("ChRegionLod: min_lat must not exceed max_lat, and the level not be negative");
}

bool ChRegionLod::ShouldSplit(const ChLodTile& tile) const {
    return tile.level < m_level && tile.Overlaps(m_min_lon, m_min_lat, m_max_lon, m_max_lat);
}

}  // namespace planet
}  // namespace chrono
