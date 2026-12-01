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

#include "chrono_planet/lod/ChDistanceLod.h"

namespace chrono {
namespace planet {

ChDistanceLod::ChDistanceLod(double tile_widths, double merge_ratio) : m_tile_widths(tile_widths), m_merge_ratio(merge_ratio) {
    if (!(tile_widths > 0) || !(merge_ratio >= 1))
        throw std::invalid_argument("ChDistanceLod: tile_widths must be positive and merge_ratio at least 1");
}

bool ChDistanceLod::ShouldSplit(const ChLodTile& tile) const {
    return tile.distance < m_tile_widths * tile.width;
}

bool ChDistanceLod::ShouldMerge(const ChLodTile& tile) const {
    return tile.distance > m_tile_widths * tile.width * m_merge_ratio;
}

}  // namespace planet
}  // namespace chrono
