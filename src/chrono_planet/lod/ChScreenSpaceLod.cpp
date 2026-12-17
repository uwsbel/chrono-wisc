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

#include "chrono_planet/lod/ChScreenSpaceLod.h"

namespace chrono {
namespace planet {

ChScreenSpaceLod::ChScreenSpaceLod(double max_pixels, double merge_ratio) : m_max_pixels(max_pixels), m_merge_ratio(merge_ratio) {
    if (!(max_pixels > 0) || !(merge_ratio >= 1))
        throw std::invalid_argument("ChScreenSpaceLod: needs a positive max_pixels and a merge_ratio of at least 1");
}

double ChScreenSpaceLod::GetPixels(const ChLodTile& tile) const {
    // Nearer than a vertex spacing, the tile fills the view whatever its detail
    return tile.pixels_per_radian * tile.spacing / std::max(tile.distance, 1e-3 * tile.spacing);
}

bool ChScreenSpaceLod::ShouldSplit(const ChLodTile& tile) const {
    return GetPixels(tile) > m_max_pixels;
}

bool ChScreenSpaceLod::ShouldMerge(const ChLodTile& tile) const {
    return GetPixels(tile) < m_max_pixels / m_merge_ratio;
}

double ChScreenSpaceLod::GetSplitDistance(const ChLodTile& tile) const {
    return tile.pixels_per_radian * tile.spacing / m_max_pixels;
}

}  // namespace planet
}  // namespace chrono
