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
#include <stdexcept>
#include <string>

#include "chrono_planet/lod/ChScreenSpaceLod.h"
#include "chrono_planet/lod/LodChecks.h"

namespace chrono {
namespace planet {

ChScreenSpaceLod::ChScreenSpaceLod(double fov, int viewport_height, double max_pixels, double merge_ratio)
    : m_pixels_per_radian(PixelsPerRadian("ChScreenSpaceLod", fov, viewport_height, max_pixels, merge_ratio)), m_max_pixels(max_pixels), m_merge_ratio(merge_ratio) {}

double ChScreenSpaceLod::GetPixels(const ChLodTile& tile) const {
    // Nearer than a vertex spacing, the tile fills the view whatever its detail
    return m_pixels_per_radian * tile.spacing / std::max(tile.distance, 1e-3 * tile.spacing);
}

bool ChScreenSpaceLod::ShouldSplit(const ChLodTile& tile) const {
    return GetPixels(tile) > m_max_pixels;
}

bool ChScreenSpaceLod::ShouldMerge(const ChLodTile& tile) const {
    return GetPixels(tile) < m_max_pixels / m_merge_ratio;
}

}  // namespace planet
}  // namespace chrono
