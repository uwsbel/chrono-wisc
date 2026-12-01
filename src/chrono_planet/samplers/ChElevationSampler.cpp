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

#include <cmath>
#include <limits>

#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

namespace {
constexpr double kNoData = std::numeric_limits<double>::quiet_NaN();
}

ChElevationSampler::~ChElevationSampler() = default;

void ChElevationSampler::GetHeightGrid(const ChGeoGrid& grid, int zoom, std::vector<double>& heights) const {
    const int n = grid.n;
    heights.resize(static_cast<size_t>(n) * n);
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i)
            heights[static_cast<size_t>(j) * n + i] =
                GetHeight(grid.lon0 + i * grid.step_lon, grid.lat0 + j * grid.step_lat, zoom).value_or(kNoData);
}

}  // namespace planet
}  // namespace chrono
