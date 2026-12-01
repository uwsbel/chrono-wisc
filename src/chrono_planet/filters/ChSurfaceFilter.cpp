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

#include <atomic>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

ChSurfaceFilter::~ChSurfaceFilter() = default;

std::uint64_t ChSurfaceFilter::NextVersion() {
    static std::atomic<std::uint64_t> counter{0};
    return ++counter;
}

void ChSurfaceFilter::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const int n = grid.n;
#pragma omp parallel for schedule(static) if (static_cast<size_t>(n) * n >= util::kParallelMinSamples)
    for (int j = 0; j < n; ++j) {
        const double lat = grid.lat0 + j * grid.step_lat;
        double* row = &heights[static_cast<size_t>(j) * n];
        for (int i = 0; i < n; ++i)
            row[i] = Apply(grid.lon0 + i * grid.step_lon, lat, grid.spacing, row[i]);
    }
}

}  // namespace planet
}  // namespace chrono
