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
#include <utility>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/procedural/ChBaseReliefLayer.h"
#include "chrono_planet/core/Perlin.h"

namespace chrono {
namespace planet {

ChBaseReliefLayer::ChBaseReliefLayer(const Params& params, std::shared_ptr<const ChElevationSampler> data) : m_params(params), m_data(std::move(data)) {}

double ChBaseReliefLayer::ShareMissing(double resolution_deg) const {
    return field::shareMissing(util::rad2deg(1.0 / m_params.frequency), resolution_deg);  // a rise or a dip is about a cell across
}

double ChBaseReliefLayer::GetHeight(double lon_deg, double lat_deg, double) const {
    const double share = m_data ? ShareMissing(m_data->GetResolution(lon_deg, lat_deg)) : 1.0;
    if (share <= 0.0)
        return 0.0;
    const float noise = Perlin::onSphere(util::dirFromLonLat(lon_deg, lat_deg), static_cast<float>(m_params.frequency));
    return m_params.amplitude * share * noise;
}

void ChBaseReliefLayer::AddToGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const int n = grid.n;
    std::vector<double> shares;
    if (m_data) {
        m_data->GetResolutionGrid(grid, shares);
        for (double& share : shares)
            share = ShareMissing(share);
        if (std::all_of(shares.begin(), shares.end(), [](double share) { return share <= 0.0; }))
            return;
    }
    const float frequency = static_cast<float>(m_params.frequency);
    std::vector<double> cosLon(n), sinLon(n);
    for (int i = 0; i < n; ++i) {
        const double lam = util::deg2rad(util::wrapLongitude(grid.lon0 + i * grid.step_lon));
        cosLon[i] = std::cos(lam);
        sinLon[i] = std::sin(lam);
    }
    // Rows are independent. Each thread keeps its own row scratch.
#pragma omp parallel if (static_cast<size_t>(n) * n >= util::kParallelMinSamples)
    {
        std::vector<ChVector3d> dirs(n);
        std::vector<float> noise(n), scratch;
#pragma omp for schedule(static)
        for (int j = 0; j < n; ++j) {
            const double phi = util::deg2rad(grid.lat0 + j * grid.step_lat);
            const double cp = std::cos(phi), sp = std::sin(phi);
            for (int i = 0; i < n; ++i) {
                dirs[i] = {cp * cosLon[i], cp * sinLon[i], sp};  // == dirFromLonLat(lon_i, lat_j)
            }
            Perlin::writeSphereNoiseRow(dirs.data(), n, frequency, noise.data(), scratch);
            double* row = &heights[static_cast<size_t>(j) * n];
            for (int i = 0; i < n; ++i) {
                row[i] += m_params.amplitude * (m_data ? shares[static_cast<size_t>(j) * n + i] : 1.0) * noise[i];
            }
        }
    }
}

}  // namespace planet
}  // namespace chrono
