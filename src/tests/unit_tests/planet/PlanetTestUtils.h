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
// What the unit tests of Chrono::Planet share.
//
// =============================================================================

#ifndef PLANET_TEST_UTILS_H
#define PLANET_TEST_UTILS_H

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>
#include <vector>

#include "chrono_planet/ChPlanetSurface.h"

// A smooth ball the size of the Moon.
inline chrono::planet::ChPlanetBody Ball() {
    return chrono::planet::ChPlanetBody("Ball", 1737400.0, 1.62);
}

// Elevation data that is a function of longitude and latitude, as fine as `resolution` (degrees).
class FunctionSampler : public chrono::planet::ChElevationSampler {
  public:
    FunctionSampler(std::function<double(double lon, double lat)> height, double resolution = 0) : m_height(std::move(height)), m_resolution(resolution) {}
    virtual void GetHeightGrid(const chrono::planet::ChGeoGrid& grid, std::vector<double>& heights) const override {
        grid.ForEach([&](size_t k, double lon, double lat) { heights[k] = m_height(lon, lat); });
    }
    virtual double GetResolution(double, double) const override { return m_resolution; }

  private:
    std::function<double(double, double)> m_height;
    double m_resolution;
};

// Largest difference between a grid evaluation and point evaluations of the same samples.
inline double GridPointDifference(const chrono::planet::ChPlanetSurface& surface, const chrono::planet::ChGeoGrid& grid) {
    std::vector<double> heights;
    surface.GetElevationGrid(grid, heights);
    double worst = 0;
    grid.ForEach([&](size_t k, double lon, double lat) { worst = std::max(worst, std::abs(heights[k] - surface.GetElevation(lon, lat, grid.spacing))); });
    return worst;
}

#endif
