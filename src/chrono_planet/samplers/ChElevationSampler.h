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
//
// Base class for sources of elevation data.
//
// =============================================================================

#ifndef CH_ELEVATION_SAMPLER_H
#define CH_ELEVATION_SAMPLER_H

#include <limits>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A source of heights, in meters above the body's reference sphere. ChGeoTiffStack reads them from rasters; derive
/// from this class for other formats, analytic terrain or test data. It is queried from several threads at once.
class CH_PLANET_API ChElevationSampler {
  public:
    /// The height where a source has no data: NaN. Test for it with std::isnan.
    static constexpr double kNoData = std::numeric_limits<double>::quiet_NaN();

    virtual ~ChElevationSampler() {}

    /// Set `heights`, which has one element per sample of the grid, as sampled every grid.spacing degrees, and to kNoData
    /// where there is no data. Longitudes lie in [-180, 180).
    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const = 0;

    /// The spacing of samples (degrees) that would show all the source knows of the ground at a point. Craters large
    /// enough to show at that spacing are left to the source (see ChCraterLayer). Infinite by default, and where there is
    /// no data: every crater is then added.
    virtual double GetResolution(double lon_deg, double lat_deg) const { return std::numeric_limits<double>::infinity(); }

    /// Height (m) of one point, as GetHeightGrid.
    double GetHeight(double lon_deg, double lat_deg, double spacing_deg) const {
        std::vector<double> height(1);
        GetHeightGrid(ChGeoGrid::Point(lon_deg, lat_deg, spacing_deg), height);
        return height[0];
    }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
