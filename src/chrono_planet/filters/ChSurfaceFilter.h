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
// Base class for what changes the heights of a planet surface.
//
// =============================================================================

#ifndef CH_SURFACE_FILTER_H
#define CH_SURFACE_FILTER_H

#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A step in making the terrain: takes the heights computed so far and changes them. The module's own add craters,
/// rocks and roughness; derive from this class to add or reshape terrain in any other way:
/// \code
/// class Dunes : public ChSurfaceFilter {
///     void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override {
///         grid.ForEach([&](size_t k, double lon, double lat) { heights[k] += 5 * std::sin(1000 * lon); });
///     }
/// };
/// \endcode
/// The change must depend only on the point, the spacing and the incoming height, so that physics and rendering, which
/// evaluate the terrain apart, agree. A filter whose output changes while a simulation runs derives from ChDynamicFilter.
/// Filters are applied from several threads at once and must not throw.
class CH_PLANET_API ChSurfaceFilter {
  public:
    virtual ~ChSurfaceFilter() {}

    /// Change `heights` (m) in place, one per sample of the grid. Longitudes lie in [-180, 180). Detail smaller than a
    /// few times grid.spacing should fade out, or it aliases on distant ground.
    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const = 0;

    /// New height (m) of one point, as ApplyGrid.
    double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const {
        std::vector<double> heights(1, height);
        ApplyGrid(ChGeoGrid::Point(lon_deg, lat_deg, spacing_deg), heights);
        return heights[0];
    }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
