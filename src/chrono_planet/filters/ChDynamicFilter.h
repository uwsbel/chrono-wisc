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
// Base class for surface filters whose output changes while a simulation runs.
//
// =============================================================================

#ifndef CH_DYNAMIC_FILTER_H
#define CH_DYNAMIC_FILTER_H

#include <cstdint>

#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Base class for filters whose output changes at run time and that say what changed (see ChDeformationFilter).
/// ChPlanetQuadtree rebuilds the tiles a change touched. It caches the terrain up to the surface's first dynamic filter, so
/// a change runs again only that filter and those after it.
class CH_PLANET_API ChDynamicFilter : public ChSurfaceFilter {
  public:
    /// Grow `region` to include everything this filter changed after the version `since`, and return the version of
    /// its latest change (0 if it never changed).
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const = 0;

    /// How far the ground is worn smooth at a point, from 0 (not at all, the default) to 1. A renderer fades out the
    /// detail it draws there beyond what the surface has.
    virtual double GetFlattening(double lon_deg, double lat_deg, double spacing_deg) const { return 0; }

  protected:
    /// The version to give a new change, from a counter shared by all filters. Thread-safe; never returns 0.
    static std::uint64_t NextVersion();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
