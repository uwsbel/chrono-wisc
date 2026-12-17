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
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Base class for filters whose output changes at run time, and that say what changed (see ChDeformationFilter).
/// Every other filter is taken to be fixed once the surface is in use: a surface evaluates everything before its first
/// dynamic filter once per tile and caches it, so a change re-runs only the dynamic filter and those after it, and a
/// ChPlanetQuadtree rebuilds the tiles a change touched. A filter that leaves the heights as they are but reports
/// changes has tiles painted again (see ChTilePainter), for a painter whose colors change at run time.
class CH_PLANET_API ChDynamicFilter : public ChSurfaceFilter {
  public:
    /// Grow `region` to include everything this filter changed after the version `since`, and return the version of
    /// its latest change (0 if it never changed).
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const = 0;

    /// How far this filter has the ground worn smooth at a longitude and latitude (degrees), from 0 (not at all, the
    /// default) to 1, as seen at a relief spacing (degrees). A renderer draws detail finer than the surface has; where
    /// the ground has been pressed or buried it should not.
    virtual double GetFlattening(double lon_deg, double lat_deg, double spacing_deg) const { return 0; }

    /// The dynamic filters among a filter and those it is built on (ChSurfaceFilter::GetChildren), which own them.
    static std::vector<const ChDynamicFilter*> FindAll(const ChSurfaceFilter& filter);

  protected:
    /// The version to give a new change: from a counter shared by all filters, so one number tracks a whole chain.
    /// Thread-safe; never returns 0.
    static std::uint64_t NextVersion();
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
