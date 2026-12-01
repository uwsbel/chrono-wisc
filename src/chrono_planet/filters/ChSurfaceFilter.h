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
// Surface filters: height transforms applied in order after the samplers, and
// chains of them.
//
// =============================================================================

#ifndef CH_SURFACE_FILTER_H
#define CH_SURFACE_FILTER_H

#include <cstdint>
#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Base class for surface filters. A filter maps the height computed so far at a point to a new height.
/// A surface runs its samplers, then passes the result through its filter chain. Procedural relief
/// (craters, rocks, roughness) is one kind of filter, see ChReliefLayer; others reshape the terrain.
///
/// Filters must be deterministic and thread-safe, and see only the point, the relief spacing and the
/// incoming height, so that physics and rendering, which evaluate the chain independently, agree.
/// `spacing_deg` is the angular resolution being sampled: filters that add detail should fade out
/// features smaller than a few spacings.
class CH_PLANET_API ChSurfaceFilter {
  public:
    virtual ~ChSurfaceFilter();

    /// New height (m) at a longitude and latitude (degrees) given the incoming height.
    /// The longitude is wrapped to [-180, 180).
    virtual double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const = 0;

    /// Apply the filter in place to an n x n row-major grid of heights, at grid.spacing.
    /// The grid never crosses the dateline; its lon0 is wrapped to [-180, 180). The result must match
    /// Apply at every sample to within rounding. The default calls Apply per sample; override it when a
    /// grid pass is cheaper.
    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const;

    /// Change tracking, for filters whose output varies at run time (see ChDeformationFilter).
    /// Grow `region` to include everything this filter changed after `since`, and return the version of
    /// its latest change (0 if it never changed). Versions come from NextVersion(), a counter shared by all
    /// filters, so one number tracks a whole chain. Static filters, the default, never change.
    /// Consumers such as ChPlanetQuadtree poll this to rebuild what a change touched.
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const { return 0; }

    /// The next change version, for GetChanges implementations. Thread-safe; never returns 0.
    static std::uint64_t NextVersion();

    /// For a filter built on other filters: add those to `children`. A search for a filter of some type
    /// (ChPlanetSurface::FindFilter) looks through them. Default: none.
    virtual void GetChildren(std::vector<std::shared_ptr<ChSurfaceFilter>>& children) const {}

    /// The filters whose application, one after the other, equals this filter's. Default: this filter itself. A
    /// filter that only applies others in sequence, as ChFilterChain does, lists them instead, so that a surface can
    /// cache everything before the first dynamic one.
    virtual void Flatten(std::vector<const ChSurfaceFilter*>& out) const { out.push_back(this); }

    /// `filter` if it is of type T, else the first filter of that type among those it is built on, searched
    /// depth-first, or null.
    template <class T>
    static std::shared_ptr<T> FindIn(const std::shared_ptr<ChSurfaceFilter>& filter) {
        if (!filter)
            return nullptr;
        if (auto typed = std::dynamic_pointer_cast<T>(filter))
            return typed;
        std::vector<std::shared_ptr<ChSurfaceFilter>> children;
        filter->GetChildren(children);
        for (const auto& child : children)
            if (auto found = FindIn<T>(child))
                return found;
        return nullptr;
    }

    /// True for filters whose output changes at run time. A surface evaluates everything before its first
    /// dynamic filter once per tile and caches it, so a change re-runs only the dynamic filter and those
    /// after it. Filters that override GetChanges should return true.
    virtual bool IsDynamic() const { return false; }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
