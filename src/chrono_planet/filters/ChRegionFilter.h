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
// A surface filter that applies another inside a longitude/latitude rectangle.
//
// =============================================================================

#ifndef CH_REGION_FILTER_H
#define CH_REGION_FILTER_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Apply another filter only inside a longitude/latitude rectangle, blending smoothly to the unfiltered
/// height over a feather band outside it. Use it to add site-specific detail, or to flatten a landing pad.
/// The rectangle may cross the dateline (min_lon > max_lon).
class CH_PLANET_API ChRegionFilter : public ChSurfaceFilter {
  public:
    ChRegionFilter(std::shared_ptr<ChSurfaceFilter> filter,
                   double min_lon,
                   double min_lat,
                   double max_lon,
                   double max_lat,
                   double feather_deg = 0);

    /// Weight of the inner filter at a point: 1 inside the rectangle, 0 beyond the feather band.
    double GetWeight(double lon_deg, double lat_deg) const;

    const std::shared_ptr<ChSurfaceFilter>& GetFilter() const { return m_filter; }

    virtual double Apply(double lon_deg, double lat_deg, double spacing_deg, double height) const override;
    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;
    virtual std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const override;
    virtual bool IsDynamic() const override { return m_filter->IsDynamic(); }
    virtual void GetChildren(std::vector<std::shared_ptr<ChSurfaceFilter>>& children) const override { children.push_back(m_filter); }

  private:
    std::shared_ptr<ChSurfaceFilter> m_filter;
    double m_center_lon, m_half_lon, m_min_lat, m_max_lat, m_feather;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
