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
// Regular longitude/latitude sampling grids and regions.
//
// =============================================================================

#ifndef CH_GEO_GRID_H
#define CH_GEO_GRID_H

#include <algorithm>
#include <cstddef>

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A regular grid of sample points, row-major with rows running north. Steps must be positive.
struct CH_PLANET_API ChGeoGrid {
    double lon0;      ///< longitude of sample (0, 0), degrees
    double lat0;      ///< latitude of sample (0, 0), degrees
    double step_lon;  ///< longitude step, degrees
    double step_lat;  ///< latitude step, degrees
    int nx;           ///< samples along a row
    int ny;           ///< rows
    /// Resolution the terrain is sampled at, in degrees: relief too small to show at this spacing fades out. It may
    /// differ from the steps, for example to match a coarser level of detail.
    double spacing;

    /// A grid of the one point.
    static ChGeoGrid Point(double lon, double lat, double spacing) { return {lon, lat, 1.0, 1.0, 1, 1, spacing}; }

    size_t GetNumSamples() const { return static_cast<size_t>(nx) * ny; }
    double GetLon(int i) const { return lon0 + i * step_lon; }
    double GetLat(int j) const { return lat0 + j * step_lat; }

    /// Call f(k, lon, lat) for every sample, k being its index in a row-major array.
    template <class F>
    void ForEach(F&& f) const {
        size_t k = 0;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                f(k++, GetLon(i), GetLat(j));
    }
};

/// A longitude/latitude rectangle (degrees), for example the part of a surface that changed.
/// Longitudes are not wrapped; a region that crosses the dateline is not supported.
struct CH_PLANET_API ChGeoRegion {
    double min_lon = 1e300, min_lat = 1e300, max_lon = -1e300, max_lat = -1e300;
    /// Coarsest sampling (degrees) at which the change is visible. Infinite by default.
    double max_spacing = 1e300;

    bool IsEmpty() const { return min_lon > max_lon || min_lat > max_lat; }

    /// Grow to include a point.
    void Include(double lon, double lat) {
        min_lon = std::min(min_lon, lon), max_lon = std::max(max_lon, lon);
        min_lat = std::min(min_lat, lat), max_lat = std::max(max_lat, lat);
    }

    /// Grow to include another region; the result is visible up to the larger of the two spacings.
    void Include(const ChGeoRegion& other) {
        if (other.IsEmpty())
            return;
        max_spacing = IsEmpty() ? other.max_spacing : std::max(max_spacing, other.max_spacing);
        Include(other.min_lon, other.min_lat);
        Include(other.max_lon, other.max_lat);
    }
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
