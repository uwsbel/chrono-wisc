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
// Elevation samplers: anything that answers height above the reference sphere
// at a longitude, latitude and level of detail.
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

/// Base class for elevation samplers: heights in meters above the body's reference sphere.
/// A source may cover only part of the planet; where it has no data it answers NaN (kNoData), and the surface
/// consults its fallback there. Implementations must be safe to query from several threads at once.
/// The GeoTIFF stack (ChGeoTiffStack) is the usual implementation; derive from this class to plug in
/// other formats, analytic terrain, or test data.
class CH_PLANET_API ChElevationSampler {
  public:
    /// The height of a point the source has no data for: NaN. Test for it with std::isnan.
    static constexpr double kNoData = std::numeric_limits<double>::quiet_NaN();

    virtual ~ChElevationSampler();

    /// Height (m) at a longitude and latitude (degrees), as sampled every `spacing_deg` (an angle on the body, in
    /// degrees): a source that holds the ground at several resolutions answers with the one that suits, and one
    /// that does not ignores it. Zero or less asks for the finest it has. Return kNoData where the source has no data.
    /// A sampler knows nothing of quadtree levels: the same spacing gives the same height to physics and to a
    /// renderer, whatever asked.
    virtual double GetHeight(double lon_deg, double lat_deg, double spacing_deg) const = 0;

    /// Heights over a grid (n x n, row-major) sampled at grid.spacing, kNoData where the source has no data. The grid's
    /// longitudes are not wrapped. The default calls GetHeight per sample; override it when grid evaluation is cheaper.
    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const;

    /// How fine the source's ground is at a longitude and latitude (degrees): the spacing of samples that would hold
    /// all it shows there, an angle in degrees, whatever spacing it is then asked at. Relief layers given the source
    /// (ChCraterLayer, ChBaseReliefLayer) add only what is too small for it to show. Infinite where the source has no
    /// data or makes no claim, and everywhere by default: the layers then add all they have.
    virtual double GetResolution(double lon_deg, double lat_deg) const { return std::numeric_limits<double>::infinity(); }

    /// GetResolution over a grid (n x n, row-major). The default calls it per sample; override it when grid evaluation
    /// is cheaper.
    virtual void GetResolutionGrid(const ChGeoGrid& grid, std::vector<double>& resolutions) const;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
