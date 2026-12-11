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
// A TerrainGen terrain as the elevation sampler of a planet surface.
//
// =============================================================================

#ifndef CH_TERRAINGEN_SAMPLER_H
#define CH_TERRAINGEN_SAMPLER_H

#include <memory>
#include <string>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace terraingen {
class Terrain;
}

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A terrain made by TerrainGen (https://github.com/alexmaietta/terraingen), as the heights of a planet surface:
/// its source and all its layers (craters, boulders drawn into the heights, dunes, strata and the rest) are the
/// ground, sampled at the spacing each query asks for. Physics and rendering on the surface then agree as they do
/// on any sampler, since TerrainGen gives a point the height of a grid cell centered there.
///
/// The terrain must lie on a sphere of the body's radius ("body": {"type": "sphere", "radius_m": ...} in a
/// TerrainGen configuration). Chrono's own filters still apply after it: add a ChDeformationFilter for ruts, and
/// leave out relief layers that would double what the terrain already has.
///
/// With TerrainGen 0.3.0, a grid of a terrain with craters and the points of that grid were found to differ: by up
/// to 9 mm on small grids and 3 cm on a quadtree's tiles (its source and boulders agree to single precision). A drawn
/// tile and a wheel on it agree to that, not to the bit as on the module's own layers.
/// Heights come back from TerrainGen in single precision: about a millimeter at 10 km of height. A grid as many
/// degrees wide as tall is sampled at the spacing Chrono asks for; one that is not, as the thin tiles a quadtree
/// makes toward the poles, at TerrainGen's own measure of its cells if that is coarser.
///
/// Available when Chrono::Planet is configured with CH_PLANET_ENABLE_TERRAINGEN.
class CH_PLANET_API ChTerrainGenSampler : public ChElevationSampler {
  public:
    /// The terrain a TerrainGen configuration file describes. `default_spacing` (m) is the spacing of point queries
    /// that ask for none. Throws std::runtime_error, with TerrainGen's own message, if the file cannot be used, and
    /// std::invalid_argument if its body is not a sphere of the Chrono body's radius.
    ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file, double default_spacing = 1.0);

    /// A terrain built in code. Throws std::invalid_argument as above, or if the terrain is null.
    ChTerrainGenSampler(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain, double default_spacing = 1.0);

    ~ChTerrainGenSampler();

    /// The TerrainGen terrain, for what this class does not wrap (its crater and boulder lists, its albedo).
    std::shared_ptr<const terraingen::Terrain> GetTerrain() const { return m_terrain; }

    virtual std::optional<double> GetHeight(double lon_deg, double lat_deg, double spacing_deg) const override;
    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

  private:
    std::shared_ptr<const terraingen::Terrain> m_terrain;
    double m_meters_per_degree;
    double m_default_spacing;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
