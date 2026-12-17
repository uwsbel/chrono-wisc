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
// A TerrainGen terrain as the heights of a planet surface.
//
// =============================================================================

#ifndef CH_TERRAINGEN_SAMPLER_H
#define CH_TERRAINGEN_SAMPLER_H

#include <memory>
#include <string>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace terraingen {
class Terrain;
}

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A terrain made by TerrainGen (https://github.com/alexmaietta/terraingen), with all its layers, as the heights of a planet
/// surface. It must lie on a sphere of the body's radius. Leave out of the surface those of Chrono's own layers that would
/// double what the terrain already has.
///
/// With TerrainGen 0.3.0, the heights of a grid and of its single points differ by up to 3 cm on a terrain with craters, so a
/// drawn tile and a wheel on it agree to that only.
///
/// Available when Chrono::Planet is configured with CH_PLANET_ENABLE_TERRAINGEN.
class CH_PLANET_API ChTerrainGenSampler : public ChElevationSampler {
  public:
    /// The terrain a TerrainGen configuration file describes. Throws std::runtime_error, with TerrainGen's own message, if
    /// the file cannot be used.
    ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file);

    /// A terrain built in code. Throws std::invalid_argument if it is not on a sphere of the body's radius.
    ChTerrainGenSampler(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain);

    std::shared_ptr<const terraingen::Terrain> GetTerrain() const { return m_terrain; }

    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

  private:
    std::shared_ptr<const terraingen::Terrain> m_terrain;
    double m_meters_per_degree;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
