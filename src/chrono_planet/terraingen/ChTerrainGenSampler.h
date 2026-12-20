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

    /// The layers of a TerrainGen configuration file on heights that Chrono has, such as a stack of elevation models
    /// (ChGeoTiffStack), in place of a source of the file's own, which it must then not name. The layers take `data` for
    /// measured ground: of their craters, they leave out those that it shows already (ChElevationSampler::GetResolution).
    /// Throws as the constructor above does.
    ChTerrainGenSampler(const ChPlanetBody& body, const std::string& config_file, std::shared_ptr<const ChElevationSampler> data);

    /// A terrain built in code. Throws std::invalid_argument if it is not on a sphere of the body's radius.
    ChTerrainGenSampler(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain);

    std::shared_ptr<const terraingen::Terrain> GetTerrain() const { return m_terrain; }

    /// Work out grids on a graphics card, if TerrainGen finds one it can use, and on the processor if not (default:
    /// false, on the processor). Large grids, as tiles ask for, then take a fifth to a tenth of the time. Heights
    /// differ from those of the processor in the last digits of a float. Single points are always the processor's.
    void SetUseGpu(bool val) { m_use_gpu = val; }

    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

  private:
    std::shared_ptr<const terraingen::Terrain> m_terrain;
    // The terrain under its last layers, if those are boulders, and the sample spacing (m) from which no boulder of
    // theirs shows in the heights: 0 if all are models. TerrainGen 0.3.0 goes through the boulders all the same, which
    // takes milliseconds for a point and seconds, or throws, for a grid that is kilometers wide.
    std::shared_ptr<const terraingen::Terrain> m_bare;
    double m_bare_spacing;
    double m_meters_per_degree;
    bool m_use_gpu = false;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
