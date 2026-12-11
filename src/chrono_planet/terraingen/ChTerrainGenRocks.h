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
// The boulders of a TerrainGen terrain as a rock field.
//
// =============================================================================

#ifndef CH_TERRAINGEN_ROCKS_H
#define CH_TERRAINGEN_ROCKS_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/procedural/ChRockField.h"

namespace terraingen {
class Terrain;
}

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The boulders a TerrainGen terrain places, as a ChRockField: code that turns rocks into bodies or drawings takes
/// them like those of the module's own ChRockLayer. TerrainGen draws its small boulders into the heights and gives
/// the larger ones as models of their own; by default only the latter are returned, since the others are already
/// in the ground.
///
/// It is not a filter, so it is not found on a surface: hand it to the code that wants the rocks.
/// Available when Chrono::Planet is configured with CH_PLANET_ENABLE_TERRAINGEN.
class CH_PLANET_API ChTerrainGenRocks : public ChRockField {
  public:
    /// The boulders of `terrain`, read at a sample spacing of `spacing` (m). `max_radius` (m) is the largest rock
    /// to expect, which callers pad their queries by. Throws std::invalid_argument on a null terrain or a spacing
    /// or radius that is not positive.
    ChTerrainGenRocks(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain, double spacing = 0.1, double max_radius = 5.0);

    /// Return every boulder (false), or only those TerrainGen gives as models of their own (true, the default).
    void SetModelsOnly(bool val) { m_models_only = val; }

    virtual std::vector<ChRockInstance> Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const override;
    virtual double GetMaxRadius() const override { return m_max_radius; }

  private:
    std::shared_ptr<const terraingen::Terrain> m_terrain;
    double m_meters_per_degree, m_spacing, m_max_radius;
    bool m_models_only = true;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
