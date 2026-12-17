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
// The boulders of a TerrainGen terrain, as a rock field.
//
// =============================================================================

#ifndef CH_TERRAINGEN_ROCKS_H
#define CH_TERRAINGEN_ROCKS_H

#include <memory>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/procedural/ChRockField.h"

namespace terraingen {
class Terrain;
}

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The boulders that a TerrainGen terrain gives as models of their own, for ChRockBodies. The smaller ones are already drawn
/// into its heights. Available when Chrono::Planet is configured with CH_PLANET_ENABLE_TERRAINGEN.
class CH_PLANET_API ChTerrainGenRocks : public ChRockField {
  public:
    /// The boulders of `terrain`, read at a sample spacing of `spacing` (m), none larger than `max_radius` (m).
    ChTerrainGenRocks(const ChPlanetBody& body, std::shared_ptr<const terraingen::Terrain> terrain, double spacing = 0.1, double max_radius = 5.0)
        : m_terrain(std::move(terrain)), m_meters_per_degree(body.GetMetersPerDegree()), m_spacing(spacing), m_max_radius(max_radius) {}

    virtual std::vector<ChRockInstance> Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const override;
    virtual double GetMaxRadius() const override { return m_max_radius; }

  private:
    std::shared_ptr<const terraingen::Terrain> m_terrain;
    double m_meters_per_degree, m_spacing, m_max_radius;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
