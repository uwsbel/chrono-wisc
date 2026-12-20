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
// The shadows terrain casts on a tile.
//
// =============================================================================

#ifndef CH_TILE_SUNLIGHT_H
#define CH_TILE_SUNLIGHT_H

#include <memory>
#include <vector>

#include "chrono/core/ChVector3.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/ChPlanetSurface.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// How much of the Sun's disk the ground sees over the terrain around it, and over the curve of the body, which puts the
/// night side in the dark. The line to the Sun is followed over the surface without its dynamic filters, in steps and
/// over heights that grow coarser with the distance. The far ones are kept for other grids nearby, so use one object for
/// many; several threads may.
///
/// The terrain next to a sample shades it most, so its heights are wanted as fine as the samples are, also past the last
/// of them toward the Sun: two grids side by side then find the same shadows where they meet.
/// \code
/// const ChGeoGrid grid = ChTileSunlight::GetHeightGrid(samples, to_sun);
/// std::vector<double> heights;
/// surface->GetStaticElevationGrid(grid, heights);
/// const std::vector<float> shares = sunlight.GetShares(samples, heights, to_sun);
/// \endcode
class CH_PLANET_API ChTileSunlight {
  public:
    /// Samples that the heights go on for toward the Sun, past those whose share of it is wanted.
    static constexpr int kSunwardSamples = 12;

    ChTileSunlight(std::shared_ptr<const ChPlanetSurface> surface);
    ~ChTileSunlight();

    /// The grid of heights that GetShares needs for a square grid of samples: with one sample more on every side, and
    /// kSunwardSamples more toward the Sun. `to_sun` is the planet-centered unit vector toward the Sun.
    static ChGeoGrid GetHeightGrid(const ChGeoGrid& samples, const ChVector3d& to_sun);

    /// The share of the Sun seen, from 0 to 1, at the samples of a square grid, in their order. `heights` are those of the
    /// surface over GetHeightGrid(samples, to_sun) (m, see ChPlanetSurface::GetStaticElevationGrid).
    std::vector<float> GetShares(const ChGeoGrid& samples, const std::vector<double>& heights, const ChVector3d& to_sun) const;

    /// How high the shadow of the terrain reaches over a place on the ground.
    struct ShadowTop {
        float height;  ///< over the ground, where half the Sun's disk shows (m): below the ground where that is in the light
        float blur;    ///< the Sun goes from hidden to whole from this much lower to this much higher (m)
    };

    /// The tops of the terrain's shadow over the samples of a square grid, in their order, for what stands on the ground or
    /// passes over it: a point sees as much of the Sun as its height over the ground tells against them. They are told up
    /// to 1 km from the ground. `heights` are as for GetShares. It takes a few times as long.
    std::vector<ShadowTop> GetShadowTops(const ChGeoGrid& samples, const std::vector<double>& heights, const ChVector3d& to_sun) const;

  private:
    class SharedHeights;

    /// Call `visit` for each sample of a square grid that is not on the night side, with its index and what decides how
    /// much of the Sun it sees.
    template <class Visit>
    void VisitSamples(const ChGeoGrid& samples, const std::vector<double>& heights, const ChVector3d& to_sun, Visit&& visit) const;

    std::shared_ptr<const ChPlanetSurface> m_surface;
    std::unique_ptr<SharedHeights> m_shared;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
