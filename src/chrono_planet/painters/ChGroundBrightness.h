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
// Base class for how bright the ground is from place to place.
//
// =============================================================================

#ifndef CH_GROUND_BRIGHTNESS_H
#define CH_GROUND_BRIGHTNESS_H

#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGeoGrid.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Base class for how bright the ground is from place to place: the bright ejecta of a fresh crater, say. A renderer
/// multiplies the color that its painters give the ground with it. Painters decide a color at each vertex of a tile; this
/// is asked for as many places as the tile has pixels to show, so it carries what is too small for vertices.
class CH_PLANET_API ChGroundBrightness {
  public:
    virtual ~ChGroundBrightness() {}

    /// The brightness at each sample of a grid, row by row from the south: 1 leaves the ground as its painters have it,
    /// and values above 4 are drawn as 4. `grid.spacing` is how fine the ground is looked at: leave out what is smaller,
    /// or it flickers as the view moves. Called from several threads at once.
    virtual void GetBrightness(const ChGeoGrid& grid, std::vector<float>& brightness) const = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
