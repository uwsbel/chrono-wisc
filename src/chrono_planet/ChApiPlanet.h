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

#ifndef CH_API_PLANET_H
#define CH_API_PLANET_H

#include "chrono/ChVersion.h"
#include "chrono/core/ChPlatform.h"

// When compiling this library, remember to define CH_API_COMPILE_PLANET
// (so that the symbols with 'CH_PLANET_API' in front of them will be
// marked as exported). Otherwise, just do not define it if you
// link the library to your code, and the symbols will be imported.

#if defined(CH_API_COMPILE_PLANET)
    #define CH_PLANET_API ChApiEXPORT
#else
    #define CH_PLANET_API ChApiIMPORT
#endif

/**
    @defgroup planet_module PLANET module
    @brief Planetary terrain for any body, from elevation models and procedural relief

    A ChPlanetSurface is the terrain of a ChPlanetBody: the heights of an elevation sampler (usually a ChGeoTiffStack of
    rasters), changed by filters that add craters, rocks and roughness. ChMoon, ChMars and ChEarth make ready surfaces.
    Everything depends only on longitude, latitude and sampling spacing, so physics and rendering, which evaluate the
    terrain apart, ride one ground. ChPlanetQuadtree makes tiles of it for a moving viewpoint, and Chrono::Vehicle builds
    rigid, SCM and CRM terrains on it (see vehicle::PlanetTerrain, vehicle::PlanetSCMTerrain and vehicle::PlanetCRMWindow).

    For additional information, see:
    - the [reference manual](@ref manual_planet)
    - the [installation guide](@ref module_planet_installation)
    - the [tutorials](@ref tutorial_root)
*/

namespace chrono {

/// @addtogroup planet_module
/// @{

/// Namespace with classes for the PLANET module.
namespace planet {}

/// @}

}  // namespace chrono

#endif
