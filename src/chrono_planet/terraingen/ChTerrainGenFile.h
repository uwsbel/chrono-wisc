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
// TerrainGen terrains in planet terrain files.
//
// =============================================================================

#ifndef CH_TERRAINGEN_FILE_H
#define CH_TERRAINGEN_FILE_H

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Make TerrainGen terrains nameable in planet terrain files (ChPlanetTerrainFile): registers the sampler type
/// \code{.json}
///   "Sampler": {"Type": "TerrainGen", "Config": "site_terraingen.json", "Default Spacing": 1.0}
/// \endcode
/// whose "Config" is a TerrainGen configuration file, relative to the terrain file. Call once before reading such a
/// file; further calls do nothing. Available when Chrono::Planet is configured with CH_PLANET_ENABLE_TERRAINGEN.
CH_PLANET_API void RegisterTerrainGenTypes();

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
