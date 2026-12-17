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

#ifndef CH_PLANET_TERRAIN_FILE_TYPES_H
#define CH_PLANET_TERRAIN_FILE_TYPES_H

// Internal. Not installed; use ChPlanetTerrainFactory instead.

#include <map>
#include <string>

#include "chrono_planet/terrain_file/ChPlanetTerrainFactory.h"

namespace chrono {
namespace planet {

// The types of the module that a terrain file can name.
std::map<std::string, ChPlanetTerrainFactory::SamplerCreator> GetModuleSamplers();
std::map<std::string, ChPlanetTerrainFactory::FilterCreator> GetModuleFilters();
std::map<std::string, ChPlanetTerrainFactory::DistributionCreator> GetModuleDistributions();

}  // namespace planet
}  // namespace chrono

#endif
