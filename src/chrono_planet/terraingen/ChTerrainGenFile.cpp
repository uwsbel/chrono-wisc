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

#include "chrono/core/ChTypes.h"

#include "chrono_planet/terrain_file/ChPlanetTerrainFactory.h"
#include "chrono_planet/terraingen/ChTerrainGenFile.h"
#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

namespace chrono {
namespace planet {

void RegisterTerrainGenTypes() {
    ChPlanetTerrainFactory::RegisterSampler("TerrainGen", [](ChTerrainFileEntry& entry, const ChPlanetTerrainFactory::Context& context) {
        const std::string config = context.Resolve(entry.Required<std::string>("Config"));
        double spacing = 1.0;
        entry.Optional("Default Spacing", spacing);
        return chrono_types::make_shared<ChTerrainGenSampler>(context.body, config, spacing);
    });
}

}  // namespace planet
}  // namespace chrono
