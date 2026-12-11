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

#include <stdexcept>

#include "chrono/core/ChTypes.h"

#include "chrono_planet/ChPlanetTerrainFile.h"
#include "chrono_planet/terraingen/ChTerrainGenFile.h"
#include "chrono_planet/terraingen/ChTerrainGenSampler.h"

namespace chrono {
namespace planet {

void RegisterTerrainGenTypes() {
    ChPlanetTerrainFactory::RegisterSampler("TerrainGen", [](const rapidjson::Value& entry, const ChPlanetTerrainFactory::Context& context) -> std::shared_ptr<ChElevationSampler> {
        ChPlanetTerrainFactory::CheckMembers(entry, "sampler \"TerrainGen\"", {"Config", "Default Spacing"});
        if (!entry.HasMember("Config") || !entry["Config"].IsString())
            throw std::invalid_argument("Planet terrain file: sampler \"TerrainGen\": \"Config\" must name a TerrainGen configuration file");
        double spacing = 1.0;
        if (entry.HasMember("Default Spacing")) {
            if (!entry["Default Spacing"].IsNumber())
                throw std::invalid_argument("Planet terrain file: sampler \"TerrainGen\": \"Default Spacing\" must be a number");
            spacing = entry["Default Spacing"].GetDouble();
        }
        return chrono_types::make_shared<ChTerrainGenSampler>(context.body, context.Resolve(entry["Config"].GetString()), spacing);
    });
}

}  // namespace planet
}  // namespace chrono
