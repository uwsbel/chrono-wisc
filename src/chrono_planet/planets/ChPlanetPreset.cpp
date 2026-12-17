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

#include <map>
#include <mutex>
#include <stdexcept>

#include "chrono/core/ChTypes.h"

#include "chrono_planet/planets/ChPlanetPreset.h"
#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/planets/mars/ChMars.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

namespace {

using Factory = std::function<std::shared_ptr<ChPlanetPreset>()>;

struct Registry {
    std::mutex mutex;
    std::map<std::string, Factory> factories;
};

// Built on first use, with the presets the module ships.
Registry& GetRegistry() {
    static Registry registry;
    static std::once_flag once;
    std::call_once(once, [] {
        registry.factories["Earth"] = [] { return chrono_types::make_shared<ChEarth>(); };
        registry.factories["Mars"] = [] { return chrono_types::make_shared<ChMars>(); };
        registry.factories["Moon"] = [] { return chrono_types::make_shared<ChMoon>(); };
    });
    return registry;
}

}  // namespace

ChPlanetPreset::~ChPlanetPreset() {}

std::shared_ptr<ChFilterChain> ChPlanetPreset::CreateFilterChain(std::shared_ptr<const ChElevationSampler>) const {
    return chrono_types::make_shared<ChFilterChain>();
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(int zoom) const {
    return CreateSurface(std::shared_ptr<ChElevationSampler>(), zoom);
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(std::shared_ptr<ChElevationSampler> data, int zoom) const {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(GetBody(), zoom);
    surface->SetSampler(data);
    surface->SetFallback(CreateFallback());
    surface->SetFilterChain(CreateFilterChain(data));
    return surface;
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(const std::vector<std::string>& dems, int zoom) const {
    std::vector<ChGeoTiffSource> rasters;
    for (const auto& name : dems)
        rasters.push_back(m_dems.Fetch(name));
    return CreateSurface(rasters, zoom);
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(const std::vector<ChGeoTiffSource>& rasters, int zoom) const {
    if (rasters.empty())
        return CreateSurface(zoom);
    auto stack = chrono_types::make_shared<ChGeoTiffStack>(GetBody());
    for (const auto& raster : rasters)
        stack->AddSource(raster);
    return CreateSurface(stack, zoom);
}

bool ChPlanetPreset::Register(const std::string& name, Factory create) {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    return registry.factories.emplace(name, std::move(create)).second;
}

std::shared_ptr<ChPlanetPreset> ChPlanetPreset::Create(const std::string& name) {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    const auto found = registry.factories.find(name);
    return found != registry.factories.end() ? found->second() : nullptr;
}

}  // namespace planet
}  // namespace chrono
