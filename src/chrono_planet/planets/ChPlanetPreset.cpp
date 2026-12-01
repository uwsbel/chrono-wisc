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

#include <fstream>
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

std::shared_ptr<ChFilterChain> ChPlanetPreset::CreateFilterChain() const {
    return chrono_types::make_shared<ChFilterChain>();
}

void ChPlanetPreset::AddDem(const ChDemEntry& entry) {
    for (auto& dem : m_dems) {
        if (dem.name == entry.name) {
            dem = entry;
            return;
        }
    }
    m_dems.push_back(entry);
}

const ChDemEntry& ChPlanetPreset::GetDem(const std::string& name) const {
    for (const auto& dem : m_dems) {
        if (dem.name == name)
            return dem;
    }
    throw std::invalid_argument("ChPlanetPreset: " + GetBody().GetName() + " has no elevation model named '" + name + "'");
}

ChGeoTiffSource ChPlanetPreset::GetDemSource(const std::string& name) const {
    const ChDemEntry& dem = GetDem(name);
    ChGeoTiffSource source;
    source.path = m_data_dir.empty() || m_data_dir.back() == '/' ? m_data_dir + dem.file : m_data_dir + "/" + dem.file;
    source.min_zoom = dem.min_zoom;
    source.max_zoom = dem.max_zoom;
    return source;
}

bool ChPlanetPreset::IsDemAvailable(const std::string& name) const {
    return std::ifstream(GetDemSource(name).path).good();
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(int zoom) const {
    auto surface = chrono_types::make_shared<ChPlanetSurface>(GetBody(), zoom);
    surface->SetFallback(CreateFallback());
    surface->SetFilterChain(CreateFilterChain());
    return surface;
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(const std::vector<std::string>& dems, int zoom) const {
    std::vector<ChGeoTiffSource> rasters;
    for (const auto& name : dems) {
        if (!IsDemAvailable(name))
            throw std::runtime_error("ChPlanetPreset: elevation model '" + name + "' (" + GetDem(name).description + ") not found at " + GetDemSource(name).path);
        rasters.push_back(GetDemSource(name));
    }
    return CreateSurface(rasters, zoom);
}

std::shared_ptr<ChPlanetSurface> ChPlanetPreset::CreateSurface(const std::vector<ChGeoTiffSource>& rasters, int zoom) const {
    auto surface = CreateSurface(zoom);
    if (!rasters.empty()) {
        auto stack = chrono_types::make_shared<ChGeoTiffStack>(surface->GetBody());
        for (const auto& raster : rasters)
            stack->AddSource(raster);
        surface->SetSampler(stack);
    }
    return surface;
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

std::vector<std::string> ChPlanetPreset::GetRegisteredNames() {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    std::vector<std::string> names;
    for (const auto& entry : registry.factories)
        names.push_back(entry.first);
    return names;
}

}  // namespace planet
}  // namespace chrono
