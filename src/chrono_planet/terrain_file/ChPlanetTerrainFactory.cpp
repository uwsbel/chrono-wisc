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

#include "chrono_planet/terrain_file/ChPlanetTerrainFactory.h"
#include "chrono_planet/terrain_file/TerrainFileTypes.h"

namespace chrono {
namespace planet {

namespace {

// The creators of one kind of thing, by the name of the type.
template <class Creator>
class Registry {
  public:
    // `kind` is what messages call a thing of this kind.
    Registry(const std::string& kind, std::map<std::string, Creator> creators) : m_kind(kind), m_creators(std::move(creators)) {}

    bool Register(const std::string& type, Creator create) {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_creators.emplace(type, std::move(create)).second;
    }

    auto Create(const rapidjson::Value& json, const ChPlanetTerrainFactory::Context& context) const {
        const std::string type = ChTerrainFileEntry(json, "a " + m_kind).Required<std::string>("Type");
        ChTerrainFileEntry entry(json, m_kind + " \"" + type + "\"");
        auto created = Find(entry, type)(entry, context);  // not under the lock: it may create what it is made of
        entry.Finish();
        return created;
    }

  private:
    Creator Find(const ChTerrainFileEntry& entry, const std::string& type) const {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto found = m_creators.find(type);
        if (found != m_creators.end())
            return found->second;
        std::string known;
        for (const auto& creator : m_creators)
            known += (known.empty() ? "" : ", ") + creator.first;
        entry.Fail("no such type is registered (known: " + known + ")");
    }

    std::string m_kind;
    mutable std::mutex m_mutex;
    std::map<std::string, Creator> m_creators;
};

// Built on first use, with the module's own types.
Registry<ChPlanetTerrainFactory::SamplerCreator>& Samplers() {
    static Registry<ChPlanetTerrainFactory::SamplerCreator> registry("sampler", GetModuleSamplers());
    return registry;
}

Registry<ChPlanetTerrainFactory::FilterCreator>& Filters() {
    static Registry<ChPlanetTerrainFactory::FilterCreator> registry("filter", GetModuleFilters());
    return registry;
}

Registry<ChPlanetTerrainFactory::DistributionCreator>& Distributions() {
    static Registry<ChPlanetTerrainFactory::DistributionCreator> registry("distribution", GetModuleDistributions());
    return registry;
}

// Whether a path is absolute by the rules of POSIX or of Windows, whichever platform this runs on.
bool IsAbsolutePath(const std::string& path) {
    return !path.empty() && (path[0] == '/' || path[0] == '\\' || (path.size() > 1 && path[1] == ':'));
}

}  // namespace

std::string ChPlanetTerrainFactory::Context::Resolve(const std::string& path) const {
    return IsAbsolutePath(path) || directory.empty() ? path : directory + "/" + path;
}

bool ChPlanetTerrainFactory::RegisterSampler(const std::string& type, SamplerCreator create) {
    return Samplers().Register(type, std::move(create));
}

bool ChPlanetTerrainFactory::RegisterFilter(const std::string& type, FilterCreator create) {
    return Filters().Register(type, std::move(create));
}

bool ChPlanetTerrainFactory::RegisterDistribution(const std::string& type, DistributionCreator create) {
    return Distributions().Register(type, std::move(create));
}

std::shared_ptr<ChElevationSampler> ChPlanetTerrainFactory::CreateSampler(const rapidjson::Value& json, const Context& context) {
    return Samplers().Create(json, context);
}

std::shared_ptr<ChSurfaceFilter> ChPlanetTerrainFactory::CreateFilter(const rapidjson::Value& json, const Context& context) {
    return Filters().Create(json, context);
}

std::shared_ptr<ChSizeFrequency> ChPlanetTerrainFactory::CreateDistribution(const rapidjson::Value& json, const Context& context) {
    return Distributions().Create(json, context);
}

}  // namespace planet
}  // namespace chrono
