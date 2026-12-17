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

#ifndef CH_PLANET_TERRAIN_FACTORY_H
#define CH_PLANET_TERRAIN_FACTORY_H

#include <functional>
#include <memory>
#include <string>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"
#include "chrono_planet/planets/ChPlanetPreset.h"
#include "chrono_planet/procedural/ChSizeFrequency.h"
#include "chrono_planet/samplers/ChElevationSampler.h"
#include "chrono_planet/terrain_file/ChTerrainFileEntry.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// What a terrain file (ChPlanetTerrainFile) can name as a "Type". Register a type of your own under a name, and files can
/// use it like the module's:
/// \code
/// ChPlanetTerrainFactory::RegisterFilter("Dunes", [](ChTerrainFileEntry& entry, const ChPlanetTerrainFactory::Context& context) {
///     return chrono_types::make_shared<MyDunes>(context.body, entry.Required<double>("Height"));
/// });
/// \endcode
/// A member of the entry that its creator does not ask for is reported as an error. Thread-safe. Register types before
/// reading files that need them.
class CH_PLANET_API ChPlanetTerrainFactory {
  public:
    /// What a creator is told besides its own entry of the file.
    struct Context {
        ChPlanetBody body;                                         ///< the planet
        std::shared_ptr<const ChPlanetPreset> preset;              ///< the preset the file names, or null
        std::string directory;                                     ///< the terrain file's directory, for relative paths
        std::shared_ptr<const ChElevationSampler> data = nullptr;  ///< for a filter: the file's sampler, or null

        /// A path of the file: as given if absolute, else under the terrain file's directory.
        std::string Resolve(const std::string& path) const;
    };

    using SamplerCreator = std::function<std::shared_ptr<ChElevationSampler>(ChTerrainFileEntry& entry, const Context& context)>;
    using FilterCreator = std::function<std::shared_ptr<ChSurfaceFilter>(ChTerrainFileEntry& entry, const Context& context)>;
    using DistributionCreator = std::function<std::shared_ptr<ChSizeFrequency>(ChTerrainFileEntry& entry, const Context& context)>;

    /// Register a type under the name files give as "Type". Returns false, changing nothing, if the name is taken.
    static bool RegisterSampler(const std::string& type, SamplerCreator create);
    static bool RegisterFilter(const std::string& type, FilterCreator create);
    static bool RegisterDistribution(const std::string& type, DistributionCreator create);

    /// Create what an entry describes, with the creator registered for its "Type". Throws std::invalid_argument if
    /// the entry has no "Type", none is registered under it, or the entry cannot be used.
    static std::shared_ptr<ChElevationSampler> CreateSampler(const rapidjson::Value& json, const Context& context);
    static std::shared_ptr<ChSurfaceFilter> CreateFilter(const rapidjson::Value& json, const Context& context);
    static std::shared_ptr<ChSizeFrequency> CreateDistribution(const rapidjson::Value& json, const Context& context);
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
