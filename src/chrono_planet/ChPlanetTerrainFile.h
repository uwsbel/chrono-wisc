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
// Terrains described in JSON files, and the registry of what a file can name.
//
// =============================================================================

#ifndef CH_PLANET_TERRAIN_FILE_H
#define CH_PLANET_TERRAIN_FILE_H

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "chrono_thirdparty/rapidjson/document.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGroundImage.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/planets/ChPlanetPreset.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Read a surface from a JSON terrain file. A file names a preset planet or gives a body, and then what the surface
/// is made of. Every entry but the planet is optional:
/// \code{.json}
/// {
///   "Preset": "Moon",                          // or "Body": {"Name": "Vesta", "Radius": 262700, "Gravity": 0.25}
///   "Zoom": 15,                                // level of detail of physics queries
///   "Root Tile Size": 15,                      // degrees
///   "Sampler": {"Type": "Rasters", "Sources": [{"Dem": "global_low_res"}, {"File": "site.tif", "Overlay": true}]},
///   "Fallback": {"Type": "Noise", "Amplitude": 1, "Frequency": 0.1},
///   "Filters": [{"Type": "Preset"}, {"Type": "Scale", "Scale": 2}]
/// }
/// \endcode
/// With a preset, "Fallback" and "Filters" default to the preset's own; giving "Filters" replaces its chain, and
/// {"Type": "Preset"} in the list puts the chain back at that place. File paths are relative to the terrain file.
///
/// The types a file can name are those registered with ChPlanetTerrainFactory. The module registers:
/// - samplers: "Rasters" (a ChGeoTiffStack), "Noise", "Constant", "Chain";
/// - filters: "Preset", "Chain", "Base Relief", "Craters", "Rocks", "Roughness", "Scale", "Clamp", "Region".
/// A source of "Rasters" is a base raster unless it has "Overlay": true. "Craters" takes "Densities" or a
/// "Distribution": {"Type": "Power Law", "Coefficient", "Slope"}, {"Type": "Neukum", "Age"} (Gyr) or
/// {"Type": "Minimum", "Distributions": [two of them]}.
/// Each reads the parameters of its class under the same names, capitalized and spaced ("slope_rms" is
/// "Slope RMS"; see the source for each list). An entry or a type that is not known is an error, not ignored.
///
/// Throws std::runtime_error if the file cannot be read, and std::invalid_argument, naming the entry, if its
/// contents cannot be used.
CH_PLANET_API std::shared_ptr<ChPlanetSurface> ReadSurfaceJSON(const std::string& filename);

/// Read the image of the ground a terrain file names, if it names one:
/// \code{.json}
///   "Imagery": {"File": "site.jpg", "Min Longitude": -110.86, "Min Latitude": 38.36, "Max Longitude": -110.73, "Max Latitude": 38.46}
/// \endcode
/// Returns false, leaving `image` alone, if the file has no "Imagery". The image's path is relative to the terrain
/// file. The image is for a renderer (ChPlanetVisualizationVSG::SetGroundImage) and plays no part in the surface.
/// Throws as ReadSurfaceJSON does.
CH_PLANET_API bool ReadGroundImageJSON(const std::string& filename, ChGroundImage& image);

/// What a terrain file can name. Register a sampler or a filter type of your own under a name, and files can use it
/// like the module's. Registration is thread-safe; do it before reading files that need it.
class CH_PLANET_API ChPlanetTerrainFactory {
  public:
    /// What a creator is told besides its own entry of the file.
    struct Context {
        ChPlanetBody body;                             ///< the planet
        std::shared_ptr<const ChPlanetPreset> preset;  ///< the preset the file names, or null
        std::string directory;                         ///< the terrain file's directory, for relative paths

        /// A path of the file: as given if absolute, else under the terrain file's directory.
        std::string Resolve(const std::string& path) const;
    };

    using SamplerCreator = std::function<std::shared_ptr<ChElevationSampler>(const rapidjson::Value& entry, const Context& context)>;
    using FilterCreator = std::function<std::shared_ptr<ChSurfaceFilter>(const rapidjson::Value& entry, const Context& context)>;

    /// Register a type under the name files give as "Type". Returns false, changing nothing, if the name is taken.
    static bool RegisterSampler(const std::string& type, SamplerCreator create);
    static bool RegisterFilter(const std::string& type, FilterCreator create);

    /// Create what an entry describes, from the creator registered for its "Type". Throws std::invalid_argument if
    /// the entry has no "Type" or none is registered under it.
    static std::shared_ptr<ChElevationSampler> CreateSampler(const rapidjson::Value& entry, const Context& context);
    static std::shared_ptr<ChSurfaceFilter> CreateFilter(const rapidjson::Value& entry, const Context& context);

    /// The registered names.
    static std::vector<std::string> GetSamplerTypes();
    static std::vector<std::string> GetFilterTypes();

    /// For creators: throw std::invalid_argument if an entry is not an object or has a member not in `allowed`
    /// ("Type" is always allowed), so that a misspelled name is reported instead of ignored.
    static void CheckMembers(const rapidjson::Value& entry, const std::string& what, const std::vector<std::string>& allowed);
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
