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

#ifndef CH_PLANET_TERRAIN_FILE_H
#define CH_PLANET_TERRAIN_FILE_H

#include <memory>
#include <optional>
#include <string>

#include "chrono/core/ChVector2.h"
#include "chrono_thirdparty/rapidjson/document.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChGroundImage.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/terrain_file/ChPlanetTerrainFactory.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A JSON file that describes the terrain of a planet. It names a preset planet or gives a body, and then what the
/// surface is made of, the place it is about and an image of its ground. Every entry but the planet is optional:
/// \code{.json}
/// {
///   "Name": "A site of mine",                  // a label for people
///   "Preset": "Moon",                          // or "Body": {"Name": "Vesta", "Radius": 262700, "Gravity": 0.25}
///   "Zoom": 15,                                // level of detail of physics queries
///   "Root Tile Size": 15,                      // degrees
///   "Sampler": {"Type": "Rasters", "Sources": [{"Dem": "global_low_res"}, {"File": "site.tif", "Overlay": true}]},
///   "Fallback": {"Type": "Noise", "Amplitude": 1, "Frequency": 0.1},
///   "Filters": [{"Type": "Preset"}, {"Type": "Scale", "Scale": 2}],
///   "Site": {"Longitude": 30.75, "Latitude": 20.19},
///   "Imagery": {"File": "site.jpg", "Min Longitude": 30, "Min Latitude": 19.5, "Max Longitude": 31.5, "Max Latitude": 21}
/// }
/// \endcode
/// With a preset, "Fallback" and "Filters" default to the preset's own; giving "Filters" replaces its chain, and
/// {"Type": "Preset"} in the list puts the chain back at that place. File paths are relative to the terrain file.
///
/// The types a file can name are those registered with ChPlanetTerrainFactory. The module registers:
/// - samplers: "Rasters" (a ChGeoTiffStack), "Noise", "Constant";
/// - filters: "Preset", "Chain", "Base Relief", "Craters", "Rocks", "Roughness", "Scale", "Clamp", "Region";
/// - distributions of sizes, for "Craters" in place of "Densities" and "Rocks" in place of "Coverage": "Power Law" ("Coefficient", "Slope"),
///   "Neukum" ("Age", Gyr), "Minimum" ("Distributions", a list of two).
/// Each reads the parameters of its class under the same names, capitalized and spaced ("slope_rms" is "Slope RMS"; see
/// TerrainFileTypes.cpp for each list). A source of "Rasters" is a base raster unless it has "Overlay": true. An entry or
/// a type that is not known is an error, not ignored.
class CH_PLANET_API ChPlanetTerrainFile {
  public:
    /// Read a file. Throws std::runtime_error if that fails, and std::invalid_argument, naming the entry, if its contents
    /// cannot be used. What the types under "Sampler", "Fallback" and "Filters" read is checked by CreateSurface.
    explicit ChPlanetTerrainFile(const std::string& filename);

    /// Make the surface the file describes. Throws as the constructor does.
    std::shared_ptr<ChPlanetSurface> CreateSurface() const;

    /// The image of the ground ("Imagery"), empty if the file names none. It is for a renderer
    /// (ChPlanetVisualizationVSG::SetGroundImage) and plays no part in the surface.
    const ChGroundImage& GetGroundImage() const { return m_ground_image; }

    /// The longitude (x) and latitude (y) in degrees of the place the file is about ("Site"), if it gives one: where a
    /// program might put its site frame (ChPlanetSurface::MakeSiteFrame). It plays no part in the surface.
    const std::optional<ChVector2d>& GetSite() const { return m_site; }

  private:
    std::string m_label;  ///< names the file in messages
    rapidjson::Document m_json;
    ChPlanetTerrainFactory::Context m_context;  ///< the planet
    ChGroundImage m_ground_image;
    std::optional<ChVector2d> m_site;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
