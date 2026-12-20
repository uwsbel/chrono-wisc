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
// The albedo of a TerrainGen configuration as the brightness of the ground.
//
// =============================================================================

#ifndef CH_TERRAINGEN_ALBEDO_H
#define CH_TERRAINGEN_ALBEDO_H

#include <memory>
#include <string>
#include <vector>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/painters/ChGroundBrightness.h"

namespace terraingen {
class Terrain;
}

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The albedo that a TerrainGen configuration describes, about a site, as the brightness of the ground there: the bright
/// ejecta and interiors of fresh craters, the splotches that small impacts leave, rock that is brighter than regolith.
///
/// TerrainGen takes from a second to a minute to start on a grid of albedo, however small, so tiles cannot ask it as they
/// are built. The albedo is worked out once instead, as a set of rasters about the site, each of kPixels pixels a side and
/// four times as wide as the one before. A place is read from the finest raster that holds it and whose pixels are not much
/// smaller than the ground is looked at; toward its sides a raster gives way to the next. Past the widest the brightness
/// is 1.
///
/// The brightness is the albedo over its mean in the widest raster: TerrainGen decides how the ground varies, and the
/// material and painters of the ground what it varies about. Of an albedo in three bands, the mean of the bands counts.
///
/// An albedo layer of rock brightens the ground that each boulder stands on. Leave it out of a configuration whose
/// boulders are drawn as bodies (ChTerrainGenRocks), or a white patch shows around each.
///
/// Available when Chrono::Planet is configured with CH_PLANET_ENABLE_TERRAINGEN.
class CH_PLANET_API ChTerrainGenAlbedo : public ChGroundBrightness {
  public:
    /// Pixels along a side of each raster.
    static constexpr int kPixels = 1024;

    /// The ground that the albedo is worked out for.
    struct Site {
        double lon;            ///< degrees
        double lat;            ///< degrees
        double reach = 20000;  ///< how far from there the widest raster goes at least, m
        double finest = 0.05;  ///< pixel of the finest raster, m
    };

    /// The albedo of a TerrainGen configuration file about a site. `terrain` is the terrain of the same file
    /// (ChTerrainGenSampler::GetTerrain), whose craters and boulders the albedo goes by.
    ///
    /// The rasters are kept in `kept_file`, if one is named, and read from it the next time: it is written anew if it was
    /// kept for another configuration or site. Throws std::runtime_error, with TerrainGen's own message, if the
    /// configuration has no albedo or cannot be used, or if the file cannot be written.
    ChTerrainGenAlbedo(const ChPlanetBody& body,
                       const std::string& config_file,
                       std::shared_ptr<const terraingen::Terrain> terrain,
                       const Site& site,
                       const std::string& kept_file = "");

    /// Number of rasters.
    size_t GetNumRasters() const { return m_rasters.size(); }

    /// The brightness at a place, as looked at with a sample spacing in meters.
    float GetBrightness(double lon, double lat, double spacing) const;

    virtual void GetBrightness(const ChGeoGrid& grid, std::vector<float>& brightness) const override;

  private:
    /// The brightness over a square about the site, row by row from the south.
    struct Raster {
        double pixel;  ///< m
        std::vector<float> values;
    };

    /// Read the rasters that a file holds for `contents`. False if it holds none for them.
    bool Read(const std::string& file, const std::string& contents);
    /// Keep the rasters in a file, for `contents`.
    void Write(const std::string& file, const std::string& contents) const;

    Site m_site;
    double m_meters_per_degree;
    double m_cos_lat;               ///< at the site: a degree of longitude is that much shorter than one of latitude
    std::vector<Raster> m_rasters;  ///< from the finest
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
