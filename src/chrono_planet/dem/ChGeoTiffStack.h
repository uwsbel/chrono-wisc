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
// Elevation data from raster files: a base and overlays.
//
// =============================================================================

#ifndef CH_GEOTIFF_STACK_H
#define CH_GEOTIFF_STACK_H

#include <memory>
#include <string>
#include <vector>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One elevation raster: any file GDAL opens (GeoTIFF, PDS, ISIS cubes, ...) in any projection, or in longitude and
/// latitude if it names none. Its first band holds heights in meters above the body's sphere, once the band's own scale and
/// offset are applied; gdal_translate converts others (-a_scale, -a_offset, -a_nodata, -b). A value is taken to be at
/// the upper left corner of its pixel.
struct CH_PLANET_API ChGeoTiffSource {
    std::string path;        ///< file
    bool overlay = false;    ///< false: a base raster, the ground itself. True: laid over the base
    double feather_m = 500;  ///< distance (m) over which an overlay fades into what is under it, at its edges and holes

    /// Where to get the file if it does not exist: the address of a raster, of which GDAL reads what it needs, and
    /// gdal_translate options to make the file from it (a window, say).
    std::string url;
    std::vector<std::string> url_options;

    /// Whether the file exists already, so that using it downloads nothing.
    bool IsAvailable() const;
};

class Raster;

/// Elevation data from a stack of rasters.
///
/// With several base rasters, the sampling spacing picks one: the coarsest whose pixels are no larger than it, else the
/// finest. So a coarse global model serves distant tiles and a finer one those near. Every overlay that covers a point
/// is laid over the base, in the order given, so list the coarser first. Which overlays a point gets does not depend on
/// the spacing, so coarse and fine tiles meet on one ground.
class CH_PLANET_API ChGeoTiffStack : public ChElevationSampler {
  public:
    /// Load the rasters, downloading those whose file does not exist. Throws std::runtime_error, with the reason, if one
    /// cannot be used.
    ChGeoTiffStack(const ChPlanetBody& body, const std::vector<ChGeoTiffSource>& sources);
    ~ChGeoTiffStack();

    virtual void GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

    /// The pixel size of the overlay on top, or of the finest base. Over an overlay's feather it goes over by degrees.
    virtual double GetResolution(double lon_deg, double lat_deg) const override;

  private:
    // The base raster and the overlays that a box meets, bottom to top, for sampling at a spacing (degrees).
    std::vector<const Raster*> SelectRasters(double min_lon, double max_lon, double min_lat, double max_lat, double spacing) const;

    std::vector<std::unique_ptr<const Raster>> m_rasters;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
