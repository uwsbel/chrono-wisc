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

#ifndef CH_RASTER_DOWNLOAD_H
#define CH_RASTER_DOWNLOAD_H

#include <string>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Makes a GeoTIFF from a raster on a web server: what most elevation models of a catalog come from
/// (ChDemEntry::download).
class CH_PLANET_API ChRasterDownload {
  public:
    /// `options` are those of gdal_translate, such as a window to cut: only about that much is then downloaded.
    explicit ChRasterDownload(const std::string& url, const std::vector<std::string>& options = {}) : m_url(url), m_options(options) {}

    /// Make the file. Throws std::runtime_error if that fails.
    void operator()(const std::string& path) const;

  private:
    std::string m_url;
    std::vector<std::string> m_options;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
