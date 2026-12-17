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

#ifndef CH_DEM_CATALOG_H
#define CH_DEM_CATALOG_H

#include <functional>
#include <string>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// An elevation model known by name: a raster file in the directory of a catalog, and how to get that file.
struct CH_PLANET_API ChDemEntry {
    std::string name;         ///< what the model is asked for by
    std::string file;         ///< file name, in the catalog's directory
    bool overlay = false;     ///< as ChGeoTiffSource: a base raster, or an overlay laid over the base
    std::string description;  ///< one line, for messages
    double feather_m = 500;   ///< as ChGeoTiffSource: distance over which it fades into what is under it at its edges
    double resolution_m = 0;  ///< as ChGeoTiffSource: how fine it truly is, 0 for its pixel size
    /// Makes the file, at the path given, when it is needed and not there. A ChRasterDownload does it from a raster on the
    /// web; any function of yours may do it in another way, throwing an exception if it fails. Empty: nothing can.
    std::function<void(const std::string& path)> download;
};

/// Elevation models by name, in one directory. Those that are not there yet can be downloaded (Fetch).
class CH_PLANET_API ChDemCatalog {
  public:
    /// The directory the files are in, and are downloaded to.
    void SetDirectory(const std::string& directory) { m_directory = directory; }
    const std::string& GetDirectory() const { return m_directory; }

    /// Add a model, replacing one of the same name.
    void Add(const ChDemEntry& entry);
    /// The models, in the order they were added.
    const std::vector<ChDemEntry>& GetEntries() const { return m_entries; }
    /// A model. Throws std::invalid_argument if there is none of that name, as the functions below do.
    const ChDemEntry& GetEntry(const std::string& name) const;

    /// True if the model's file is in the directory.
    bool IsAvailable(const std::string& name) const;
    /// The model as a raster source, ready for ChGeoTiffStack::AddSource, whether its file is there or not.
    ChGeoTiffSource GetSource(const std::string& name) const;
    /// The same with the file in place: downloaded first if it is not there. Throws std::runtime_error if the entry has no
    /// download, and what that throws if it fails. A failed or interrupted download leaves no file under the model's name.
    ChGeoTiffSource Fetch(const std::string& name) const;

  private:
    std::vector<ChDemEntry> m_entries;
    std::string m_directory;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
