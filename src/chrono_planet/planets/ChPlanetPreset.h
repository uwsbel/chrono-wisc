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
// A ready-made planet: its body, its terrain away from any data, and the
// elevation models it knows where to find.
//
// =============================================================================

#ifndef CH_PLANET_PRESET_H
#define CH_PLANET_PRESET_H

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// An elevation model a preset knows where to find: a raster file in the preset's data directory.
struct CH_PLANET_API ChDemEntry {
    std::string name;         ///< what the model is asked for by
    std::string file;         ///< file name, in the preset's data directory
    int min_zoom = 0;         ///< as ChGeoTiffSource: 0 for a base raster, above 0 for an overlay
    int max_zoom = 30;        ///< as ChGeoTiffSource
    std::string description;  ///< one line, for messages
};

/// Base class for a preset planet. A preset says what the planet is (GetBody), what its ground looks like where no
/// elevation data covers it (CreateFallback) and what relief to add everywhere (CreateFilterChain), and it keeps a
/// catalog of elevation models by name. From those it builds surfaces (CreateSurface), which are ordinary
/// ChPlanetSurface objects that can be extended further.
///
/// To add a planet, derive from this class, as planets/moon/ChMoon.h does. Code that should work on any planet takes
/// a `const ChPlanetPreset&`. A preset can also be registered under a name (Register), so that it can be asked for
/// by that name (Create), for example from a terrain file.
class CH_PLANET_API ChPlanetPreset {
  public:
    virtual ~ChPlanetPreset();

    /// The planet's body: its name, reference radius and surface gravity.
    virtual ChPlanetBody GetBody() const = 0;

    /// The ground where no elevation data covers it. Default: none, so the ground is at height 0 there.
    virtual std::shared_ptr<ChElevationSampler> CreateFallback() const { return nullptr; }

    /// The relief added to the sampled ground: a new chain each call, which can be extended. Default: empty.
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain() const;

    /// Add an elevation model to the catalog, replacing one of the same name.
    void AddDem(const ChDemEntry& entry);
    /// The catalog, in the order the models were added.
    const std::vector<ChDemEntry>& GetDems() const { return m_dems; }
    /// A model of the catalog. Throws std::invalid_argument if there is none of that name.
    const ChDemEntry& GetDem(const std::string& name) const;

    /// The directory the catalog's files are looked up in.
    void SetDataDir(const std::string& dir) { m_data_dir = dir; }
    const std::string& GetDataDir() const { return m_data_dir; }

    /// A model of the catalog as a raster source, ready for ChGeoTiffStack::AddSource.
    ChGeoTiffSource GetDemSource(const std::string& name) const;
    /// True if the model's file is present in the data directory.
    bool IsDemAvailable(const std::string& name) const;

    /// A surface of this planet with no elevation data: the body, the fallback and the filter chain.
    std::shared_ptr<ChPlanetSurface> CreateSurface(int zoom = 15) const;
    /// A surface on models of the catalog, given by name in stacking order (see ChGeoTiffStack). Throws
    /// std::runtime_error, naming the model and its file, if one is missing or cannot be used.
    std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<std::string>& dems, int zoom = 15) const;
    /// A surface on rasters of your own, in stacking order. Throws std::runtime_error if one cannot be used.
    std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<ChGeoTiffSource>& rasters, int zoom = 15) const;

    /// Register a preset under a name. Returns false, changing nothing, if the name is taken.
    static bool Register(const std::string& name, std::function<std::shared_ptr<ChPlanetPreset>()> create);
    /// A new preset of a registered name, or null if there is none. "Earth", "Mars" and "Moon" are always registered.
    static std::shared_ptr<ChPlanetPreset> Create(const std::string& name);
    /// The registered names.
    static std::vector<std::string> GetRegisteredNames();

  private:
    std::vector<ChDemEntry> m_dems;
    std::string m_data_dir;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
