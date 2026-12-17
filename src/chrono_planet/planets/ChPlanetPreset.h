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
#include "chrono_planet/ChGroundImage.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/dem/ChDemCatalog.h"
#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Base class for a preset planet. A preset says what the planet is (GetBody), what its ground looks like where no
/// elevation data covers it (CreateFallback) and what relief to add everywhere (CreateFilterChain), and it knows
/// elevation models of it by name (GetDems). From those it builds surfaces (CreateSurface), which are ordinary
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

    /// The relief added to the sampled ground: a new chain each call, which can be extended. `data` is the elevation
    /// source it goes over, null for none: the chain should leave out what that shows already
    /// (ChElevationSampler::GetResolution), which is not the same everywhere. Default: empty.
    virtual std::shared_ptr<ChFilterChain> CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const;

    /// The planet from above, all the way round, for a renderer to color the ground with. Default: none, an empty image.
    virtual ChGroundImage GetGroundImage() const { return {}; }

    /// The elevation models known for this planet. Add to it to use one of your own by name.
    ChDemCatalog& GetDems() { return m_dems; }
    const ChDemCatalog& GetDems() const { return m_dems; }

    /// A surface of this planet with no elevation data: the body, the fallback and the filter chain.
    std::shared_ptr<ChPlanetSurface> CreateSurface(int zoom = 15) const;

    /// A surface on elevation data of any kind, null for none. The others here make a ChGeoTiffStack for it.
    std::shared_ptr<ChPlanetSurface> CreateSurface(std::shared_ptr<ChElevationSampler> data, int zoom = 15) const;
    /// A surface on models of the catalog, given by name in stacking order (see ChGeoTiffStack). Downloads those that
    /// are missing (ChDemCatalog::Fetch). Throws std::runtime_error if one cannot be had or used.
    std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<std::string>& dems, int zoom = 15) const;
    /// A surface on rasters of your own, in stacking order. Throws std::runtime_error if one cannot be used.
    std::shared_ptr<ChPlanetSurface> CreateSurface(const std::vector<ChGeoTiffSource>& rasters, int zoom = 15) const;

    /// Register a preset under a name. Returns false, changing nothing, if the name is taken.
    static bool Register(const std::string& name, std::function<std::shared_ptr<ChPlanetPreset>()> create);
    /// A new preset of a registered name, or null if there is none. "Earth", "Mars" and "Moon" are always registered.
    static std::shared_ptr<ChPlanetPreset> Create(const std::string& name);

  private:
    ChDemCatalog m_dems;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
