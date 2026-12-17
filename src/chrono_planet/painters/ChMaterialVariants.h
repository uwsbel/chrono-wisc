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

#ifndef CH_MATERIAL_VARIANTS_H
#define CH_MATERIAL_VARIANTS_H

#include <functional>
#include <map>
#include <memory>
#include <mutex>

#include "chrono/assets/ChVisualMaterial.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Materials changed in one way, such as given a texture. Each is made once, however many tiles ask for it, so that a
/// painter (ChTilePainter) can change the material of tiles without giving each one of its own.
class CH_PLANET_API ChMaterialVariants {
  public:
    /// `change` is done to a copy of each material.
    explicit ChMaterialVariants(std::function<void(ChVisualMaterial&)> change) : m_change(std::move(change)) {}

    /// The variant of a material, as that was when first asked for. Thread-safe.
    std::shared_ptr<ChVisualMaterial> Get(const std::shared_ptr<ChVisualMaterial>& material) const;

  private:
    std::function<void(ChVisualMaterial&)> m_change;
    mutable std::mutex m_mutex;
    mutable std::map<std::shared_ptr<ChVisualMaterial>, std::shared_ptr<ChVisualMaterial>> m_variants;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
