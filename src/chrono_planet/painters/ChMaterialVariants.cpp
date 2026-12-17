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

#include "chrono/core/ChTypes.h"

#include "chrono_planet/painters/ChMaterialVariants.h"

namespace chrono {
namespace planet {

std::shared_ptr<ChVisualMaterial> ChMaterialVariants::Get(const std::shared_ptr<ChVisualMaterial>& material) const {
    std::lock_guard<std::mutex> lock(m_mutex);
    auto& variant = m_variants[material];
    if (!variant) {
        variant = chrono_types::make_shared<ChVisualMaterial>(*material);
        m_change(*variant);
    }
    return variant;
}

}  // namespace planet
}  // namespace chrono
