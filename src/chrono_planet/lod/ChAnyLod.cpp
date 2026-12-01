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

#include <algorithm>
#include <stdexcept>
#include <string>

#include "chrono_planet/lod/ChAnyLod.h"
#include "chrono_planet/lod/LodChecks.h"

namespace chrono {
namespace planet {

ChAnyLod::ChAnyLod(std::vector<std::shared_ptr<const ChLodCriterion>> rules) : m_rules(std::move(rules)) {
    CheckRules("ChAnyLod", m_rules);
}

bool ChAnyLod::ShouldSplit(const ChLodTile& tile) const {
    return std::any_of(m_rules.begin(), m_rules.end(), [&](const auto& rule) { return rule->ShouldSplit(tile); });
}

bool ChAnyLod::ShouldMerge(const ChLodTile& tile) const {
    return std::all_of(m_rules.begin(), m_rules.end(), [&](const auto& rule) { return rule->ShouldMerge(tile); });
}

}  // namespace planet
}  // namespace chrono
