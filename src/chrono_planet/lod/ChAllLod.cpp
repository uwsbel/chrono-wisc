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

#include "chrono_planet/lod/ChAllLod.h"
#include "chrono_planet/lod/LodChecks.h"

namespace chrono {
namespace planet {

ChAllLod::ChAllLod(std::vector<std::shared_ptr<const ChLodCriterion>> rules) : m_rules(std::move(rules)) {
    CheckRules("ChAllLod", m_rules);
}

bool ChAllLod::ShouldSplit(const ChLodTile& tile) const {
    return std::all_of(m_rules.begin(), m_rules.end(), [&](const auto& rule) { return rule->ShouldSplit(tile); });
}

bool ChAllLod::ShouldMerge(const ChLodTile& tile) const {
    return std::any_of(m_rules.begin(), m_rules.end(), [&](const auto& rule) { return rule->ShouldMerge(tile); });
}

}  // namespace planet
}  // namespace chrono
