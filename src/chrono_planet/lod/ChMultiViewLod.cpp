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

#include <stdexcept>

#include "chrono_planet/lod/ChMultiViewLod.h"

namespace chrono {
namespace planet {

ChMultiViewLod::ChMultiViewLod(std::shared_ptr<const ChLodCriterion> rule, std::vector<ChVector3d> viewpoints)
    : m_rule(std::move(rule)), m_viewpoints(std::move(viewpoints)) {
    if (!m_rule)
        throw std::invalid_argument("ChMultiViewLod: null rule");
}

bool ChMultiViewLod::ShouldSplit(const ChLodTile& tile) const {
    if (m_rule->ShouldSplit(tile))
        return true;
    ChLodTile seen = tile;
    for (const ChVector3d& viewpoint : m_viewpoints) {
        seen.viewpoint = viewpoint;
        seen.distance = tile.DistanceTo(viewpoint);
        if (m_rule->ShouldSplit(seen))
            return true;
    }
    return false;
}

bool ChMultiViewLod::ShouldMerge(const ChLodTile& tile) const {
    if (!m_rule->ShouldMerge(tile))
        return false;
    ChLodTile seen = tile;
    for (const ChVector3d& viewpoint : m_viewpoints) {
        seen.viewpoint = viewpoint;
        seen.distance = tile.DistanceTo(viewpoint);
        if (!m_rule->ShouldMerge(seen))
            return false;
    }
    return true;
}

}  // namespace planet
}  // namespace chrono
