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
// Split tiles by another rule as seen from several viewpoints.
//
// =============================================================================

#ifndef CH_MULTI_VIEW_LOD_H
#define CH_MULTI_VIEW_LOD_H

#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split by another rule as seen from several places at once: a tile splits if the rule would split it from the
/// viewpoint or from any of the extra `viewpoints` (planet-centered, m), and merges only if it would from all.
/// Use it when cameras other than the one the quadtree follows look at the same ground, such as sensors on a rover
/// watched from a chase camera. The quadtree still hides what is below the horizon of the viewpoint it follows.
class CH_PLANET_API ChMultiViewLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument on a null rule.
    explicit ChMultiViewLod(std::shared_ptr<const ChLodCriterion> rule, std::vector<ChVector3d> viewpoints = {});

    /// Replace the extra viewpoints, for example each frame as the sensors move. Not thread-safe: call it between
    /// updates of the quadtree.
    void SetViewpoints(std::vector<ChVector3d> viewpoints) { m_viewpoints = std::move(viewpoints); }
    const std::vector<ChVector3d>& GetViewpoints() const { return m_viewpoints; }

    virtual bool ShouldSplit(const ChLodTile& tile) const override;
    virtual bool ShouldMerge(const ChLodTile& tile) const override;

  private:
    std::shared_ptr<const ChLodCriterion> m_rule;
    std::vector<ChVector3d> m_viewpoints;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
