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
// Split tiles when all of several rules say to.
//
// =============================================================================

#ifndef CH_ALL_LOD_H
#define CH_ALL_LOD_H

#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split only if all of several rules say to; merge if any of them says to. For example ChScreenSpaceLod and
/// ChReliefLod: ground that is both near enough and rugged enough to be worth refining.
class CH_PLANET_API ChAllLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument on an empty list or a null rule.
    explicit ChAllLod(std::vector<std::shared_ptr<const ChLodCriterion>> rules);

    virtual bool ShouldSplit(const ChLodTile& tile) const override;
    virtual bool ShouldMerge(const ChLodTile& tile) const override;

  private:
    std::vector<std::shared_ptr<const ChLodCriterion>> m_rules;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
