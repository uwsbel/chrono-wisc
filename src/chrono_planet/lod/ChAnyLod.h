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
// Split tiles when any of several rules says to.
//
// =============================================================================

#ifndef CH_ANY_LOD_H
#define CH_ANY_LOD_H

#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Split if any of several rules says to; merge only if all of them say to. For example a view rule and a
/// ChRegionLod: what the camera needs, and a site kept in detail besides.
class CH_PLANET_API ChAnyLod : public ChLodCriterion {
  public:
    /// Throws std::invalid_argument on an empty list or a null rule.
    explicit ChAnyLod(std::vector<std::shared_ptr<const ChLodCriterion>> rules);

    virtual bool ShouldSplit(const ChLodTile& tile) const override;
    virtual bool ShouldMerge(const ChLodTile& tile) const override;

  private:
    std::vector<std::shared_ptr<const ChLodCriterion>> m_rules;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
