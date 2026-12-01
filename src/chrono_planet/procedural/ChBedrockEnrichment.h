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
// Rock enrichment where bedrock shows.
//
// =============================================================================

#ifndef CH_BEDROCK_ENRICHMENT_H
#define CH_BEDROCK_ENRICHMENT_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/procedural/ChExposureField.h"
#include "chrono_planet/procedural/ChRockEnrichment.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Rocks break out of bedrock: the ground an exposure field says is bedrock is rockier, up to `share` (default: half)
/// of the way to the richest.
class CH_PLANET_API ChBedrockEnrichment : public ChRockEnrichment {
  public:
    explicit ChBedrockEnrichment(std::shared_ptr<const ChExposureField> bedrock, double share = 0.5);
    virtual double GetEnrichment(double lon_deg, double lat_deg) const override;

  private:
    std::shared_ptr<const ChExposureField> m_bedrock;
    double m_share;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
