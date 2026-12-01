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

#include "chrono_planet/procedural/ChBedrockEnrichment.h"

namespace chrono {
namespace planet {

ChBedrockEnrichment::ChBedrockEnrichment(std::shared_ptr<const ChExposureField> bedrock, double share) : m_bedrock(std::move(bedrock)), m_share(share) {
    if (!m_bedrock || !(share >= 0 && share <= 1))
        throw std::invalid_argument("ChBedrockEnrichment: needs an exposure field and a share in [0, 1]");
}

double ChBedrockEnrichment::GetEnrichment(double lon_deg, double lat_deg) const {
    return m_share * m_bedrock->GetExposureNear(lon_deg, lat_deg);
}

}  // namespace planet
}  // namespace chrono
