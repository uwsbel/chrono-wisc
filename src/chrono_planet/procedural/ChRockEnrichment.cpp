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
#include <cmath>
#include <stdexcept>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/procedural/ChRockEnrichment.h"

namespace chrono {
namespace planet {

ChBedrockEnrichment::ChBedrockEnrichment(std::shared_ptr<const ChExposureField> bedrock, double share) : m_bedrock(std::move(bedrock)), m_share(share) {
    if (!m_bedrock || !(share >= 0 && share <= 1))
        throw std::invalid_argument("ChBedrockEnrichment: needs an exposure field and a share in [0, 1]");
}

double ChBedrockEnrichment::GetEnrichment(double lon_deg, double lat_deg) const {
    return m_share * m_bedrock->GetExposureNear(lon_deg, lat_deg);
}

ChEjectaEnrichment::ChEjectaEnrichment(const ChPlanetBody& body, std::shared_ptr<const ChCraterLayer> craters, double min_diameter, double reach)
    : m_craters(std::move(craters)), m_min_diameter(min_diameter), m_reach(reach), m_m_per_deg(body.GetMetersPerDegree() / 1000.0 * 1000.0) {
    if (!m_craters || !(min_diameter > 0) || !(reach > 1))
        throw std::invalid_argument("ChEjectaEnrichment: needs a crater layer, a positive min_diameter and a reach over 1");
}

// The most of the craters round the point: 1 from the center to the rim of a newly made one, falling to 0 at the reach,
// and with its freshness to 0 at 0.7.
double ChEjectaEnrichment::GetEnrichment(double lonDeg, double latDeg) const {
    const double mPerDeg = m_m_per_deg, cosLat = util::cosLatClamped(latDeg);
    const double largestM = 1000.0 * m_craters->GetParams().diameters_km.front();
    const double reachLatDeg = m_reach * 0.5 * largestM / mPerDeg, reachLonDeg = reachLatDeg / cosLat;
    double most = 0.0;
    for (const ChCraterInstance& crater : m_craters->Query(lonDeg - reachLonDeg, latDeg - reachLatDeg, lonDeg + reachLonDeg, latDeg + reachLatDeg, m_min_diameter)) {
        const double fresh = util::smoothstep01(std::clamp((crater.freshness - 0.7) / 0.2, 0.0, 1.0));
        if (fresh <= most) {
            continue;
        }
        const double east = (lonDeg - crater.lonDeg) * cosLat * mPerDeg, north = (latDeg - crater.latDeg) * mPerDeg;
        const double radii = std::sqrt(east * east + north * north) / (0.5 * crater.diameterM);
        const double near = std::clamp((m_reach - radii) / (m_reach - 1.0), 0.0, 1.0);
        most = std::max(most, fresh * near);
    }
    return most;
}

}  // namespace planet
}  // namespace chrono
