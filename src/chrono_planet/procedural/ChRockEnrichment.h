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
// Where the ground is rockier than the rock layer's patches alone make it.
//
// =============================================================================

#ifndef CH_ROCK_ENRICHMENT_H
#define CH_ROCK_ENRICHMENT_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChExposureField.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A reason for the ground to be rockier in places, for a ChRockLayer with patchy cover (see
/// ChRockLayer::Params::enrichment). Derive from this class for a reason of your own: a rock map, a slope, a
/// geological unit. It must be a pure function of the point, and safe to call from several threads.
class CH_PLANET_API ChRockEnrichment {
  public:
    virtual ~ChRockEnrichment() {}

    /// How much rockier the ground is at a point, from 0 (as its patch) to 1 (the richest the layer has).
    virtual double GetEnrichment(double lon_deg, double lat_deg) const = 0;
};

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

/// Rocks thrown out by craters. A crater that digs through the soil to rock under it leaves blocks on its rim and
/// round it, thickest at the rim and thinning outward, and they are broken down in time: few are left round an old
/// one. The ground within `reach` radii (over 1, default: 3) of the center of a crater `min_diameter` (m) across or
/// more is rockier: the richest at the rim of a newly made one, falling to its patch's own at the reach, and to
/// nothing for a crater whose `freshness` is 0.7 or less.
/// After Watkins et al., "Boulder distributions around young, small lunar impact craters and implications for
/// regolith production rates and landing site safety", JGR Planets 124, 2019: the densest at the rim, the larger
/// within 2 to 4 radii, few left after some hundred million years. The shares are not theirs.
class CH_PLANET_API ChEjectaEnrichment : public ChRockEnrichment {
  public:
    /// Throws std::invalid_argument unless min_diameter is positive and reach over 1.
    ChEjectaEnrichment(const ChPlanetBody& body, std::shared_ptr<const ChCraterLayer> craters, double min_diameter, double reach = 3);
    virtual double GetEnrichment(double lon_deg, double lat_deg) const override;

  private:
    std::shared_ptr<const ChCraterLayer> m_craters;
    double m_min_diameter, m_reach, m_m_per_deg;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
