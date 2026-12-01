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

#include "chrono_planet/ChApiPlanet.h"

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

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
