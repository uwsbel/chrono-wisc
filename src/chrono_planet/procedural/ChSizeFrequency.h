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
// How many features of each size a surface holds.
//
// =============================================================================

#ifndef CH_SIZE_FREQUENCY_H
#define CH_SIZE_FREQUENCY_H

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Base class for a cumulative size-frequency distribution: how many features (craters, rocks) at least a given size lie
/// on a unit of ground. It is the form crater counts are published in, so a distribution taken from the literature
/// can be given to a layer as it stands. Derive from this class for one of your own; it must be a pure function of
/// the diameter, falling as the diameter grows, and safe to call from several threads.
class CH_PLANET_API ChSizeFrequency {
  public:
    virtual ~ChSizeFrequency() {}

    /// Number of features per square meter whose diameter is at least `diameter` (m).
    virtual double GetCumulative(double diameter) const = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
