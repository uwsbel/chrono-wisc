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
// The lesser of two size-frequency distributions at each size.
//
// =============================================================================

#ifndef CH_MINIMUM_SIZE_FREQUENCY_H
#define CH_MINIMUM_SIZE_FREQUENCY_H

#include <memory>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/procedural/ChSizeFrequency.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The lesser of two distributions at each diameter. With a production function and an equilibrium it is a surface
/// as it is found: as many large craters as were made, and no more small ones than the ground can hold.
class CH_PLANET_API ChMinimumSizeFrequency : public ChSizeFrequency {
  public:
    /// Throws std::invalid_argument if either is null.
    ChMinimumSizeFrequency(std::shared_ptr<const ChSizeFrequency> first, std::shared_ptr<const ChSizeFrequency> second);

    virtual double GetCumulative(double diameter) const override;

  private:
    std::shared_ptr<const ChSizeFrequency> m_first, m_second;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
