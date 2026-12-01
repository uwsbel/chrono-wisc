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
// An ordered chain of elevation samplers: the first with data answers.
//
// =============================================================================

#ifndef CH_SAMPLER_CHAIN_H
#define CH_SAMPLER_CHAIN_H

#include <memory>
#include <vector>

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// An ordered chain of samplers: at each point, the first sampler with data answers.
/// Use it to layer data sources beyond one GeoTIFF stack, for example a mission DEM served by a
/// custom sampler in front of a global stack, or an analytic sampler behind everything.
class CH_PLANET_API ChSamplerChain : public ChElevationSampler {
  public:
    ChSamplerChain() = default;
    explicit ChSamplerChain(std::vector<std::shared_ptr<ChElevationSampler>> samplers);

    /// Append a sampler, consulted after the ones already in the chain.
    void AddSampler(std::shared_ptr<ChElevationSampler> sampler);
    const std::vector<std::shared_ptr<ChElevationSampler>>& GetSamplers() const { return m_samplers; }

    virtual std::optional<double> GetHeight(double lon_deg, double lat_deg, int zoom) const override;
    virtual void GetHeightGrid(const ChGeoGrid& grid, int zoom, std::vector<double>& heights) const override;

  private:
    std::vector<std::shared_ptr<ChElevationSampler>> m_samplers;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
