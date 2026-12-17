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

#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChTypes.h"

#include "chrono_planet/filters/ChFilterChain.h"
#include "chrono_planet/planets/mars/ChMars.h"
#include "chrono_planet/samplers/ChNoiseElevation.h"

namespace chrono {
namespace planet {

ChMars::ChMars() {
    GetDems().SetDirectory(GetChronoDataFile("planet/mars/"));
}

ChPlanetBody ChMars::GetBody() const {
    return ChPlanetBody("Mars", kRadius, kGravity);
}

ChCraterLayer::Params ChMars::CraterParams() {
    ChCraterLayer::Params p;
    p.diameters_km = {80.0, 40.0, 20.0, 10.0, 5.0, 2.5, 1.25, 0.6, 0.3, 0.15, 0.08, 0.04, 0.02, 0.01};
    p.densities = {0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.3, 0.3};
    // Fresh small craters: depth 0.228 D, the mean of the new, dated impacts HiRISE has measured (Daubar et al.,
    // JGR Planets 119, 2014). Rim 0.03 D, the most pristine of 10 m to 1.2 km craters (Sweeney et al., JGR Planets
    // 123, 2018), whose degraded classes, 0.081 D down to 0.046 D deep, the layer's ageing spans.
    p.simple_depth_ratio = 0.228;
    p.simple_rim_ratio = 0.03;
    // Complex craters, 7 to 100 km: depth 0.36 D^0.49 and rim 0.02 D^0.84, D in km, MOLA's (Garvin et al., Sixth
    // International Conference on Mars, 2003, abstract 3277).
    p.complex_diameter_km = 7.0;
    p.complex_depth_coef = 0.36;
    p.complex_depth_exp = 0.49;
    p.complex_rim_coef = 0.02;
    p.complex_rim_exp = 0.84;
    p.floor_flattening_km = 30.0;
    return p;
}

ChRockLayer::Params ChMars::RockParams() {
    ChRockLayer::Params p;
    // k from 2.7% to 24% about 8%, in patches. Mars's rocks are patchy: about 1% on smooth plains and 35% beside
    // rocky craters at InSight's site (Golombek et al., JGR Planets 125, 2020), and up to 15 to 20% at Jezero from
    // orbit (quoted by Otsu et al., arXiv:1808.00031). The 8% and the patches' 40 m have no source: Mars 2020's
    // descent camera shows Jezero's rocks in clusters and bands some tens of metres across.
    p.coverage = 0.08;
    p.coverage_spread = 3.0;
    p.patch_size = 40.0;
    return p;
}

ChRoughnessLayer::Params ChMars::RoughnessParams() {
    // The Moon's, for want of Martian slopes under a meter. At a 1 m sampling it adds 2 degrees RMS; InSight's
    // smooth plains have 3.9 at 1 m in all (Golombek et al., JGR Planets 125, 2020).
    ChRoughnessLayer::Params p;
    p.coarsest_wavelength = 4.0;
    p.octaves = 8;
    p.slope_rms = 0.02;
    p.fine_boost = 1.4;
    p.clod_below = 0.4;
    p.clod_variance_share = 0.25;
    return p;
}

std::shared_ptr<ChElevationSampler> ChMars::CreateFallback() const {
    return chrono_types::make_shared<ChNoiseElevation>(1.0, 0.1);
}

std::shared_ptr<ChFilterChain> ChMars::CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const {
    const ChPlanetBody body = GetBody();
    auto chain = chrono_types::make_shared<ChFilterChain>();
    chain->AddFilter(chrono_types::make_shared<ChCraterLayer>(body, CraterParams(), data));
    chain->AddFilter(chrono_types::make_shared<ChRockLayer>(body, RockParams()));
    chain->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(body, RoughnessParams()));
    return chain;
}

}  // namespace planet
}  // namespace chrono
