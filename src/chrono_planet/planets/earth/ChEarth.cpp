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

#include "chrono_planet/dem/ChRasterDownload.h"
#include "chrono_planet/filters/ChFilterChain.h"
#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/samplers/ChNoiseElevation.h"

namespace chrono {
namespace planet {

ChEarth::ChEarth() {
    GetDems().SetDirectory(GetChronoDataFile("planet/earth/"));
    ChDemEntry mdrs{DEM_MDRS, "mdrs_3dep_10m.tif", false, "USGS 3DEP, about 10 m, 11 km around the Mars Desert Research Station, Utah"};
    mdrs.download = ChRasterDownload("https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/13/TIFF/current/n39w111/USGS_13_n39w111.tif",
                                     {"-projwin", "-110.857", "38.4565", "-110.727", "38.3565"});
    GetDems().Add(mdrs);
}

ChPlanetBody ChEarth::GetBody() const {
    return ChPlanetBody("Earth", kRadius, kGravity);
}

std::vector<ChBaseReliefLayer::Params> ChEarth::SwellParams() {
    // Frequency is lattice cells per radius: a wavelength L is 2 pi R / L. Nothing shorter than a few kilometers
    // here: the swell's noise is single precision on the sphere, too coarse for shorter waves on a body this size.
    std::vector<ChBaseReliefLayer::Params> swells(3);
    swells[0].frequency = 133;  // 300 km
    swells[0].amplitude = 400;
    swells[1].frequency = 1334;  // 30 km
    swells[1].amplitude = 120;
    swells[2].frequency = 5004;  // 8 km
    swells[2].amplitude = 60;
    return swells;
}

ChRoughnessLayer::Params ChEarth::HillParams() {
    ChRoughnessLayer::Params p;
    p.coarsest_wavelength = 1024.0;
    p.octaves = 8;
    p.slope_rms = 0.05;
    p.fine_boost = 0.85;  // each finer octave is gentler, as on soil-mantled hills
    p.clod_below = 0.0;   // no clods at this scale
    p.seed = 1;
    return p;
}

ChRoughnessLayer::Params ChEarth::RoughnessParams() {
    ChRoughnessLayer::Params p;
    p.coarsest_wavelength = 4.0;
    p.octaves = 6;
    p.slope_rms = 0.02;
    p.fine_boost = 1.1;
    p.clod_below = 0.3;
    p.clod_variance_share = 0.25;
    return p;
}

ChRockLayer::Params ChEarth::RockParams() {
    ChRockLayer::Params p;
    p.coverage = 0.01;
    p.bin_edges_m = {0.125, 0.25, 0.5, 1.0};
    return p;
}

std::shared_ptr<ChElevationSampler> ChEarth::CreateFallback() const {
    return chrono_types::make_shared<ChNoiseElevation>(1.0, 0.1);
}

std::shared_ptr<ChFilterChain> ChEarth::CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const {
    const ChPlanetBody body = GetBody();
    auto chain = chrono_types::make_shared<ChFilterChain>();
    for (const auto& swell : SwellParams())
        chain->AddFilter(chrono_types::make_shared<ChBaseReliefLayer>(swell, data));
    chain->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(body, HillParams()));
    chain->AddFilter(chrono_types::make_shared<ChRockLayer>(body, RockParams()));
    chain->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(body, RoughnessParams()));
    return chain;
}

}  // namespace planet
}  // namespace chrono
