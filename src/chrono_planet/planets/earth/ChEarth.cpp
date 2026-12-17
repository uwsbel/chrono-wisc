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

#include "chrono_planet/planets/earth/ChEarth.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"

namespace chrono {
namespace planet {

std::shared_ptr<ChPlanetSurface> ChEarth::CreateSurface(const std::vector<ChGeoTiffSource>& dems, int zoom) {
    const ChPlanetBody body = GetBody();
    const auto data = dems.empty() ? nullptr : chrono_types::make_shared<ChGeoTiffStack>(body, dems);
    auto surface = chrono_types::make_shared<ChPlanetSurface>(body, data, zoom);
    auto add_roughness = [&](double coarsest_wavelength, int octaves, double slope_rms, double fine_boost, double clod_below, int seed) {
        ChRoughnessLayer::Params p;
        p.coarsest_wavelength = coarsest_wavelength;
        p.octaves = octaves;
        p.slope_rms = slope_rms;
        p.fine_boost = fine_boost;
        p.clod_below = clod_below;
        p.seed = seed;
        surface->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(body, p));
    };
    if (data) {
        add_roughness(16.0, 2, 0.05, 0.8, 0.0, 1);
    } else {
        add_roughness(32768.0, 3, 0.012, 1.4, 0.0, 2);  // broad swells
        add_roughness(1024.0, 8, 0.05, 0.85, 0.0, 1);   // hills, gentler toward the fine end as where soil creeps
    }
    ChRockLayer::Params rocks;
    rocks.coverage = 0.01;
    rocks.bin_edges_m = {0.125, 0.25, 0.5, 1.0};
    surface->AddFilter(chrono_types::make_shared<ChRockLayer>(body, rocks));
    add_roughness(4.0, 6, 0.02, 1.1, 0.3, 0);
    return surface;
}

ChGeoTiffSource ChEarth::MdrsDem() {
    ChGeoTiffSource source{GetChronoDataFile("planet/earth/mdrs_3dep_10m.tif")};
    source.url = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/13/TIFF/current/n39w111/USGS_13_n39w111.tif";
    source.url_options = {"-projwin", "-110.857", "38.4565", "-110.727", "38.3565"};
    return source;
}

std::shared_ptr<ChImagePainter> ChEarth::CreateMdrsPainter() {
    return chrono_types::make_shared<ChImagePainter>(GetChronoDataFile("planet/earth/mdrs_naip_3m.jpg"), ChGeoRegion{-110.857, 38.3565, -110.727, 38.4565});
}

}  // namespace planet
}  // namespace chrono
