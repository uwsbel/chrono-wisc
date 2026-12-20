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

#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChTypes.h"
#include "chrono/utils/ChConstants.h"

#include "chrono_planet/planets/moon/ChMoon.h"

namespace chrono {
namespace planet {

namespace {

// Site models fade over about a pixel of the low resolution global model, which is hundreds of meters off them in places (m).
constexpr double kSiteFeather = 7000;

// LOLA's south polar grid of 20 m per pixel (Barker et al., 2023; https://pgda.gsfc.nasa.gov/products/90).
constexpr const char* kSouthPolarGrid = "https://pgda.gsfc.nasa.gov/data/LOLA_20mpp/LDEM_80S_20MPP_ADJ.TIF";

std::string DataFile(const std::string& name) {
    return GetChronoDataFile("planet/moon/" + name);
}

void Append(std::vector<std::string>& options, const std::string& name, const std::vector<double>& values) {
    options.push_back(name);
    for (double value : values)
        options.push_back(std::to_string(value));
}

// The files' values are at the middle of their pixels and ChGeoTiffStack takes them to be at the corner, so every model is
// laid half a pixel on (-a_ullr).

// Options to place a raster of so many pixels per degree with its upper left corner at a longitude and latitude.
std::vector<std::string> PlaceLonLat(double west, double north, int columns, int rows, int per_degree) {
    const double left = west + 0.5 / per_degree, top = north - 0.5 / per_degree;
    std::vector<std::string> options = {"-a_srs", "+proj=longlat +R=1737400 +no_defs"};
    Append(options, "-a_ullr", {left, top, left + double(columns) / per_degree, top - double(rows) / per_degree});
    return options;
}

}  // namespace

std::shared_ptr<ChPlanetSurface> ChMoon::CreateSurface(const std::vector<ChGeoTiffSource>& dems, int zoom) {
    const ChPlanetBody body = GetBody();
    const auto data = dems.empty() ? nullptr : chrono_types::make_shared<ChGeoTiffStack>(body, dems);
    auto surface = chrono_types::make_shared<ChPlanetSurface>(body, data, zoom);
    surface->AddFilter(chrono_types::make_shared<ChCraterLayer>(body, CraterParams(), data));
    surface->AddFilter(chrono_types::make_shared<ChRockLayer>(body, RockParams()));
    surface->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(body, RoughnessParams()));
    return surface;
}

std::shared_ptr<ChImagePainter> ChMoon::CreateColorPainter() {
    auto painter = chrono_types::make_shared<ChImagePainter>(DataFile("lroc_color.jpg"), ChGeoRegion{-180, -90, 180, 90});
    SetRegolithScattering(*painter->GetMaterial());
    return painter;
}

void ChMoon::SetRegolithScattering(ChVisualMaterial& material) {
    material.SetBSDF(BSDFType::HAPKE);
    material.SetHapkeParameters(0.32357f, 0.23955f, 0.30452f, 1.80238f, 0.07145f, 0.3f, static_cast<float>(23.4 * CH_DEG_TO_RAD));
}

// From NASA's CGI Moon Kit (https://svs.gsfc.nasa.gov/4720): half meters above -10 km.
ChGeoTiffSource ChMoon::GlobalDem(int pixels_per_degree) {
    if (pixels_per_degree != 4 && pixels_per_degree != 16 && pixels_per_degree != 64)
        throw std::invalid_argument("ChMoon::GlobalDem: there are models of 4, 16 and 64 pixels per degree");
    const std::string name = "ldem_" + std::to_string(pixels_per_degree);
    ChGeoTiffSource source{DataFile(name + (pixels_per_degree == 64 ? "_fixed.tif" : "_global.tif"))};
    source.url = "https://assets.science.nasa.gov/content/dam/science/cds/svs/a000000/a004700/a004720/" + name + "_uint.tif";
    source.url_options = PlaceLonLat(-180, 90, 360 * pixels_per_degree, 180 * pixels_per_degree, pixels_per_degree);
    source.url_options.insert(source.url_options.end(), {"-a_scale", "0.5", "-a_offset", "-10000"});
    return source;
}

ChGeoTiffSource ChMoon::Apollo17NacDem() {
    return {DataFile("NAC_DTM_APOLLO17.TIF"), true, 500, "https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/DATA/SDP/NAC_DTM/APOLLO17/NAC_DTM_APOLLO17.TIF", {}};
}

ChGeoTiffSource ChMoon::SouthPoleDem() {
    return {DataFile("lola_south_pole_320m.tif"), true, kSiteFeather, kSouthPolarGrid, {"-ovr", "3", "-a_ullr", "-303840", "303840", "304160", "-304160"}};
}

ChGeoTiffSource ChMoon::SiteDem(const std::string& name, double lon, double lat, double half_width) {
    std::vector<std::string> options;
    if (lat < -80) {
        // Stereographic about the pole, x toward 90 E and y toward 0 E
        const double pixel = 20, edge = 304000, half = half_width * CH_DEG_TO_RAD * kRadius;
        const double from_pole = 2 * kRadius * std::tan(0.5 * (90 + lat) * CH_DEG_TO_RAD);
        const double x = from_pole * std::sin(lon * CH_DEG_TO_RAD), y = from_pole * std::cos(lon * CH_DEG_TO_RAD);
        auto at_pixel = [&](double meters) { return pixel * std::round(std::clamp(meters, -edge, edge) / pixel); };
        const double west = at_pixel(x - half), east = at_pixel(x + half), south = at_pixel(y - half), north = at_pixel(y + half);
        Append(options, "-projwin", {west, north, east, south});
        Append(options, "-a_ullr", {west + pixel / 2, north - pixel / 2, east + pixel / 2, south - pixel / 2});
        return {DataFile("lola_" + name + "_20m.tif"), true, 1500, kSouthPolarGrid, options};
    }
    // The USGS has SLDEM2015 from 180 W to 180 E and 60 N to 60 S
    const int per_degree = 512;
    auto at_pixel = [&](double degrees, int size) { return std::clamp(static_cast<int>(std::floor(degrees * per_degree)), 0, size * per_degree); };
    const int left = at_pixel(lon - half_width + 180, 360), right = at_pixel(lon + half_width + 180, 360);
    const int top = at_pixel(60 - lat - half_width, 120), bottom = at_pixel(60 - lat + half_width, 120);
    if (left >= right || top >= bottom)
        throw std::invalid_argument("ChMoon::SiteDem: the site is neither within 60 degrees of the equator, from 180 W to 180 E, nor south of 80 S");
    options = PlaceLonLat(-180 + double(left) / per_degree, 60 - double(top) / per_degree, right - left, bottom - top, per_degree);
    Append(options, "-srcwin", {double(left), double(top), double(right - left), double(bottom - top)});
    return {DataFile("sldem2015_" + name + ".tif"), true, kSiteFeather,
            "https://asc-pds-services.s3.us-west-2.amazonaws.com/mosaic/LolaKaguya_Topo/Lunar_LRO_LOLAKaguya_DEMmerge_60N60S_512ppd.tif", options};
}

ChCraterLayer::Params ChMoon::CraterParams() {
    ChCraterLayer::Params p;
    p.diameters_km = {80.0, 40.0, 20.0, 10.0, 5.0, 2.5, 1.25, 0.6, 0.3, 0.15, 0.08, 0.04, 0.02, 0.01, 0.005, 0.0025, 0.00125};
    p.densities = {0.275, 0.25, 0.24, 0.24, 0.35, 0.45, 0.55, 0.65, 0.75, 0.8, 0.8, 0.6, 0.45, 0.45, 0.6, 0.7, 0.7};
    // Pike (1977) fresh lunar crater morphometry, D and depths in km.
    p.complex_diameter_km = 15.0;
    p.simple_depth_ratio = 0.196;
    p.simple_rim_ratio = 0.036;
    p.complex_depth_coef = 1.044;
    p.complex_depth_exp = 0.301;
    p.complex_rim_coef = 0.236;
    p.complex_rim_exp = 0.399;
    return p;
}

ChRockLayer::Params ChMoon::RockParams() {
    ChRockLayer::Params p;
    // Counts at the Surveyor sites are power laws up to a meter or so (Shoemaker and Morris, in Surveyor Program Results,
    // NASA SP-184, 1969; for rocks under 2 m in NASA's SLS-SPEC-159 I, 3.4.1.4). To 100 m2 there are, with D in m, from
    // 0.014 D^-2.65 rocks larger than D at Surveyor 5 to 0.234 D^-2.11 at Surveyor 1, on the maria. Here 0.07 D^-2.5, close
    // to Surveyor 3's and 6's and to Chang'e 3's, which puts 0.9% of the ground under rocks, in patches with a third to
    // three times that, as far apart as the sites are. That patches are 200 m wide has no source: rocks lie about the
    // craters that dug them up, which this layer does not know.
    p.coverage = 0.009;
    p.exponent = -2.5;
    p.bin_edges_m = {0.0625, 0.125, 0.25, 0.5, 1.0, 2.0};
    p.coverage_spread = 3.0;
    p.diameter_is_width = true;
    // Rocks stand 0.6 of their diameter high, with axes of 1, 0.8 and 0.54, and hardly sink into the regolith (Demidov and
    // Basilevsky, Solar System Research 48, 2014): few are slabs
    p.slab_share = 0.1;
    p.min_bury = 0.05;
    p.max_bury = 0.25;
    return p;
}

ChRoughnessLayer::Params ChMoon::RoughnessParams() {
    ChRoughnessLayer::Params p;
    p.slope_rms = 0.02;
    return p;
}

}  // namespace planet
}  // namespace chrono
