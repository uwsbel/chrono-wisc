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

#include "chrono/core/ChTypes.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/utils/ChConstants.h"

#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/dem/ChRasterDownload.h"
#include "chrono_planet/samplers/ChNoiseElevation.h"
#include "chrono_planet/filters/ChFilterChain.h"

namespace chrono {
namespace planet {

namespace {

// The site models are faded over about a pixel of the low resolution global model, which is hundreds of meters off them
// in places (m).
const double kSiteFeather = 7000;

// What the elevation models are made from, and how. Their values are taken to be at their pixels' corners
// (ChGeoTiffStack) but are at the middle of them, so each is laid half a pixel on.

ChDemEntry From(const std::string& url, const std::vector<std::string>& options, ChDemEntry entry) {
    entry.download = ChRasterDownload(url, options);
    return entry;
}

// A raster in longitude and latitude, of so many pixels per degree, with its upper left corner there.
std::vector<std::string> PlaceLonLat(double west, double north, int columns, int rows, int per_degree) {
    const double left = west + 0.5 / per_degree, top = north - 0.5 / per_degree;
    std::vector<std::string> options = {"-a_srs", "+proj=longlat +R=1737400 +no_defs", "-a_ullr"};
    for (double edge : {left, top, left + double(columns) / per_degree, top - double(rows) / per_degree})
        options.push_back(std::to_string(edge));
    return options;
}

// LOLA's global grid in NASA's CGI Moon Kit (https://svs.gsfc.nasa.gov/4720): half meters above -10 km.
ChDemEntry FromMoonKit(int per_degree, const ChDemEntry& entry) {
    std::vector<std::string> options = PlaceLonLat(-180, 90, 360 * per_degree, 180 * per_degree, per_degree);
    options.insert(options.end(), {"-a_scale", "0.5", "-a_offset", "-10000"});
    return From("https://assets.science.nasa.gov/content/dam/science/cds/svs/a000000/a004700/a004720/ldem_" + std::to_string(per_degree) + "_uint.tif", options, entry);
}

// LOLA's south polar grid of 20 m per pixel (Barker et al., 2023; https://pgda.gsfc.nasa.gov/products/90).
ChDemEntry FromSouthPolarGrid(const std::vector<std::string>& options, const ChDemEntry& entry) {
    return From("https://pgda.gsfc.nasa.gov/data/LOLA_20mpp/LDEM_80S_20MPP_ADJ.TIF", options, entry);
}

// The window of SLDEM2015 around a site, as the USGS has it: 180 W to 180 E, 60 N to 60 S, in half meters.
std::vector<std::string> MidLatitudeWindow(double lon, double lat, double half_width) {
    const int per_degree = 512, all_columns = 360 * per_degree, all_rows = 120 * per_degree;
    const int left = std::max(0, static_cast<int>(std::floor((lon - half_width + 180) * per_degree)));
    const int right = std::min(all_columns, static_cast<int>(std::ceil((lon + half_width + 180) * per_degree)));
    const int top = std::max(0, static_cast<int>(std::floor((60 - lat - half_width) * per_degree)));
    const int bottom = std::min(all_rows, static_cast<int>(std::ceil((60 - lat + half_width) * per_degree)));
    if (left >= right || top >= bottom)
        throw std::invalid_argument("ChMoon::SiteDem: the site is neither within 60 degrees of the equator, from 180 W to 180 E, nor south of 80 S");

    std::vector<std::string> options = PlaceLonLat(-180 + double(left) / per_degree, 60 - double(top) / per_degree, right - left, bottom - top, per_degree);
    options.push_back("-srcwin");
    for (int pixels : {left, top, right - left, bottom - top})
        options.push_back(std::to_string(pixels));
    return options;
}

// The window of the south polar grid around a site: stereographic about the pole, x toward 90 E and y toward 0 E.
std::vector<std::string> SouthPolarWindow(double lon, double lat, double half_width) {
    const double radius = 1737400, pixel = 20, edge = 304000;
    const double from_pole = 2 * radius * std::tan(0.5 * (90 + lat) * CH_DEG_TO_RAD), half = half_width * CH_DEG_TO_RAD * radius;
    const double x = from_pole * std::sin(lon * CH_DEG_TO_RAD), y = from_pole * std::cos(lon * CH_DEG_TO_RAD);
    auto at_pixel = [&](double meters) { return pixel * std::round(std::clamp(meters, -edge, edge) / pixel); };
    const double west = at_pixel(x - half), east = at_pixel(x + half), south = at_pixel(y - half), north = at_pixel(y + half);
    if (!(west < east && south < north))
        throw std::invalid_argument("ChMoon::SiteDem: the half width must be positive");

    std::vector<std::string> options = {"-projwin"};
    for (double corner : {west, north, east, south})
        options.push_back(std::to_string(corner));
    options.push_back("-a_ullr");
    for (double corner : {west + pixel / 2, north - pixel / 2, east + pixel / 2, south - pixel / 2})
        options.push_back(std::to_string(corner));
    return options;
}

}  // namespace

ChMoon::ChMoon() {
    GetDems().SetDirectory(GetChronoDataFile("planet/moon/"));
    GetDems().Add(FromMoonKit(4, {DEM_GLOBAL_LOW_RES, "ldem_4_global.tif", false, "LOLA global, 4 px/deg (~7.6 km)"}));
    GetDems().Add(FromMoonKit(16, {DEM_GLOBAL_MEDIUM_RES, "ldem_16_global.tif", false, "LOLA global, 16 px/deg (~1.9 km)"}));
    GetDems().Add(FromMoonKit(64, {DEM_GLOBAL, "ldem_64_fixed.tif", false, "LOLA global, 64 px/deg (~474 m)"}));
    ChDemEntry apollo17 = SiteDem(DEM_APOLLO17_SLDEM2015, 30.75, 20.19);
    apollo17.file = "sldem2015_apollo17.tif";
    apollo17.description = "SLDEM2015 around Apollo 17, 512 px/deg (~59 m)";
    GetDems().Add(apollo17);
    GetDems().Add(From("https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/DATA/SDP/NAC_DTM/APOLLO17/NAC_DTM_APOLLO17.TIF", {},
                       {DEM_APOLLO17_NAC_DTM, "NAC_DTM_APOLLO17.TIF", true, "LROC NAC DTM of Taurus-Littrow, 5 m/px"}));
    GetDems().Add(FromSouthPolarGrid({"-ovr", "3", "-a_ullr", "-303840", "303840", "304160", "-304160"},
                                     {DEM_SOUTH_POLE, "lola_south_pole_320m.tif", true, "LOLA south pole, 80 S to the pole, 320 m/px", kSiteFeather}));
    GetDems().Add(FromSouthPolarGrid({"-projwin", "53000", "138000", "93000", "98000", "-a_ullr", "53010", "137990", "93010", "97990"},
                                     {DEM_MONS_MOUTON, "lola_mons_mouton_20m.tif", true, "LOLA Mons Mouton near the south pole, 20 m/px", 1500}));
}

ChDemEntry ChMoon::SiteDem(const std::string& name, double lon, double lat, double half_width) {
    const std::string place = std::to_string(lon) + " E, " + std::to_string(lat) + " N";
    if (lat < -80)
        return FromSouthPolarGrid(SouthPolarWindow(lon, lat, half_width),
                                  {name, "lola_" + name + ".tif", true, "LOLA around " + place + ", 20 m/px", 1500});
    return From("https://asc-pds-services.s3.us-west-2.amazonaws.com/mosaic/LolaKaguya_Topo/Lunar_LRO_LOLAKaguya_DEMmerge_60N60S_512ppd.tif",
                MidLatitudeWindow(lon, lat, half_width),
                {name, "sldem2015_" + name + ".tif", true, "SLDEM2015 around " + place + ", 512 px/deg (~59 m)", kSiteFeather});
}

ChPlanetBody ChMoon::GetBody() const {
    return ChPlanetBody("Moon", kRadius, kGravity);
}

ChGroundImage ChMoon::GetGroundImage() const {
    return {GetChronoDataFile("planet/moon/lroc_color.jpg"), -180, -90, 180, 90};
}

ChBaseReliefLayer::Params ChMoon::BaseReliefParams() {
    ChBaseReliefLayer::Params p;
    p.frequency = 20;
    p.amplitude = 700;
    return p;
}

ChCraterLayer::Params ChMoon::CraterParams() {
    ChCraterLayer::Params p;
    p.diameters_km = {80.0, 40.0, 20.0, 10.0, 5.0,   2.5,    1.25,    0.6,    0.3,
                      0.15, 0.08, 0.04, 0.02, 0.01, 0.005, 0.0025, 0.00125};
    p.densities = {0.275, 0.25, 0.24, 0.24, 0.35, 0.45, 0.55, 0.65, 0.75,
                   0.8,   0.8,  0.6,  0.45, 0.45, 0.6,  0.7,  0.7};
    // Pike (1977) fresh lunar crater morphometry, D and depths in km.
    p.complex_diameter_km = 15.0;
    p.simple_depth_ratio = 0.196;
    p.simple_rim_ratio = 0.036;
    p.complex_depth_coef = 1.044;
    p.complex_depth_exp = 0.301;
    p.complex_rim_coef = 0.236;
    p.complex_rim_exp = 0.399;
    p.floor_flattening_km = 30.0;
    return p;
}

ChRockLayer::Params ChMoon::RockParams() {
    ChRockLayer::Params p;
    p.coverage = 0.02;
    p.qa = 1.79;
    p.qb = 0.152;
    p.bin_edges_m = {0.0625, 0.125, 0.25, 0.5, 1.0, 2.0, 4.0};
    return p;
}

ChRoughnessLayer::Params ChMoon::RoughnessParams() {
    ChRoughnessLayer::Params p;
    p.coarsest_wavelength = 4.0;
    p.octaves = 8;
    p.slope_rms = 0.02;
    p.fine_boost = 1.4;
    p.clod_below = 0.4;
    p.clod_variance_share = 0.25;
    return p;
}

std::shared_ptr<ChElevationSampler> ChMoon::CreateFallback() const {
    return chrono_types::make_shared<ChNoiseElevation>(1.0, 0.1);
}

std::shared_ptr<ChFilterChain> ChMoon::CreateFilterChain(std::shared_ptr<const ChElevationSampler> data) const {
    const ChPlanetBody body = GetBody();
    auto chain = chrono_types::make_shared<ChFilterChain>();
    chain->AddFilter(chrono_types::make_shared<ChBaseReliefLayer>(BaseReliefParams(), data));
    chain->AddFilter(chrono_types::make_shared<ChCraterLayer>(body, CraterParams(), data));
    chain->AddFilter(chrono_types::make_shared<ChRockLayer>(body, RockParams()));
    chain->AddFilter(chrono_types::make_shared<ChRoughnessLayer>(body, RoughnessParams()));
    return chain;
}

}  // namespace planet
}  // namespace chrono
