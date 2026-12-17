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

#include "chrono/core/ChTypes.h"

#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/filters/ChClampFilter.h"
#include "chrono_planet/filters/ChFilterChain.h"
#include "chrono_planet/filters/ChRegionFilter.h"
#include "chrono_planet/filters/ChScaleFilter.h"
#include "chrono_planet/procedural/ChBaseReliefLayer.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChMinimumSizeFrequency.h"
#include "chrono_planet/procedural/ChNeukumSizeFrequency.h"
#include "chrono_planet/procedural/ChPowerLawSizeFrequency.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"
#include "chrono_planet/samplers/ChElevationFunction.h"
#include "chrono_planet/samplers/ChNoiseElevation.h"
#include "chrono_planet/terrain_file/ChTerrainFileEntry.h"
#include "chrono_planet/terrain_file/TerrainFileTypes.h"

namespace chrono {
namespace planet {

namespace {

using rapidjson::Value;
using Context = ChPlanetTerrainFactory::Context;

// -----------------------------------------------------------------------------
// The module's samplers

std::shared_ptr<ChElevationSampler> CreateRasters(ChTerrainFileEntry& entry, const Context& context) {
    const Value& sources = entry.RequiredList("Sources");
    auto stack = chrono_types::make_shared<ChGeoTiffStack>(context.body);
    for (const Value& item : sources.GetArray()) {
        ChTerrainFileEntry source_entry(item, entry.GetLabel() + " source");
        ChGeoTiffSource source;
        std::string dem;
        if (source_entry.Optional("Dem", dem)) {
            // A model of the preset's catalog, by name; the members below can still adjust it
            if (!context.preset)
                source_entry.Fail("\"Dem\" names a model of a preset's catalog, and the file names no preset");
            source = context.preset->GetDems().Fetch(dem);
        } else {
            source.path = context.Resolve(source_entry.Required<std::string>("File"));
        }
        source_entry.Optional("Overlay", source.overlay);
        source_entry.Optional("Band", source.band);
        source_entry.Optional("Scale", source.scale);
        source_entry.Optional("Offset", source.offset);
        source_entry.Optional("Values Are Radii", source.values_are_radii);
        source_entry.Optional("Use Band Scale Offset", source.use_band_scale_offset);
        double nodata = 0;
        if (source_entry.Optional("No Data", nodata))
            source.nodata = nodata;
        source_entry.Optional("Min Valid", source.min_valid);
        source_entry.Optional("Feather", source.feather_m);
        source_entry.Optional("Resolution", source.resolution_m);
        source_entry.Finish();
        stack->AddSource(source);
    }
    return stack;
}

std::shared_ptr<ChElevationSampler> CreateNoise(ChTerrainFileEntry& entry, const Context&) {
    const double amplitude = entry.Required<double>("Amplitude");
    const double frequency = entry.Required<double>("Frequency");
    return chrono_types::make_shared<ChNoiseElevation>(amplitude, frequency);
}

std::shared_ptr<ChElevationSampler> CreateConstant(ChTerrainFileEntry& entry, const Context&) {
    const double height = entry.Required<double>("Height");
    return chrono_types::make_shared<ChElevationFunction>([height](double, double) { return height; });
}

// -----------------------------------------------------------------------------
// The module's filters

std::shared_ptr<ChSurfaceFilter> CreatePresetChain(ChTerrainFileEntry& entry, const Context& context) {
    if (!context.preset)
        entry.Fail("the file names no preset");
    return context.preset->CreateFilterChain(context.data);
}

std::shared_ptr<ChSurfaceFilter> CreateFilterChain(ChTerrainFileEntry& entry, const Context& context) {
    const Value& filters = entry.RequiredList("Filters");
    auto chain = chrono_types::make_shared<ChFilterChain>();
    for (const Value& filter : filters.GetArray())
        chain->AddFilter(ChPlanetTerrainFactory::CreateFilter(filter, context));
    return chain;
}

std::shared_ptr<ChSurfaceFilter> CreateBaseRelief(ChTerrainFileEntry& entry, const Context& context) {
    ChBaseReliefLayer::Params p;
    entry.Optional("Frequency", p.frequency);
    entry.Optional("Amplitude", p.amplitude);
    return chrono_types::make_shared<ChBaseReliefLayer>(p, context.data);
}

std::shared_ptr<ChSurfaceFilter> CreateCraters(ChTerrainFileEntry& entry, const Context& context) {
    ChCraterLayer::Params p;
    entry.Optional("Diameters", p.diameters_km);  // km, as the parameters
    entry.Optional("Densities", p.densities);
    const Value* distribution = entry.Find("Distribution");
    entry.Optional("Complex Diameter", p.complex_diameter_km);
    entry.Optional("Simple Depth Ratio", p.simple_depth_ratio);
    entry.Optional("Simple Rim Ratio", p.simple_rim_ratio);
    entry.Optional("Complex Depth Coefficient", p.complex_depth_coef);
    entry.Optional("Complex Depth Exponent", p.complex_depth_exp);
    entry.Optional("Complex Rim Coefficient", p.complex_rim_coef);
    entry.Optional("Complex Rim Exponent", p.complex_rim_exp);
    entry.Optional("Floor Flattening", p.floor_flattening_km);
    entry.Optional("Peak Diameter Ratio", p.peak_diameter_ratio);
    entry.Optional("Peak Height Ratio", p.peak_height_ratio);
    entry.Optional("Shallow Below", p.shallow_below_km);
    entry.Optional("Shallow At", p.shallow_at_km);
    entry.Optional("Shallow Depth Ratio", p.shallow_depth_ratio);
    entry.Optional("Seed", p.seed);
    if (distribution)
        p.distribution = ChPlanetTerrainFactory::CreateDistribution(*distribution, context);
    return chrono_types::make_shared<ChCraterLayer>(context.body, p, context.data);
}

std::shared_ptr<ChSurfaceFilter> CreateRocks(ChTerrainFileEntry& entry, const Context& context) {
    ChRockLayer::Params p;
    entry.Optional("Coverage", p.coverage);
    entry.Optional("QA", p.qa);
    entry.Optional("QB", p.qb);
    if (const Value* distribution = entry.Find("Distribution"))
        p.distribution = ChPlanetTerrainFactory::CreateDistribution(*distribution, context);
    entry.Optional("Bin Edges", p.bin_edges_m);
    entry.Optional("Coverage Spread", p.coverage_spread);
    entry.Optional("Patch Size", p.patch_size);
    entry.Optional("Bed Rise", p.bed_rise);
    entry.Optional("Bed Radius", p.bed_radius);
    entry.Optional("Bed Max Rise", p.bed_max_rise);
    entry.Optional("Min Bury", p.min_bury);
    entry.Optional("Max Tilt", p.max_tilt);
    entry.Optional("Seed", p.seed);
    return chrono_types::make_shared<ChRockLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateRoughness(ChTerrainFileEntry& entry, const Context& context) {
    ChRoughnessLayer::Params p;
    entry.Optional("Coarsest Wavelength", p.coarsest_wavelength);
    entry.Optional("Octaves", p.octaves);
    entry.Optional("Slope RMS", p.slope_rms);
    entry.Optional("Fine Boost", p.fine_boost);
    entry.Optional("Clod Below", p.clod_below);
    entry.Optional("Clod Variance Share", p.clod_variance_share);
    entry.Optional("Seed", p.seed);
    return chrono_types::make_shared<ChRoughnessLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateScale(ChTerrainFileEntry& entry, const Context&) {
    double scale = 1, offset = 0;
    entry.Optional("Scale", scale);
    entry.Optional("Offset", offset);
    return chrono_types::make_shared<ChScaleFilter>(scale, offset);
}

std::shared_ptr<ChSurfaceFilter> CreateClamp(ChTerrainFileEntry& entry, const Context&) {
    const double min = entry.Required<double>("Min");
    const double max = entry.Required<double>("Max");
    return chrono_types::make_shared<ChClampFilter>(min, max);
}

std::shared_ptr<ChSurfaceFilter> CreateRegion(ChTerrainFileEntry& entry, const Context& context) {
    const Value& filter = entry.RequiredEntry("Filter");
    const double min_lon = entry.Required<double>("Min Longitude");
    const double min_lat = entry.Required<double>("Min Latitude");
    const double max_lon = entry.Required<double>("Max Longitude");
    const double max_lat = entry.Required<double>("Max Latitude");
    double feather = 0;
    entry.Optional("Feather", feather);
    return chrono_types::make_shared<ChRegionFilter>(ChPlanetTerrainFactory::CreateFilter(filter, context), min_lon, min_lat, max_lon, max_lat, feather);
}

// -----------------------------------------------------------------------------
// The module's distributions of crater sizes

std::shared_ptr<ChSizeFrequency> CreatePowerLaw(ChTerrainFileEntry& entry, const Context&) {
    const double coefficient = entry.Required<double>("Coefficient");
    const double slope = entry.Required<double>("Slope");
    return chrono_types::make_shared<ChPowerLawSizeFrequency>(coefficient, slope);
}

std::shared_ptr<ChSizeFrequency> CreateNeukum(ChTerrainFileEntry& entry, const Context&) {
    const double age = entry.Required<double>("Age");
    return chrono_types::make_shared<ChNeukumSizeFrequency>(age);
}

std::shared_ptr<ChSizeFrequency> CreateMinimum(ChTerrainFileEntry& entry, const Context& context) {
    const Value& list = entry.RequiredList("Distributions");
    if (list.Size() != 2)
        entry.Fail("\"Distributions\" must hold two distributions");
    return chrono_types::make_shared<ChMinimumSizeFrequency>(ChPlanetTerrainFactory::CreateDistribution(list[0], context),
                                                             ChPlanetTerrainFactory::CreateDistribution(list[1], context));
}

}  // namespace

std::map<std::string, ChPlanetTerrainFactory::SamplerCreator> GetModuleSamplers() {
    return {{"Rasters", CreateRasters}, {"Noise", CreateNoise}, {"Constant", CreateConstant}};
}

std::map<std::string, ChPlanetTerrainFactory::FilterCreator> GetModuleFilters() {
    return {{"Preset", CreatePresetChain}, {"Chain", CreateFilterChain}, {"Base Relief", CreateBaseRelief}, {"Craters", CreateCraters}, {"Rocks", CreateRocks},
            {"Roughness", CreateRoughness}, {"Scale", CreateScale},      {"Clamp", CreateClamp},            {"Region", CreateRegion}};
}

std::map<std::string, ChPlanetTerrainFactory::DistributionCreator> GetModuleDistributions() {
    return {{"Power Law", CreatePowerLaw}, {"Neukum", CreateNeukum}, {"Minimum", CreateMinimum}};
}

}  // namespace planet
}  // namespace chrono
