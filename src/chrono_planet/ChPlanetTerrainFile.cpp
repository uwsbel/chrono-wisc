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
#include <map>
#include <mutex>
#include <stdexcept>

#include "chrono/core/ChTypes.h"
#include "chrono/input_output/ChUtilsJSON.h"

#include "chrono_planet/ChPlanetTerrainFile.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/procedural/ChBaseReliefLayer.h"
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/ChMinimumSizeFrequency.h"
#include "chrono_planet/procedural/ChNeukumSizeFrequency.h"
#include "chrono_planet/procedural/ChPowerLawSizeFrequency.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"
#include "chrono_planet/samplers/ChNoiseElevation.h"
#include "chrono_planet/samplers/ChElevationFunction.h"
#include "chrono_planet/samplers/ChSamplerChain.h"
#include "chrono_planet/filters/ChFilterChain.h"
#include "chrono_planet/filters/ChScaleFilter.h"
#include "chrono_planet/filters/ChClampFilter.h"
#include "chrono_planet/filters/ChRegionFilter.h"

namespace chrono {
namespace planet {

namespace {

using rapidjson::Value;
using Context = ChPlanetTerrainFactory::Context;

// -----------------------------------------------------------------------------
// Reading members

[[noreturn]] void Fail(const std::string& what, const std::string& message) {
    throw std::invalid_argument("Planet terrain file: " + what + ": " + message);
}

// Overwrite `out` with a member, if the entry has it.
void Read(const Value& entry, const std::string& what, const char* name, double& out) {
    if (!entry.HasMember(name))
        return;
    if (!entry[name].IsNumber())
        Fail(what, std::string("\"") + name + "\" must be a number");
    out = entry[name].GetDouble();
}

void Read(const Value& entry, const std::string& what, const char* name, int& out) {
    if (!entry.HasMember(name))
        return;
    if (!entry[name].IsInt())
        Fail(what, std::string("\"") + name + "\" must be a whole number");
    out = entry[name].GetInt();
}

void Read(const Value& entry, const std::string& what, const char* name, bool& out) {
    if (!entry.HasMember(name))
        return;
    if (!entry[name].IsBool())
        Fail(what, std::string("\"") + name + "\" must be true or false");
    out = entry[name].GetBool();
}

void Read(const Value& entry, const std::string& what, const char* name, std::string& out) {
    if (!entry.HasMember(name))
        return;
    if (!entry[name].IsString())
        Fail(what, std::string("\"") + name + "\" must be a string");
    out = entry[name].GetString();
}

void Read(const Value& entry, const std::string& what, const char* name, std::vector<double>& out) {
    if (!entry.HasMember(name))
        return;
    if (!entry[name].IsArray())
        Fail(what, std::string("\"") + name + "\" must be a list of numbers");
    out.clear();
    for (const Value& item : entry[name].GetArray()) {
        if (!item.IsNumber())
            Fail(what, std::string("\"") + name + "\" must be a list of numbers");
        out.push_back(item.GetDouble());
    }
}

// A member that must be there.
template <class T>
T Require(const Value& entry, const std::string& what, const char* name) {
    if (!entry.HasMember(name))
        Fail(what, std::string("\"") + name + "\" is missing");
    T value{};
    Read(entry, what, name, value);
    return value;
}

const Value& RequireList(const Value& entry, const std::string& what, const char* name) {
    if (!entry.HasMember(name) || !entry[name].IsArray())
        Fail(what, std::string("\"") + name + "\" must be a list");
    return entry[name];
}

// -----------------------------------------------------------------------------
// The module's samplers

std::shared_ptr<ChElevationSampler> CreateRasters(const Value& entry, const Context& context) {
    const std::string what = "sampler \"Rasters\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Sources"});
    auto stack = chrono_types::make_shared<ChGeoTiffStack>(context.body);
    for (const Value& item : RequireList(entry, what, "Sources").GetArray()) {
        ChPlanetTerrainFactory::CheckMembers(item, what + " source",
                                             {"Dem", "File", "Overlay", "Band", "Scale", "Offset", "Values Are Radii", "Use Band Scale Offset", "No Data",
                                              "Min Valid", "Feather"});
        ChGeoTiffSource source;
        if (item.HasMember("Dem")) {
            // A model of the preset's catalog, by name; the members below can still adjust it
            if (!context.preset)
                Fail(what, "\"Dem\" names a model of a preset's catalog, and the file names no preset");
            const std::string name = Require<std::string>(item, what, "Dem");
            source = context.preset->GetDemSource(name);
            if (!context.preset->IsDemAvailable(name))
                throw std::runtime_error("Planet terrain file: elevation model '" + name + "' (" + context.preset->GetDem(name).description + ") not found at " + source.path);
        } else {
            source.path = context.Resolve(Require<std::string>(item, what, "File"));
        }
        Read(item, what, "Overlay", source.overlay);
        Read(item, what, "Band", source.band);
        Read(item, what, "Scale", source.scale);
        Read(item, what, "Offset", source.offset);
        Read(item, what, "Values Are Radii", source.values_are_radii);
        Read(item, what, "Use Band Scale Offset", source.use_band_scale_offset);
        if (item.HasMember("No Data"))
            source.nodata = Require<double>(item, what, "No Data");
        Read(item, what, "Min Valid", source.min_valid);
        Read(item, what, "Feather", source.feather_m);
        stack->AddSource(source);
    }
    return stack;
}

std::shared_ptr<ChElevationSampler> CreateNoise(const Value& entry, const Context&) {
    const std::string what = "sampler \"Noise\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Amplitude", "Frequency"});
    return chrono_types::make_shared<ChNoiseElevation>(Require<double>(entry, what, "Amplitude"), Require<double>(entry, what, "Frequency"));
}

std::shared_ptr<ChElevationSampler> CreateConstant(const Value& entry, const Context&) {
    const std::string what = "sampler \"Constant\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Height"});
    const double height = Require<double>(entry, what, "Height");
    return chrono_types::make_shared<ChElevationFunction>([height](double, double) { return height; });
}

std::shared_ptr<ChElevationSampler> CreateSamplerChain(const Value& entry, const Context& context) {
    const std::string what = "sampler \"Chain\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Samplers"});
    auto chain = chrono_types::make_shared<ChSamplerChain>();
    for (const Value& item : RequireList(entry, what, "Samplers").GetArray())
        chain->AddSampler(ChPlanetTerrainFactory::CreateSampler(item, context));
    return chain;
}

// -----------------------------------------------------------------------------
// The module's filters

std::shared_ptr<ChFilterChain> CreateChainOf(const Value& list, const Context& context) {
    auto chain = chrono_types::make_shared<ChFilterChain>();
    for (const Value& item : list.GetArray())
        chain->AddFilter(ChPlanetTerrainFactory::CreateFilter(item, context));
    return chain;
}

std::shared_ptr<ChSurfaceFilter> CreatePresetChain(const Value& entry, const Context& context) {
    ChPlanetTerrainFactory::CheckMembers(entry, "filter \"Preset\"", {});
    if (!context.preset)
        Fail("filter \"Preset\"", "the file names no preset");
    return context.preset->CreateFilterChain();
}

std::shared_ptr<ChSurfaceFilter> CreateFilterChain(const Value& entry, const Context& context) {
    const std::string what = "filter \"Chain\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Filters"});
    return CreateChainOf(RequireList(entry, what, "Filters"), context);
}

std::shared_ptr<ChSurfaceFilter> CreateBaseRelief(const Value& entry, const Context&) {
    const std::string what = "filter \"Base Relief\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Frequency", "Amplitude"});
    ChBaseReliefLayer::Params p;
    Read(entry, what, "Frequency", p.frequency);
    Read(entry, what, "Amplitude", p.amplitude);
    return chrono_types::make_shared<ChBaseReliefLayer>(p);
}

// A size-frequency distribution: {"Type": "Power Law", "Coefficient": c, "Slope": b}, {"Type": "Neukum", "Age": Gyr},
// or {"Type": "Minimum", "Distributions": [two of them]}.
std::shared_ptr<const ChSizeFrequency> CreateSizeFrequency(const Value& entry) {
    if (!entry.IsObject() || !entry.HasMember("Type") || !entry["Type"].IsString())
        Fail("a distribution", "must be an object with a \"Type\"");
    const std::string type = entry["Type"].GetString();
    const std::string what = "distribution \"" + type + "\"";
    if (type == "Power Law") {
        ChPlanetTerrainFactory::CheckMembers(entry, what, {"Coefficient", "Slope"});
        return chrono_types::make_shared<ChPowerLawSizeFrequency>(Require<double>(entry, what, "Coefficient"), Require<double>(entry, what, "Slope"));
    }
    if (type == "Neukum") {
        ChPlanetTerrainFactory::CheckMembers(entry, what, {"Age"});
        return chrono_types::make_shared<ChNeukumSizeFrequency>(Require<double>(entry, what, "Age"));
    }
    if (type == "Minimum") {
        ChPlanetTerrainFactory::CheckMembers(entry, what, {"Distributions"});
        const Value& list = RequireList(entry, what, "Distributions");
        if (list.Size() != 2)
            Fail(what, "\"Distributions\" must hold two distributions");
        return chrono_types::make_shared<ChMinimumSizeFrequency>(CreateSizeFrequency(list[0]), CreateSizeFrequency(list[1]));
    }
    Fail(what, "no such type (known: Minimum, Neukum, Power Law)");
}

std::shared_ptr<ChSurfaceFilter> CreateCraters(const Value& entry, const Context& context) {
    const std::string what = "filter \"Craters\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what,
                                         {"Diameters", "Densities", "Distribution", "Complex Diameter", "Simple Depth Ratio", "Simple Rim Ratio", "Complex Depth Coefficient",
                                          "Complex Depth Exponent", "Complex Rim Coefficient", "Complex Rim Exponent", "Floor Flattening", "Peak Diameter Ratio",
                                          "Peak Height Ratio", "Shallow Below", "Shallow At", "Shallow Depth Ratio", "Seed"});
    ChCraterLayer::Params p;
    Read(entry, what, "Diameters", p.diameters_km);  // km, as the parameters
    Read(entry, what, "Densities", p.densities);
    if (entry.HasMember("Distribution"))
        p.distribution = CreateSizeFrequency(entry["Distribution"]);
    Read(entry, what, "Complex Diameter", p.complex_diameter_km);
    Read(entry, what, "Simple Depth Ratio", p.simple_depth_ratio);
    Read(entry, what, "Simple Rim Ratio", p.simple_rim_ratio);
    Read(entry, what, "Complex Depth Coefficient", p.complex_depth_coef);
    Read(entry, what, "Complex Depth Exponent", p.complex_depth_exp);
    Read(entry, what, "Complex Rim Coefficient", p.complex_rim_coef);
    Read(entry, what, "Complex Rim Exponent", p.complex_rim_exp);
    Read(entry, what, "Floor Flattening", p.floor_flattening_km);
    Read(entry, what, "Peak Diameter Ratio", p.peak_diameter_ratio);
    Read(entry, what, "Peak Height Ratio", p.peak_height_ratio);
    Read(entry, what, "Shallow Below", p.shallow_below_km);
    Read(entry, what, "Shallow At", p.shallow_at_km);
    Read(entry, what, "Shallow Depth Ratio", p.shallow_depth_ratio);
    Read(entry, what, "Seed", p.seed);
    return chrono_types::make_shared<ChCraterLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateRocks(const Value& entry, const Context& context) {
    const std::string what = "filter \"Rocks\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what,
                                         {"Coverage", "QA", "QB", "Bin Edges", "Coverage Spread", "Patch Size", "Patch Share", "Bed Rise", "Bed Radius", "Bed Max Rise",
                                          "Min Bury", "Max Tilt", "Seed"});
    ChRockLayer::Params p;
    Read(entry, what, "Coverage", p.coverage);
    Read(entry, what, "QA", p.qa);
    Read(entry, what, "QB", p.qb);
    Read(entry, what, "Bin Edges", p.bin_edges_m);
    Read(entry, what, "Coverage Spread", p.coverage_spread);
    Read(entry, what, "Patch Size", p.patch_size);
    Read(entry, what, "Patch Share", p.patch_share);
    Read(entry, what, "Bed Rise", p.bed_rise);
    Read(entry, what, "Bed Radius", p.bed_radius);
    Read(entry, what, "Bed Max Rise", p.bed_max_rise);
    Read(entry, what, "Min Bury", p.min_bury);
    Read(entry, what, "Max Tilt", p.max_tilt);
    Read(entry, what, "Seed", p.seed);
    return chrono_types::make_shared<ChRockLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateRoughness(const Value& entry, const Context& context) {
    const std::string what = "filter \"Roughness\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Coarsest Wavelength", "Octaves", "Slope RMS", "Fine Boost", "Clod Below", "Clod Variance Share", "Seed"});
    ChRoughnessLayer::Params p;
    Read(entry, what, "Coarsest Wavelength", p.coarsest_wavelength);
    Read(entry, what, "Octaves", p.octaves);
    Read(entry, what, "Slope RMS", p.slope_rms);
    Read(entry, what, "Fine Boost", p.fine_boost);
    Read(entry, what, "Clod Below", p.clod_below);
    Read(entry, what, "Clod Variance Share", p.clod_variance_share);
    Read(entry, what, "Seed", p.seed);
    return chrono_types::make_shared<ChRoughnessLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateScale(const Value& entry, const Context&) {
    const std::string what = "filter \"Scale\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Scale", "Offset"});
    double scale = 1, offset = 0;
    Read(entry, what, "Scale", scale);
    Read(entry, what, "Offset", offset);
    return chrono_types::make_shared<ChScaleFilter>(scale, offset);
}

std::shared_ptr<ChSurfaceFilter> CreateClamp(const Value& entry, const Context&) {
    const std::string what = "filter \"Clamp\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Min", "Max"});
    return chrono_types::make_shared<ChClampFilter>(Require<double>(entry, what, "Min"), Require<double>(entry, what, "Max"));
}

std::shared_ptr<ChSurfaceFilter> CreateRegion(const Value& entry, const Context& context) {
    const std::string what = "filter \"Region\"";
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"Filter", "Min Longitude", "Min Latitude", "Max Longitude", "Max Latitude", "Feather"});
    if (!entry.HasMember("Filter"))
        Fail(what, "\"Filter\" is missing");
    double feather = 0;
    Read(entry, what, "Feather", feather);
    return chrono_types::make_shared<ChRegionFilter>(ChPlanetTerrainFactory::CreateFilter(entry["Filter"], context), Require<double>(entry, what, "Min Longitude"),
                                                     Require<double>(entry, what, "Min Latitude"), Require<double>(entry, what, "Max Longitude"),
                                                     Require<double>(entry, what, "Max Latitude"), feather);
}

// -----------------------------------------------------------------------------
// The registry

struct Registry {
    std::mutex mutex;
    std::map<std::string, ChPlanetTerrainFactory::SamplerCreator> samplers;
    std::map<std::string, ChPlanetTerrainFactory::FilterCreator> filters;
};

// Built on first use, with the module's own types.
Registry& GetRegistry() {
    static Registry registry;
    static std::once_flag once;
    std::call_once(once, [] {
        registry.samplers = {{"Rasters", CreateRasters}, {"Noise", CreateNoise}, {"Constant", CreateConstant}, {"Chain", CreateSamplerChain}};
        registry.filters = {{"Preset", CreatePresetChain}, {"Chain", CreateFilterChain}, {"Base Relief", CreateBaseRelief}, {"Craters", CreateCraters}, {"Rocks", CreateRocks},
                            {"Roughness", CreateRoughness}, {"Scale", CreateScale},      {"Clamp", CreateClamp},            {"Region", CreateRegion}};
    });
    return registry;
}

std::string TypeOf(const Value& entry, const std::string& what) {
    if (!entry.IsObject() || !entry.HasMember("Type") || !entry["Type"].IsString())
        Fail(what, "must be an object with a \"Type\"");
    return entry["Type"].GetString();
}

template <class Map>
std::string Known(const Map& map) {
    std::string names;
    for (const auto& item : map)
        names += (names.empty() ? "" : ", ") + item.first;
    return names;
}

}  // namespace

// -----------------------------------------------------------------------------

std::string ChPlanetTerrainFactory::Context::Resolve(const std::string& path) const {
    const bool absolute = !path.empty() && (path[0] == '/' || path[0] == '\\' || (path.size() > 1 && path[1] == ':'));
    return absolute || directory.empty() ? path : directory + "/" + path;
}

bool ChPlanetTerrainFactory::RegisterSampler(const std::string& type, SamplerCreator create) {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    return registry.samplers.emplace(type, std::move(create)).second;
}

bool ChPlanetTerrainFactory::RegisterFilter(const std::string& type, FilterCreator create) {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    return registry.filters.emplace(type, std::move(create)).second;
}

std::shared_ptr<ChElevationSampler> ChPlanetTerrainFactory::CreateSampler(const rapidjson::Value& entry, const Context& context) {
    const std::string type = TypeOf(entry, "a sampler");
    SamplerCreator create;
    {
        Registry& registry = GetRegistry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto found = registry.samplers.find(type);
        if (found == registry.samplers.end())
            Fail("sampler \"" + type + "\"", "no such type is registered (known: " + Known(registry.samplers) + ")");
        create = found->second;
    }
    return create(entry, context);
}

std::shared_ptr<ChSurfaceFilter> ChPlanetTerrainFactory::CreateFilter(const rapidjson::Value& entry, const Context& context) {
    const std::string type = TypeOf(entry, "a filter");
    FilterCreator create;
    {
        Registry& registry = GetRegistry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto found = registry.filters.find(type);
        if (found == registry.filters.end())
            Fail("filter \"" + type + "\"", "no such type is registered (known: " + Known(registry.filters) + ")");
        create = found->second;
    }
    return create(entry, context);
}

std::vector<std::string> ChPlanetTerrainFactory::GetSamplerTypes() {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    std::vector<std::string> names;
    for (const auto& item : registry.samplers)
        names.push_back(item.first);
    return names;
}

std::vector<std::string> ChPlanetTerrainFactory::GetFilterTypes() {
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    std::vector<std::string> names;
    for (const auto& item : registry.filters)
        names.push_back(item.first);
    return names;
}

void ChPlanetTerrainFactory::CheckMembers(const rapidjson::Value& entry, const std::string& what, const std::vector<std::string>& allowed) {
    if (!entry.IsObject())
        Fail(what, "must be an object");
    for (auto member = entry.MemberBegin(); member != entry.MemberEnd(); ++member) {
        const std::string name = member->name.GetString();
        if (name != "Type" && std::find(allowed.begin(), allowed.end(), name) == allowed.end())
            Fail(what, "unknown entry \"" + name + "\"");
    }
}

// -----------------------------------------------------------------------------

std::shared_ptr<ChPlanetSurface> ReadSurfaceJSON(const std::string& filename) {
    rapidjson::Document file;
    ReadFileJSON(filename, file);
    const std::string what = "'" + filename + "'";
    ChPlanetTerrainFactory::CheckMembers(file, what, {"Name", "Preset", "Body", "Zoom", "Root Tile Size", "Sampler", "Fallback", "Filters", "Imagery"});

    // The planet: a preset, or a body given in full
    std::shared_ptr<ChPlanetPreset> preset;
    if (file.HasMember("Preset")) {
        const std::string name = Require<std::string>(file, what, "Preset");
        preset = ChPlanetPreset::Create(name);
        if (!preset)
            Fail(what, "no preset named \"" + name + "\" is registered");
        if (file.HasMember("Body"))
            Fail(what, "give either \"Preset\" or \"Body\", not both");
    } else if (!file.HasMember("Body")) {
        Fail(what, "needs a \"Preset\" or a \"Body\"");
    }
    auto body = [&]() {
        if (preset)
            return preset->GetBody();
        const Value& entry = file["Body"];
        ChPlanetTerrainFactory::CheckMembers(entry, what + " body", {"Name", "Radius", "Gravity", "Geographic SRS"});
        double gravity = 0;
        Read(entry, what, "Gravity", gravity);
        ChPlanetBody b(Require<std::string>(entry, what + " body", "Name"), Require<double>(entry, what + " body", "Radius"), gravity);
        if (entry.HasMember("Geographic SRS"))
            b.SetGeographicSRS(Require<std::string>(entry, what, "Geographic SRS"));
        return b;
    }();

    const size_t slash = filename.find_last_of("/\\");
    const Context context{body, preset, slash == std::string::npos ? std::string() : filename.substr(0, slash)};

    int zoom = 15;
    Read(file, what, "Zoom", zoom);
    auto surface = chrono_types::make_shared<ChPlanetSurface>(body, zoom);
    if (file.HasMember("Root Tile Size"))
        surface->SetLevelOfDetail(ChLevelOfDetail(Require<double>(file, what, "Root Tile Size")));

    if (file.HasMember("Sampler"))
        surface->SetSampler(ChPlanetTerrainFactory::CreateSampler(file["Sampler"], context));
    if (file.HasMember("Fallback"))
        surface->SetFallback(ChPlanetTerrainFactory::CreateSampler(file["Fallback"], context));
    else if (preset)
        surface->SetFallback(preset->CreateFallback());
    if (file.HasMember("Filters"))
        surface->SetFilterChain(CreateChainOf(RequireList(file, what, "Filters"), context));
    else if (preset)
        surface->SetFilterChain(preset->CreateFilterChain());
    return surface;
}

bool ReadGroundImageJSON(const std::string& filename, ChGroundImage& image) {
    rapidjson::Document file;
    ReadFileJSON(filename, file);
    if (!file.IsObject() || !file.HasMember("Imagery"))
        return false;
    const std::string what = "'" + filename + "' imagery";
    const Value& entry = file["Imagery"];
    ChPlanetTerrainFactory::CheckMembers(entry, what, {"File", "Min Longitude", "Min Latitude", "Max Longitude", "Max Latitude"});
    const size_t slash = filename.find_last_of("/\\");
    const Context context{ChPlanetBody("", 1.0), nullptr, slash == std::string::npos ? std::string() : filename.substr(0, slash)};
    ChGroundImage read;
    read.file = context.Resolve(Require<std::string>(entry, what, "File"));
    read.min_lon = Require<double>(entry, what, "Min Longitude");
    read.min_lat = Require<double>(entry, what, "Min Latitude");
    read.max_lon = Require<double>(entry, what, "Max Longitude");
    read.max_lat = Require<double>(entry, what, "Max Latitude");
    if (!(read.min_lon < read.max_lon) || !(read.min_lat < read.max_lat))
        Fail(what, "the minimum longitude and latitude must be under the maximum");
    image = read;
    return true;
}

}  // namespace planet
}  // namespace chrono
