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

std::string Quoted(const char* name) {
    return std::string("\"") + name + "\"";
}

// Each sets `out` from a value of the file, or returns what the value should have been.
const char* Convert(const Value& value, double& out) {
    if (!value.IsNumber())
        return "a number";
    out = value.GetDouble();
    return nullptr;
}

const char* Convert(const Value& value, int& out) {
    if (!value.IsInt())
        return "a whole number";
    out = value.GetInt();
    return nullptr;
}

const char* Convert(const Value& value, bool& out) {
    if (!value.IsBool())
        return "true or false";
    out = value.GetBool();
    return nullptr;
}

const char* Convert(const Value& value, std::string& out) {
    if (!value.IsString())
        return "a string";
    out = value.GetString();
    return nullptr;
}

const char* Convert(const Value& value, std::vector<double>& out) {
    if (!value.IsArray())
        return "a list of numbers";
    out.clear();
    for (const Value& item : value.GetArray()) {
        if (!item.IsNumber())
            return "a list of numbers";
        out.push_back(item.GetDouble());
    }
    return nullptr;
}

// The members of one entry of the file. It keeps the names it is asked for, so that Finish can report a member nobody
// asked for: a misspelled name is an error, where it would otherwise leave a default in place unnoticed.
class EntryReader {
  public:
    // `what` names the entry in error messages.
    EntryReader(const Value& entry, const std::string& what) : m_entry(entry), m_what(what) {
        if (!entry.IsObject())
            Fail(what, "must be an object");
    }

    // A member as the file gives it, for the caller to read, or null if the entry has none.
    const Value* Find(const char* name) {
        m_asked.push_back(name);
        const auto member = m_entry.FindMember(name);
        return member == m_entry.MemberEnd() ? nullptr : &member->value;
    }

    // Overwrite `out` with a member, if the entry has it. Returns whether it has.
    template <class T>
    bool Optional(const char* name, T& out) {
        const Value* value = Find(name);
        if (!value)
            return false;
        if (const char* expected = Convert(*value, out))
            Fail(m_what, Quoted(name) + " must be " + expected);
        return true;
    }

    // A member that must be there.
    template <class T>
    T Required(const char* name) {
        T value{};
        if (!Optional(name, value))
            Fail(m_what, Quoted(name) + " is missing");
        return value;
    }

    // A nested entry that must be there, for the caller to read.
    const Value& RequiredEntry(const char* name) {
        const Value* value = Find(name);
        if (!value)
            Fail(m_what, Quoted(name) + " is missing");
        return *value;
    }

    // A list that must be there, for the caller to read.
    const Value& RequiredList(const char* name) {
        const Value* value = Find(name);
        if (!value || !value->IsArray())
            Fail(m_what, Quoted(name) + " must be a list");
        return *value;
    }

    // Members the entry may have that are read elsewhere, or not at all.
    void Allow(std::initializer_list<const char*> names) { m_asked.insert(m_asked.end(), names.begin(), names.end()); }

    // Call once every member has been asked for: throws for a member that was not.
    void Finish() const { ChPlanetTerrainFactory::CheckMembers(m_entry, m_what, m_asked); }

    const std::string& What() const { return m_what; }

  private:
    const Value& m_entry;
    std::string m_what;
    std::vector<std::string> m_asked;
};

// The "Type" of a sampler, filter or distribution entry.
std::string TypeOf(const Value& entry, const std::string& what) {
    if (!entry.IsObject() || !entry.HasMember("Type") || !entry["Type"].IsString())
        Fail(what, "must be an object with a \"Type\"");
    return entry["Type"].GetString();
}

// -----------------------------------------------------------------------------
// Paths

// Whether a path is absolute by the rules of POSIX or of Windows, whichever platform this runs on.
bool IsAbsolutePath(const std::string& path) {
    return !path.empty() && (path[0] == '/' || path[0] == '\\' || (path.size() > 1 && path[1] == ':'));
}

// A path a file gives: as given if absolute, else under the directory of the file.
std::string ResolvePath(const std::string& directory, const std::string& path) {
    return IsAbsolutePath(path) || directory.empty() ? path : directory + "/" + path;
}

// The directory of a file, empty for a bare file name.
std::string DirectoryOf(const std::string& filename) {
    const size_t slash = filename.find_last_of("/\\");
    return slash == std::string::npos ? std::string() : filename.substr(0, slash);
}

// -----------------------------------------------------------------------------
// The module's samplers

std::shared_ptr<ChElevationSampler> CreateRasters(const Value& entry, const Context& context) {
    EntryReader reader(entry, "sampler \"Rasters\"");
    const Value& sources = reader.RequiredList("Sources");
    reader.Finish();

    auto stack = chrono_types::make_shared<ChGeoTiffStack>(context.body);
    for (const Value& item : sources.GetArray()) {
        EntryReader source_reader(item, reader.What() + " source");
        ChGeoTiffSource source;
        std::string dem;
        if (source_reader.Optional("Dem", dem)) {
            // A model of the preset's catalog, by name; the members below can still adjust it
            if (!context.preset)
                Fail(source_reader.What(), "\"Dem\" names a model of a preset's catalog, and the file names no preset");
            source = context.preset->GetDemSource(dem);
            if (!context.preset->IsDemAvailable(dem))
                throw std::runtime_error("Planet terrain file: elevation model '" + dem + "' (" + context.preset->GetDem(dem).description + ") not found at " + source.path);
            source_reader.Allow({"File"});
        } else {
            source.path = context.Resolve(source_reader.Required<std::string>("File"));
        }
        source_reader.Optional("Overlay", source.overlay);
        source_reader.Optional("Band", source.band);
        source_reader.Optional("Scale", source.scale);
        source_reader.Optional("Offset", source.offset);
        source_reader.Optional("Values Are Radii", source.values_are_radii);
        source_reader.Optional("Use Band Scale Offset", source.use_band_scale_offset);
        double nodata = 0;
        if (source_reader.Optional("No Data", nodata))
            source.nodata = nodata;
        source_reader.Optional("Min Valid", source.min_valid);
        source_reader.Optional("Feather", source.feather_m);
        source_reader.Finish();
        stack->AddSource(source);
    }
    return stack;
}

std::shared_ptr<ChElevationSampler> CreateNoise(const Value& entry, const Context&) {
    EntryReader reader(entry, "sampler \"Noise\"");
    const double amplitude = reader.Required<double>("Amplitude");
    const double frequency = reader.Required<double>("Frequency");
    reader.Finish();
    return chrono_types::make_shared<ChNoiseElevation>(amplitude, frequency);
}

std::shared_ptr<ChElevationSampler> CreateConstant(const Value& entry, const Context&) {
    EntryReader reader(entry, "sampler \"Constant\"");
    const double height = reader.Required<double>("Height");
    reader.Finish();
    return chrono_types::make_shared<ChElevationFunction>([height](double, double) { return height; });
}

std::shared_ptr<ChElevationSampler> CreateSamplerChain(const Value& entry, const Context& context) {
    EntryReader reader(entry, "sampler \"Chain\"");
    const Value& samplers = reader.RequiredList("Samplers");
    reader.Finish();
    auto chain = chrono_types::make_shared<ChSamplerChain>();
    for (const Value& item : samplers.GetArray())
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
    EntryReader reader(entry, "filter \"Preset\"");
    reader.Finish();
    if (!context.preset)
        Fail(reader.What(), "the file names no preset");
    return context.preset->CreateFilterChain();
}

std::shared_ptr<ChSurfaceFilter> CreateFilterChain(const Value& entry, const Context& context) {
    EntryReader reader(entry, "filter \"Chain\"");
    const Value& filters = reader.RequiredList("Filters");
    reader.Finish();
    return CreateChainOf(filters, context);
}

std::shared_ptr<ChSurfaceFilter> CreateBaseRelief(const Value& entry, const Context&) {
    EntryReader reader(entry, "filter \"Base Relief\"");
    ChBaseReliefLayer::Params p;
    reader.Optional("Frequency", p.frequency);
    reader.Optional("Amplitude", p.amplitude);
    reader.Finish();
    return chrono_types::make_shared<ChBaseReliefLayer>(p);
}

// A size-frequency distribution: {"Type": "Power Law", "Coefficient": c, "Slope": b}, {"Type": "Neukum", "Age": Gyr},
// or {"Type": "Minimum", "Distributions": [two of them]}.
std::shared_ptr<const ChSizeFrequency> CreateSizeFrequency(const Value& entry) {
    const std::string type = TypeOf(entry, "a distribution");
    EntryReader reader(entry, "distribution \"" + type + "\"");
    if (type == "Power Law") {
        const double coefficient = reader.Required<double>("Coefficient");
        const double slope = reader.Required<double>("Slope");
        reader.Finish();
        return chrono_types::make_shared<ChPowerLawSizeFrequency>(coefficient, slope);
    }
    if (type == "Neukum") {
        const double age = reader.Required<double>("Age");
        reader.Finish();
        return chrono_types::make_shared<ChNeukumSizeFrequency>(age);
    }
    if (type == "Minimum") {
        const Value& list = reader.RequiredList("Distributions");
        reader.Finish();
        if (list.Size() != 2)
            Fail(reader.What(), "\"Distributions\" must hold two distributions");
        return chrono_types::make_shared<ChMinimumSizeFrequency>(CreateSizeFrequency(list[0]), CreateSizeFrequency(list[1]));
    }
    Fail(reader.What(), "no such type (known: Minimum, Neukum, Power Law)");
}

std::shared_ptr<ChSurfaceFilter> CreateCraters(const Value& entry, const Context& context) {
    EntryReader reader(entry, "filter \"Craters\"");
    ChCraterLayer::Params p;
    reader.Optional("Diameters", p.diameters_km);  // km, as the parameters
    reader.Optional("Densities", p.densities);
    const Value* distribution = reader.Find("Distribution");
    reader.Optional("Complex Diameter", p.complex_diameter_km);
    reader.Optional("Simple Depth Ratio", p.simple_depth_ratio);
    reader.Optional("Simple Rim Ratio", p.simple_rim_ratio);
    reader.Optional("Complex Depth Coefficient", p.complex_depth_coef);
    reader.Optional("Complex Depth Exponent", p.complex_depth_exp);
    reader.Optional("Complex Rim Coefficient", p.complex_rim_coef);
    reader.Optional("Complex Rim Exponent", p.complex_rim_exp);
    reader.Optional("Floor Flattening", p.floor_flattening_km);
    reader.Optional("Peak Diameter Ratio", p.peak_diameter_ratio);
    reader.Optional("Peak Height Ratio", p.peak_height_ratio);
    reader.Optional("Shallow Below", p.shallow_below_km);
    reader.Optional("Shallow At", p.shallow_at_km);
    reader.Optional("Shallow Depth Ratio", p.shallow_depth_ratio);
    reader.Optional("Seed", p.seed);
    reader.Finish();
    if (distribution)
        p.distribution = CreateSizeFrequency(*distribution);
    return chrono_types::make_shared<ChCraterLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateRocks(const Value& entry, const Context& context) {
    EntryReader reader(entry, "filter \"Rocks\"");
    ChRockLayer::Params p;
    reader.Optional("Coverage", p.coverage);
    reader.Optional("QA", p.qa);
    reader.Optional("QB", p.qb);
    reader.Optional("Bin Edges", p.bin_edges_m);
    reader.Optional("Coverage Spread", p.coverage_spread);
    reader.Optional("Patch Size", p.patch_size);
    reader.Optional("Patch Share", p.patch_share);
    reader.Optional("Bed Rise", p.bed_rise);
    reader.Optional("Bed Radius", p.bed_radius);
    reader.Optional("Bed Max Rise", p.bed_max_rise);
    reader.Optional("Min Bury", p.min_bury);
    reader.Optional("Max Tilt", p.max_tilt);
    reader.Optional("Seed", p.seed);
    reader.Finish();
    return chrono_types::make_shared<ChRockLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateRoughness(const Value& entry, const Context& context) {
    EntryReader reader(entry, "filter \"Roughness\"");
    ChRoughnessLayer::Params p;
    reader.Optional("Coarsest Wavelength", p.coarsest_wavelength);
    reader.Optional("Octaves", p.octaves);
    reader.Optional("Slope RMS", p.slope_rms);
    reader.Optional("Fine Boost", p.fine_boost);
    reader.Optional("Clod Below", p.clod_below);
    reader.Optional("Clod Variance Share", p.clod_variance_share);
    reader.Optional("Seed", p.seed);
    reader.Finish();
    return chrono_types::make_shared<ChRoughnessLayer>(context.body, p);
}

std::shared_ptr<ChSurfaceFilter> CreateScale(const Value& entry, const Context&) {
    EntryReader reader(entry, "filter \"Scale\"");
    double scale = 1, offset = 0;
    reader.Optional("Scale", scale);
    reader.Optional("Offset", offset);
    reader.Finish();
    return chrono_types::make_shared<ChScaleFilter>(scale, offset);
}

std::shared_ptr<ChSurfaceFilter> CreateClamp(const Value& entry, const Context&) {
    EntryReader reader(entry, "filter \"Clamp\"");
    const double min = reader.Required<double>("Min");
    const double max = reader.Required<double>("Max");
    reader.Finish();
    return chrono_types::make_shared<ChClampFilter>(min, max);
}

std::shared_ptr<ChSurfaceFilter> CreateRegion(const Value& entry, const Context& context) {
    EntryReader reader(entry, "filter \"Region\"");
    const Value& filter = reader.RequiredEntry("Filter");
    const double min_lon = reader.Required<double>("Min Longitude");
    const double min_lat = reader.Required<double>("Min Latitude");
    const double max_lon = reader.Required<double>("Max Longitude");
    const double max_lat = reader.Required<double>("Max Latitude");
    double feather = 0;
    reader.Optional("Feather", feather);
    reader.Finish();
    return chrono_types::make_shared<ChRegionFilter>(ChPlanetTerrainFactory::CreateFilter(filter, context), min_lon, min_lat, max_lon, max_lat, feather);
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
    return ResolvePath(directory, path);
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

    // Every member is asked for before anything is built, so that a misspelled one costs no loading
    EntryReader reader(file, what);
    reader.Allow({"Name", "Imagery"});  // a label, and what ReadGroundImageJSON reads
    std::string preset_name;
    const bool has_preset = reader.Optional("Preset", preset_name);
    const Value* body_entry = reader.Find("Body");
    int zoom = 15;
    reader.Optional("Zoom", zoom);
    double root_tile_size = 0;
    const bool has_root_tile_size = reader.Optional("Root Tile Size", root_tile_size);
    const Value* sampler = reader.Find("Sampler");
    const Value* fallback = reader.Find("Fallback");
    const Value* filters = reader.Find("Filters");
    reader.Finish();
    if (filters && !filters->IsArray())
        Fail(what, "\"Filters\" must be a list");

    // The planet: a preset, or a body given in full
    std::shared_ptr<ChPlanetPreset> preset;
    if (has_preset) {
        preset = ChPlanetPreset::Create(preset_name);
        if (!preset)
            Fail(what, "no preset named \"" + preset_name + "\" is registered");
        if (body_entry)
            Fail(what, "give either \"Preset\" or \"Body\", not both");
    } else if (!body_entry) {
        Fail(what, "needs a \"Preset\" or a \"Body\"");
    }
    auto body = [&]() {
        if (preset)
            return preset->GetBody();
        EntryReader body_reader(*body_entry, what + " body");
        const std::string name = body_reader.Required<std::string>("Name");
        const double radius = body_reader.Required<double>("Radius");
        double gravity = 0;
        body_reader.Optional("Gravity", gravity);
        std::string srs;
        const bool has_srs = body_reader.Optional("Geographic SRS", srs);
        body_reader.Finish();
        ChPlanetBody b(name, radius, gravity);
        if (has_srs)
            b.SetGeographicSRS(srs);
        return b;
    }();

    const Context context{body, preset, DirectoryOf(filename)};

    auto surface = chrono_types::make_shared<ChPlanetSurface>(body, zoom);
    if (has_root_tile_size)
        surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_size));

    if (sampler)
        surface->SetSampler(ChPlanetTerrainFactory::CreateSampler(*sampler, context));
    if (fallback)
        surface->SetFallback(ChPlanetTerrainFactory::CreateSampler(*fallback, context));
    else if (preset)
        surface->SetFallback(preset->CreateFallback());
    if (filters)
        surface->SetFilterChain(CreateChainOf(*filters, context));
    else if (preset)
        surface->SetFilterChain(preset->CreateFilterChain());
    return surface;
}

bool ReadGroundImageJSON(const std::string& filename, ChGroundImage& image) {
    rapidjson::Document file;
    ReadFileJSON(filename, file);
    if (!file.IsObject() || !file.HasMember("Imagery"))
        return false;
    EntryReader reader(file["Imagery"], "'" + filename + "' imagery");
    ChGroundImage read;
    read.file = ResolvePath(DirectoryOf(filename), reader.Required<std::string>("File"));
    read.min_lon = reader.Required<double>("Min Longitude");
    read.min_lat = reader.Required<double>("Min Latitude");
    read.max_lon = reader.Required<double>("Max Longitude");
    read.max_lat = reader.Required<double>("Max Latitude");
    reader.Finish();
    if (!(read.min_lon < read.max_lon) || !(read.min_lat < read.max_lat))
        Fail(reader.What(), "the minimum longitude and latitude must be under the maximum");
    image = read;
    return true;
}

}  // namespace planet
}  // namespace chrono
