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

#include <cmath>

#include "chrono/core/ChTypes.h"
#include "chrono/input_output/ChUtilsJSON.h"

#include "chrono_planet/terrain_file/ChPlanetTerrainFile.h"
#include "chrono_planet/terrain_file/ChTerrainFileEntry.h"

namespace chrono {
namespace planet {

namespace {

using rapidjson::Value;
using Context = ChPlanetTerrainFactory::Context;

rapidjson::Document ReadDocument(const std::string& filename) {
    rapidjson::Document document;
    ReadFileJSON(filename, document);
    return document;
}

// The directory of a file, empty for a bare file name.
std::string DirectoryOf(const std::string& filename) {
    const size_t slash = filename.find_last_of("/\\");
    return slash == std::string::npos ? std::string() : filename.substr(0, slash);
}

ChPlanetBody ReadBody(const Value& json, const std::string& label) {
    ChTerrainFileEntry entry(json, label);
    ChPlanetBody body(entry.Required<std::string>("Name"), entry.Required<double>("Radius"));
    double gravity;
    if (entry.Optional("Gravity", gravity))
        body.SetSurfaceGravity(gravity);
    std::string srs;
    if (entry.Optional("Geographic SRS", srs))
        body.SetGeographicSRS(srs);
    entry.Finish();
    return body;
}

// The planet of a file: a preset, or a body given in full.
Context ReadPlanet(const Value& json, const std::string& label, const std::string& directory) {
    ChTerrainFileEntry entry(json, label);
    std::string name;
    const bool has_preset = entry.Optional("Preset", name);
    const Value* body = entry.Find("Body");
    if (has_preset == (body != nullptr))
        entry.Fail("needs either a \"Preset\" or a \"Body\"");
    if (body)
        return {ReadBody(*body, label + " body"), nullptr, directory};
    const auto preset = ChPlanetPreset::Create(name);
    if (!preset)
        entry.Fail("no preset named \"" + name + "\" is registered");
    return {preset->GetBody(), preset, directory};
}

ChGroundImage ReadGroundImage(const Value& json, const std::string& label, const Context& context) {
    ChTerrainFileEntry entry(json, label);
    ChGroundImage image;
    image.file = context.Resolve(entry.Required<std::string>("File"));
    image.min_lon = entry.Required<double>("Min Longitude");
    image.min_lat = entry.Required<double>("Min Latitude");
    image.max_lon = entry.Required<double>("Max Longitude");
    image.max_lat = entry.Required<double>("Max Latitude");
    entry.Finish();
    if (!(image.min_lon < image.max_lon) || !(image.min_lat < image.max_lat))
        entry.Fail("the minimum longitude and latitude must be under the maximum");
    return image;
}

ChVector2d ReadSite(const Value& json, const std::string& label) {
    ChTerrainFileEntry entry(json, label);
    const double lon = entry.Required<double>("Longitude");
    const double lat = entry.Required<double>("Latitude");
    entry.Finish();
    if (!(std::abs(lat) <= 90))
        entry.Fail("the latitude must be between -90 and 90");
    return {lon, lat};
}

}  // namespace

ChPlanetTerrainFile::ChPlanetTerrainFile(const std::string& filename)
    : m_label("'" + filename + "'"), m_json(ReadDocument(filename)), m_context(ReadPlanet(m_json, m_label, DirectoryOf(filename))) {
    ChTerrainFileEntry entry(m_json, m_label);
    if (const Value* image = entry.Find("Imagery"))
        m_ground_image = ReadGroundImage(*image, m_label + " imagery", m_context);
    if (const Value* site = entry.Find("Site"))
        m_site = ReadSite(*site, m_label + " site");
    // A misspelled name is reported here, before CreateSurface loads anything
    for (const char* name : {"Name", "Preset", "Body", "Zoom", "Root Tile Size", "Sampler", "Fallback", "Filters"})
        entry.Find(name);
    entry.Finish();
}

std::shared_ptr<ChPlanetSurface> ChPlanetTerrainFile::CreateSurface() const {
    ChTerrainFileEntry entry(m_json, m_label);
    auto surface = chrono_types::make_shared<ChPlanetSurface>(m_context.body);

    int zoom;
    if (entry.Optional("Zoom", zoom))
        surface->SetZoom(zoom);
    double root_tile_size;
    if (entry.Optional("Root Tile Size", root_tile_size))
        surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_size));

    Context context = m_context;
    if (const Value* sampler = entry.Find("Sampler")) {
        surface->SetSampler(ChPlanetTerrainFactory::CreateSampler(*sampler, context));
        context.data = surface->GetSampler();
    }

    if (const Value* fallback = entry.Find("Fallback"))
        surface->SetFallback(ChPlanetTerrainFactory::CreateSampler(*fallback, context));
    else if (context.preset)
        surface->SetFallback(context.preset->CreateFallback());

    if (entry.Find("Filters")) {
        for (const Value& filter : entry.RequiredList("Filters").GetArray())
            surface->AddFilter(ChPlanetTerrainFactory::CreateFilter(filter, context));
    } else if (context.preset) {
        surface->SetFilterChain(context.preset->CreateFilterChain(context.data));
    }
    return surface;
}

}  // namespace planet
}  // namespace chrono
