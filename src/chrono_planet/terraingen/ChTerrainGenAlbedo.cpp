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
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "terraingen/terraingen.h"

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/terraingen/ChTerrainGenAlbedo.h"

namespace chrono {
namespace planet {

namespace {

constexpr int kPixels = ChTerrainGenAlbedo::kPixels;

// Each raster is this many times as wide as the one before.
constexpr int kWidening = 4;

// Pixels from a side of a raster over which it gives way to the next.
constexpr double kFade = kPixels / 8.0;

// What a file of kept rasters starts with.
const char kMark[] = "Chrono::Planet albedo 1\n";

std::string ReadText(const std::string& file) {
    std::ifstream in(file, std::ios::binary);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
}

// The albedo over a square of `pixel` meters a pixel about a site, row by row from the south: the mean of its bands, and
// NaN where there is none.
std::vector<float> Evaluate(const terraingen::Albedo& albedo, const terraingen::Terrain& terrain, double lon, double lat, double step_lon, double step_lat, double pixel) {
    terraingen::RasterGrid grid;  // north up: its first row is the last here
    grid.width = grid.height = kPixels;
    grid.transform.originX = lon - 0.5 * kPixels * step_lon;
    grid.transform.pixelWidth = step_lon;
    grid.transform.originY = lat + 0.5 * kPixels * step_lat;
    grid.transform.pixelHeight = -step_lat;
    const std::vector<terraingen::Raster<float>> bands = terraingen::EvaluateAlbedo(albedo, grid, terrain.Context(pixel, 0));

    std::vector<float> values(static_cast<size_t>(kPixels) * kPixels, 0.0f);
    for (const terraingen::Raster<float>& band : bands) {
        const terraingen::Span<const float> from = band.Values();
        for (int row = 0; row < kPixels; ++row)
            for (int column = 0; column < kPixels; ++column)
                values[static_cast<size_t>(row) * kPixels + column] += from[static_cast<size_t>(kPixels - 1 - row) * kPixels + column] / bands.size();
    }
    return values;
}

}  // namespace

ChTerrainGenAlbedo::ChTerrainGenAlbedo(const ChPlanetBody& body,
                                       const std::string& config_file,
                                       std::shared_ptr<const terraingen::Terrain> terrain,
                                       const Site& site,
                                       const std::string& kept_file)
    : m_site(site), m_meters_per_degree(body.GetMetersPerDegree()), m_cos_lat(util::cosLatClamped(site.lat)) {
    if (!(site.finest > 0) || !(site.reach > 0))
        throw std::invalid_argument("ChTerrainGenAlbedo: the reach and the finest pixel must be positive");
    for (double pixel = site.finest; m_rasters.empty() || 0.5 * kPixels * m_rasters.back().pixel < site.reach; pixel *= kWidening)
        m_rasters.push_back({pixel, {}});

    // The rasters are those of this configuration about this site
    std::ostringstream contents;
    contents.precision(17);
    contents << site.lon << ' ' << site.lat << ' ' << site.reach << ' ' << site.finest << ' ' << kPixels << ' ' << body.GetRadius() << '\n' << ReadText(config_file);
    if (!kept_file.empty() && Read(kept_file, contents.str()))
        return;

    try {
        const terraingen::Albedo albedo = terraingen::BuildAlbedo(terraingen::LoadConfig(config_file), *terrain);
        for (Raster& raster : m_rasters) {
            const double step_lat = raster.pixel / m_meters_per_degree;
            raster.values = Evaluate(albedo, *terrain, site.lon, site.lat, step_lat / m_cos_lat, step_lat, raster.pixel);
        }
    } catch (const std::exception& e) {
        throw std::runtime_error("ChTerrainGenAlbedo: cannot use the albedo of TerrainGen configuration '" + config_file + "': " + e.what());
    }

    // Brightness is the albedo over its mean in the widest raster, and 1 where there is no albedo
    double sum = 0;
    size_t count = 0;
    for (float value : m_rasters.back().values) {
        if (std::isfinite(value)) {
            sum += value;
            ++count;
        }
    }
    const float mean = count > 0 && sum > 0 ? static_cast<float>(sum / count) : 1.0f;
    for (Raster& raster : m_rasters)
        for (float& value : raster.values)
            value = std::isfinite(value) ? value / mean : 1.0f;

    if (!kept_file.empty())
        Write(kept_file, contents.str());
}

bool ChTerrainGenAlbedo::Read(const std::string& file, const std::string& contents) {
    std::ifstream in(file, std::ios::binary);
    std::string head(sizeof(kMark) + contents.size(), '\0');
    if (!in.read(head.data(), head.size()) || head != std::string(kMark, sizeof(kMark)) + contents)
        return false;
    for (Raster& raster : m_rasters) {
        raster.values.resize(static_cast<size_t>(kPixels) * kPixels);
        if (!in.read(reinterpret_cast<char*>(raster.values.data()), raster.values.size() * sizeof(float)))
            return false;  // not written whole
    }
    return true;
}

void ChTerrainGenAlbedo::Write(const std::string& file, const std::string& contents) const {
    std::error_code none;
    std::filesystem::create_directories(std::filesystem::absolute(file).parent_path(), none);
    std::ofstream out(file, std::ios::binary | std::ios::trunc);
    out.write(kMark, sizeof(kMark)).write(contents.data(), contents.size());
    for (const Raster& raster : m_rasters)
        out.write(reinterpret_cast<const char*>(raster.values.data()), raster.values.size() * sizeof(float));
    if (!out.flush())
        throw std::runtime_error("ChTerrainGenAlbedo: cannot write '" + file + "'");
}

float ChTerrainGenAlbedo::GetBrightness(double lon, double lat, double spacing) const {
    // Pixels east and north of the site, in the finest raster
    const double east = std::remainder(lon - m_site.lon, 360.0) * m_cos_lat * m_meters_per_degree / m_site.finest;
    const double north = (lat - m_site.lat) * m_meters_per_degree / m_site.finest;

    // From the finest raster whose pixels are at least half the spacing, each gives the share that it has of what the
    // ones before it left
    double brightness = 0, left = 1, scale = 1;
    for (const Raster& raster : m_rasters) {
        if (2 * raster.pixel >= spacing || &raster == &m_rasters.back()) {
            // Among the pixels' centers: 0 at the first, kPixels - 1 at the last
            const double x = east * scale + 0.5 * (kPixels - 1), y = north * scale + 0.5 * (kPixels - 1);
            const double inside = std::min({x, y, kPixels - 1 - x, kPixels - 1 - y}) / kFade;
            if (inside > 0) {
                const int column = std::min(static_cast<int>(x), kPixels - 2), row = std::min(static_cast<int>(y), kPixels - 2);
                const double u = x - column, v = y - row;
                const float* value = &raster.values[static_cast<size_t>(row) * kPixels + column];
                const double here = (1 - v) * ((1 - u) * value[0] + u * value[1]) + v * ((1 - u) * value[kPixels] + u * value[kPixels + 1]);
                const double share = inside >= 1 ? 1.0 : inside * inside * (3 - 2 * inside);
                brightness += left * share * here;
                left *= 1 - share;
                if (left == 0)
                    break;
            }
        }
        scale /= kWidening;
    }
    return static_cast<float>(brightness + left);
}

void ChTerrainGenAlbedo::GetBrightness(const ChGeoGrid& grid, std::vector<float>& brightness) const {
    brightness.resize(grid.GetNumSamples());
    const double spacing = grid.spacing * m_meters_per_degree;
    grid.ForEach([&](size_t k, double lon, double lat) { brightness[k] = GetBrightness(lon, lat, spacing); });
}

}  // namespace planet
}  // namespace chrono
