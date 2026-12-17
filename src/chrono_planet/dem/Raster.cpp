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
#include <limits>
#include <stdexcept>

#include <gdal_priv.h>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/dem/Raster.h"

namespace chrono {
namespace planet {

namespace {

constexpr float kMinHeight = -30000;  // lower ones are a marker for missing data that the file does not declare
constexpr double kSplineReach = 2.0;  // pixels around a sample that its height comes from, none of which may be missing

// Cubic B-spline weights of pixels -1, 0, 1 and 2 at an offset in [0, 1).
std::array<double, 4> SplineWeights(double t) {
    const double t2 = t * t, t3 = t2 * t;
    return {(1.0 - 3.0 * t + 3.0 * t2 - t3) / 6.0, (4.0 - 6.0 * t2 + 3.0 * t3) / 6.0, (1.0 + 3.0 * t + 3.0 * t2 - 3.0 * t3) / 6.0, t3 / 6.0};
}

}  // namespace

Raster::Raster(const ChGeoTiffSource& source, const ChPlanetBody& body) : m_overlay(source.overlay) {
    OGRSpatialReference body_lon_lat;
    const std::string& name = body.GetName();
    body_lon_lat.SetGeogCS(("GCS_" + name).c_str(), ("D_" + name).c_str(), (name + "_Sphere").c_str(), body.GetRadius(), 0.0);
    body_lon_lat.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    Load(source.path, body_lon_lat);
    m_pixel_size = std::abs(m_transform[5]) / (m_projection ? body.GetMetersPerDegree() : 1.0);
    m_feather = std::clamp(source.feather_m / (m_pixel_size * body.GetMetersPerDegree()), 2 * kSplineReach, 255.0);
    MeasureDistances();
}

void Raster::Load(const std::string& path, const OGRSpatialReference& body_lon_lat) {
    GDALAllRegister();
    const std::unique_ptr<GDALDataset, decltype(&GDALClose)> file(GDALDataset::Open(path.c_str(), GDAL_OF_RASTER), GDALClose);
    if (!file || file->GetGeoTransform(m_transform.data()) != CE_None)
        throw std::runtime_error("ChGeoTiffStack: cannot open '" + path + "', or it does not say where on the body it is");
    m_width = file->GetRasterXSize();
    m_height = file->GetRasterYSize();
    m_heights.resize(static_cast<size_t>(m_width) * m_height);
    GDALRasterBand* band = file->GetRasterBand(1);
    if (band->RasterIO(GF_Read, 0, 0, m_width, m_height, m_heights.data(), m_width, m_height, GDT_Float32, 0, 0) != CE_None)
        throw std::runtime_error("ChGeoTiffStack: cannot read '" + path + "'");
    int has_marker = 0;
    const float marker = static_cast<float>(band->GetNoDataValue(&has_marker));
    const double scale = band->GetScale(), offset = band->GetOffset();
    for (float& height : m_heights) {
        const bool missing = has_marker && height == marker;
        height = static_cast<float>(height * scale + offset);
        if (missing || !(height > kMinHeight))
            height = std::numeric_limits<float>::quiet_NaN();
    }

    std::unique_ptr<Projection> to_lon_lat;
    const OGRSpatialReference* system = file->GetSpatialRef();
    if (system && !system->IsGeographic()) {
        OGRSpatialReference ordered(*system);
        ordered.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
        m_projection = std::make_unique<Projection>(body_lon_lat, ordered);
        to_lon_lat = std::make_unique<Projection>(ordered, body_lon_lat);
        FlattenIfLonLat(*to_lon_lat);
        if (!m_projection)
            to_lon_lat.reset();
    }
    if (m_projection)
        FindPole();
    FindFootprint(to_lon_lat.get());
    if (!m_projection)
        CloseAroundBody();
}

// An equirectangular raster is one in longitude and latitude with other units: reads it as such, which needs no projection.
void Raster::FlattenIfLonLat(const Projection& to_lon_lat) {
    const double w = m_width, h = m_height;
    double column[5] = {0, w, 0, w, w / 2}, row[5] = {0, 0, h, h, h / 2}, lon[5], lat[5];
    for (int k = 0; k < 5; ++k) {
        lon[k] = m_transform[0] + column[k] * m_transform[1] + row[k] * m_transform[2];
        lat[k] = m_transform[3] + column[k] * m_transform[4] + row[k] * m_transform[5];
    }
    if (!to_lon_lat.Transform(5, lon, lat))
        return;
    const std::array<double, 6> transform{lon[0], (lon[1] - lon[0]) / w, (lon[2] - lon[0]) / h, lat[0], (lat[1] - lat[0]) / w, (lat[2] - lat[0]) / h};
    for (int k = 3; k < 5; ++k) {
        const double off = std::hypot(transform[0] + column[k] * transform[1] + row[k] * transform[2] - lon[k], transform[3] + column[k] * transform[4] + row[k] * transform[5] - lat[k]);
        if (off > 1e-3 * std::abs(transform[5]))
            return;
    }
    m_transform = transform;
    m_projection.reset();
}

// A raster of the whole body has no edge at its first meridian.
void Raster::CloseAroundBody() {
    constexpr int kRepeated = 3;  // columns, as many as a spline takes past the last
    if (m_transform[2] != 0.0 || m_transform[4] != 0.0 || std::abs(m_width * m_transform[1] - 360.0) > 1e-6 || std::abs(m_height * m_transform[5] + 180.0) > 1e-6)
        return;
    std::vector<float> closed;
    closed.reserve(static_cast<size_t>(m_width + kRepeated) * m_height);
    for (int row = 0; row < m_height; ++row) {
        const auto first = m_heights.begin() + static_cast<size_t>(row) * m_width;
        closed.insert(closed.end(), first, first + m_width);
        closed.insert(closed.end(), first, first + kRepeated);
    }
    m_heights = std::move(closed);
    m_min_lon = m_transform[0] + m_transform[1];  // the second column, so that a sample has a pixel on its left
    m_max_lon = m_min_lon + 360.0;
    m_min_lat = -90.0;
    m_max_lat = 90.0;
    m_width += kRepeated;
    m_around_body = true;
}

// In a projection centered on a pole, a quarter turn of longitude is one about the pole.
void Raster::FindPole() {
    for (double pole : {-90.0, 90.0}) {
        double x[3] = {0.0, 0.0, 90.0}, y[3] = {pole, 0.95 * pole, 0.95 * pole};
        if (!m_projection->Transform(3, x, y))
            continue;
        const double dx = x[1] - x[0], dy = y[1] - y[0];
        for (double sense : {1.0, -1.0})
            if (std::hypot(x[0] - sense * dy - x[2], y[0] + sense * dx - y[2]) < 1e-9 * std::hypot(dx, dy)) {
                m_pole_x = x[0];
                m_pole_y = y[0];
                m_pole_sense = sense;
                return;
            }
    }
}

void Raster::FindFootprint(const Projection* to_lon_lat) {
    // Once around the edge, which a projection bends
    constexpr int kSteps = 256;
    const double w = m_width - 1, h = m_height - 1;
    const double corners[5][2] = {{0, 0}, {w, 0}, {w, h}, {0, h}, {0, 0}};
    std::vector<double> lon, lat;
    for (int k = 0; k <= 4 * kSteps; ++k) {
        const int edge = std::min(k / kSteps, 3);
        const double t = static_cast<double>(k) / kSteps - edge;
        const double column = util::lerp(corners[edge][0], corners[edge + 1][0], t), row = util::lerp(corners[edge][1], corners[edge + 1][1], t);
        lon.push_back(m_transform[0] + column * m_transform[1] + row * m_transform[2]);
        lat.push_back(m_transform[3] + column * m_transform[4] + row * m_transform[5]);
    }
    m_min_lon = -180, m_max_lon = 180, m_min_lat = -90, m_max_lat = 90;
    if (to_lon_lat) {
        if (!to_lon_lat->Transform(static_cast<int>(lon.size()), lon.data(), lat.data()))
            return;  // in part off the body
        // Over the dateline without a jump
        for (size_t k = 1; k < lon.size(); ++k) {
            const double turn = std::remainder(lon[k] - lon[k - 1], 360.0);
            if (std::abs(turn) > 90.0)
                return;  // the edge all but meets a pole: no telling on which side it passes
            lon[k] = lon[k - 1] + turn;
        }
    }
    const auto lons = std::minmax_element(lon.begin(), lon.end()), lats = std::minmax_element(lat.begin(), lat.end());
    m_min_lat = *lats.first, m_max_lat = *lats.second;
    if (to_lon_lat && std::abs(lon.back() - lon.front()) > 180.0) {
        (lat[0] < 0 ? m_min_lat : m_max_lat) = lat[0] < 0 ? -90.0 : 90.0;  // goes around a pole, and holds it
        return;
    }
    m_min_lon = *lons.first, m_max_lon = *lons.second;
}

// Distances by two sweeps, each from the neighbors it has passed (a chamfer transform).
void Raster::MeasureDistances() {
    if (!m_overlay && std::none_of(m_heights.begin(), m_heights.end(), [](float height) { return std::isnan(height); }))
        return;
    constexpr int kAxial = 3, kDiagonal = 4, kFar = 100000;  // in thirds of a pixel
    const size_t count = m_heights.size();
    std::vector<int> thirds(count);
    for (size_t k = 0; k < count; ++k) {
        const int x = static_cast<int>(k % m_width), y = static_cast<int>(k / m_width);
        const bool edge = m_overlay && (x == 0 || y == 0 || x == m_width - 1 || y == m_height - 1);
        thirds[k] = std::isnan(m_heights[k]) ? 0 : edge ? kAxial : kFar;
    }
    for (bool backward : {false, true}) {
        auto at = [&](int x, int y) -> int& {
            const size_t k = static_cast<size_t>(y) * m_width + x;
            return thirds[backward ? count - 1 - k : k];
        };
        for (int y = 0; y < m_height; ++y)
            for (int x = 0; x < m_width; ++x) {
                int nearest = at(x, y);
                if (x > 0)
                    nearest = std::min(nearest, at(x - 1, y) + kAxial);
                if (y > 0) {
                    nearest = std::min(nearest, at(x, y - 1) + kAxial);
                    if (x > 0)
                        nearest = std::min(nearest, at(x - 1, y - 1) + kDiagonal);
                    if (x + 1 < m_width)
                        nearest = std::min(nearest, at(x + 1, y - 1) + kDiagonal);
                }
                at(x, y) = nearest;
            }
    }
    m_distances.resize(count);
    for (size_t k = 0; k < count; ++k)
        m_distances[k] = static_cast<unsigned char>(std::min(255, thirds[k] / kAxial));
}

bool Raster::Meets(double min_lon, double max_lon, double min_lat, double max_lat) const {
    return max_lat >= m_min_lat && min_lat <= m_max_lat && util::longitudesOverlap(min_lon, max_lon, m_min_lon, m_max_lon);
}

// The pixels, with fractions, that a grid's samples fall on. NaN where the projection has none.
void Raster::Locate(const ChGeoGrid& grid, std::vector<double>& columns, std::vector<double>& rows) const {
    auto latitude = [&](int j) { return std::clamp(grid.GetLat(j), -90.0, 90.0); };
    if (!m_projection) {
        grid.ForEach([&](size_t k, double lon, double lat) {
            columns[k] = lon < m_min_lon ? lon + 360.0 : lon > m_max_lon ? lon - 360.0 : lon;
            rows[k] = lat;
        });
    } else if (m_pole_sense != 0.0) {
        // Parallels are circles about the pole: the first column, turned about it
        std::vector<double> x(grid.ny, grid.lon0), y(grid.ny);
        for (int j = 0; j < grid.ny; ++j)
            y[j] = latitude(j);
        m_projection->Transform(grid.ny, x.data(), y.data());
        for (int i = 0; i < grid.nx; ++i) {
            const double angle = m_pole_sense * util::deg2rad(i * grid.step_lon), cosine = std::cos(angle), sine = std::sin(angle);
            for (int j = 0; j < grid.ny; ++j) {
                const size_t k = static_cast<size_t>(j) * grid.nx + i;
                columns[k] = m_pole_x + cosine * (x[j] - m_pole_x) - sine * (y[j] - m_pole_y);
                rows[k] = m_pole_y + sine * (x[j] - m_pole_x) + cosine * (y[j] - m_pole_y);
            }
        }
    } else {
        for (int j = 0; j < grid.ny; ++j)
            for (int i = 0; i < grid.nx; ++i) {
                columns[static_cast<size_t>(j) * grid.nx + i] = grid.GetLon(i);
                rows[static_cast<size_t>(j) * grid.nx + i] = latitude(j);
            }
        m_projection->Transform(static_cast<int>(columns.size()), columns.data(), rows.data());
    }
    const auto& t = m_transform;
    const double scale = 1.0 / (t[1] * t[5] - t[2] * t[4]);
    for (size_t k = 0; k < columns.size(); ++k) {
        const double dx = columns[k] - t[0], dy = rows[k] - t[3];
        columns[k] = (dx * t[5] - dy * t[2]) * scale;
        rows[k] = (dy * t[1] - dx * t[4]) * scale;
        if (m_around_body)
            rows[k] = std::clamp(rows[k], 0.0, m_height - 1.001);
    }
}

double Raster::GetWeightAtPixel(double column, double row) const {
    if (!(column >= 0.0 && column < m_width - 1 && row >= 0.0 && row < m_height - 1))
        return 0.0;
    if (m_distances.empty())
        return 1.0;
    const int c = static_cast<int>(column), r = static_cast<int>(row);
    const unsigned char* at = &m_distances[static_cast<size_t>(r) * m_width + c];
    const double distance = util::lerp(util::lerp(double(at[0]), double(at[1]), column - c), util::lerp(double(at[m_width]), double(at[m_width + 1]), column - c), row - r);
    return util::smoothstep01(std::clamp((distance - kSplineReach) / (m_feather - kSplineReach), 0.0, 1.0));
}

double Raster::Interpolate(double column, double row) const {
    const int c = static_cast<int>(column), r = static_cast<int>(row);
    const auto across = SplineWeights(column - c), down = SplineWeights(row - r);
    int taps[4];
    for (int i = 0; i < 4; ++i)
        taps[i] = std::clamp(c - 1 + i, 0, m_width - 1);
    double height = 0.0;
    for (int j = 0; j < 4; ++j) {
        const float* pixels = &m_heights[static_cast<size_t>(std::clamp(r - 1 + j, 0, m_height - 1)) * m_width];
        height += down[j] * (across[0] * pixels[taps[0]] + across[1] * pixels[taps[1]] + across[2] * pixels[taps[2]] + across[3] * pixels[taps[3]]);
    }
    return height;
}

void Raster::Sample(const ChGeoGrid& grid, std::vector<double>& heights, std::vector<double>& weights) const {
    std::vector<double> columns(heights.size()), rows(heights.size());
    Locate(grid, columns, rows);
    for (size_t k = 0; k < heights.size(); ++k) {
        weights[k] = GetWeightAtPixel(columns[k], rows[k]);
        if (weights[k] > 0.0)
            heights[k] = Interpolate(columns[k], rows[k]);
    }
}

double Raster::GetWeight(double lon, double lat) const {
    std::vector<double> column(1), row(1);
    Locate(ChGeoGrid::Point(lon, lat, 0.0), column, row);
    return GetWeightAtPixel(column[0], row[0]);
}

}  // namespace planet
}  // namespace chrono
