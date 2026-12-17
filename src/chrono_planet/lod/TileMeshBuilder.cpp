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
#include <atomic>
#include <cmath>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/lod/TileMeshBuilder.h"

namespace chrono {
namespace planet {

namespace {

// Depth (m) of the skirts by level: more than the gaps next to a coarser tile.
constexpr double kSkirtDepths[] = {2000, 1000, 500, 250, 150, 80, 70, 50, 30, 20};
constexpr int kNumSkirtDepths = sizeof(kSkirtDepths) / sizeof(kSkirtDepths[0]);

// Slopes are limited to this, some 87 degrees.
constexpr double kMaxSlope = 20;

// A place on the surface. Slopes are the normal's east and north components over its up component.
struct Sample {
    ChVector3d position;  // planet-centered (m)
    double slope_east = 0, slope_north = 0;
    double change = 0;  // of the height, by dynamic filters (m)

    void Add(const Sample& other, double weight) {
        position += other.position * weight;
        slope_east += other.slope_east * weight;
        slope_north += other.slope_north * weight;
        change += other.change * weight;
    }
};

// The surface over a tile, sampled at the corners of so many cells.
class SampledTile {
  public:
    SampledTile(const ChPlanetSurface& surface, const ChTileMesh& tile, int columns, int rows, std::vector<double>& static_heights) : m_columns(columns), m_rows(rows) {
        // One more sample on every side, for slopes that match those of the next tiles. The spacing is the step in latitude,
        // the same for every tile of a level, so that neighbors agree on the heights they share
        const double step_lon = tile.width / columns, step_lat = tile.height / rows;
        const ChGeoGrid grid{tile.west - step_lon, tile.south - step_lat, step_lon, step_lat, columns + 3, rows + 3, step_lat};
        if (static_heights.empty())
            surface.GetStaticElevationGrid(grid, static_heights);
        std::vector<double> heights = static_heights;
        surface.ApplyDynamicFilters(grid, heights);

        const double radius = surface.GetBody().GetRadius();
        std::vector<ChVector3d> meridians;
        for (int column = 0; column <= columns; ++column)
            meridians.push_back(util::dirFromLonLat(tile.west + column * step_lon, 0));
        m_samples.reserve(static_cast<size_t>(columns + 1) * (rows + 1));
        for (int row = 0; row <= rows; ++row) {
            const double lat = tile.south + row * step_lat, cos_lat = std::cos(util::deg2rad(lat)), sin_lat = std::sin(util::deg2rad(lat));
            for (int column = 0; column <= columns; ++column) {
                const size_t k = static_cast<size_t>(row + 1) * grid.nx + column + 1;
                const double two_degrees = 2 * util::metersPerDegree(radius + heights[k]);
                auto slope = [](double rise, double run) { return std::clamp(-rise / run, -kMaxSlope, kMaxSlope); };
                Sample sample;
                sample.position = (meridians[column] * cos_lat + VECT_Z * sin_lat) * (radius + heights[k]);
                sample.slope_east = slope(heights[k + 1] - heights[k - 1], two_degrees * step_lon * util::cosLatClamped(lat));
                sample.slope_north = slope(heights[k + grid.nx] - heights[k - grid.nx], two_degrees * step_lat);
                sample.change = heights[k] - static_heights[k];
                m_samples.push_back(sample);
            }
        }
    }

    const std::vector<Sample>& GetSamples() const { return m_samples; }

    // The surface at a place from the southwest corner (0, 0) to the northeast one (1, 1), on the two triangles that a cell
    // is drawn with, which meet from its northwest to its southeast corner.
    Sample Get(double x, double y) const {
        const int column = std::min(static_cast<int>(x * m_columns), m_columns - 1), row = std::min(static_cast<int>(y * m_rows), m_rows - 1);
        const double east = x * m_columns - column, north = y * m_rows - row;
        const Sample* south = &m_samples[static_cast<size_t>(row) * (m_columns + 1) + column];
        const Sample* above = south + m_columns + 1;
        Sample result;
        if (north + east <= 1.0) {
            result.Add(south[0], 1.0 - north - east);
            result.Add(south[1], east);
            result.Add(above[0], north);
        } else {
            result.Add(above[1], north + east - 1.0);
            result.Add(south[1], 1.0 - north);
            result.Add(above[0], 1.0 - east);
        }
        return result;
    }

  private:
    int m_columns, m_rows;
    std::vector<Sample> m_samples;  // by rows from the south, each from the west
};

ChTileVertex MakeVertex(const ChVector2d& uv, const Sample& own, const Sample& parent, const ChVector3d& center) {
    auto f = [](double value) { return static_cast<float>(value); };
    const ChVector3d p = own.position - center, q = parent.position - center;
    return {{f(p.x()), f(p.y()), f(p.z())}, {f(own.slope_east), f(own.slope_north)}, {f(uv.x()), f(uv.y())}, {f(q.x()), f(q.y()), f(q.z())}, {f(parent.slope_east), f(parent.slope_north)}};
}

}  // namespace

void BuildTileMesh(const ChPlanetSurface& surface, ChTileMesh& tile, TileHeights& heights) {
    static std::atomic<std::uint64_t> last_id{0};
    tile.id = ++last_id;

    const int divisions = ChPlanetSurface::GetTileDivisions(tile.level), side = divisions + 1;
    const std::vector<Sample> own = SampledTile(surface, tile, divisions, divisions, heights.own).GetSamples();

    // In the parent's shape, the tile is the part of the parent's mesh that it covers
    std::vector<Sample> in_parent;
    if (tile.parent) {
        const int rows = ChPlanetSurface::GetTileDivisions(tile.level - 1) / 2, columns = tile.width < tile.parent->width ? rows : 2 * rows;
        const SampledTile parent(surface, tile, columns, rows, heights.parent);
        for (int k = 0; k < side * side; ++k)
            in_parent.push_back(parent.Get(static_cast<double>(k % side) / divisions, static_cast<double>(k / side) / divisions));
    } else {
        in_parent = own;
    }

    tile.center = VNULL;
    tile.min_elevation = std::numeric_limits<double>::max();
    tile.max_elevation = std::numeric_limits<double>::lowest();
    for (const Sample& sample : own) {
        tile.center += sample.position / static_cast<double>(own.size());
        const double elevation = sample.position.Length() - surface.GetBody().GetRadius();
        tile.min_elevation = std::min(tile.min_elevation, elevation);
        tile.max_elevation = std::max(tile.max_elevation, elevation);
    }
    const double skirt_depth = kSkirtDepths[std::min(tile.level, kNumSkirtDepths - 1)];
    tile.radius = 0;
    for (const Sample& sample : own)
        tile.radius = std::max(tile.radius, (sample.position - tile.center).Length() + skirt_depth);

    tile.vertices.clear();
    tile.changes.clear();
    auto add_vertex = [&](int column, int row, double depth) {
        Sample sample = own[row * side + column], parent = in_parent[row * side + column];
        sample.position -= sample.position.GetNormalized() * depth;
        parent.position -= parent.position.GetNormalized() * depth;
        tile.vertices.push_back(MakeVertex(ChVector2d(column, row) / divisions, sample, parent, tile.center));
        tile.changes.push_back({static_cast<float>(sample.change), static_cast<float>(parent.change)});
    };
    for (int row = 0; row < side; ++row)
        for (int column = 0; column < side; ++column)
            add_vertex(column, row, 0);
    for (int row : {0, divisions})
        for (int column = 0; column < side; ++column)
            add_vertex(column, row, skirt_depth);
    for (int column : {0, divisions})
        for (int row = 0; row < side; ++row)
            add_vertex(column, row, skirt_depth);
    if (std::all_of(tile.changes.begin(), tile.changes.end(), [](const ChTileMesh::Change& change) { return change.own == 0 && change.parent == 0; }))
        tile.changes.clear();
}

}  // namespace planet
}  // namespace chrono
