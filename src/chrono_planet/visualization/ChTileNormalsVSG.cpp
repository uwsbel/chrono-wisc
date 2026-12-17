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
#include <vector>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

namespace chrono {
namespace planet {

namespace {

constexpr int kSize = ChTileNormalsVSG::kSize;

// Levels of a map, down to a single texel.
constexpr int CountLevels(int size) {
    return size > 1 ? 1 + CountLevels(size / 2) : 1;
}
constexpr int kLevels = CountLevels(kSize);

// A texel is a unit normal and a share of sunlight in VK_FORMAT_A2B10G10R10_UNORM_PACK32.
uint32_t Pack(const ChVector3d& n, double sunlight) {
    auto component = [](double c) { return static_cast<uint32_t>(std::lround((std::clamp(c, -1.0, 1.0) + 1.0) * 511.5)); };
    return component(n.x()) | component(n.y()) << 10 | component(n.z()) << 20 | static_cast<uint32_t>(std::lround(3.0 * sunlight)) << 30;
}

ChVector3d Unpack(uint32_t texel) {
    auto component = [texel](int shift) { return (texel >> shift & 1023u) / 511.5 - 1.0; };
    return ChVector3d(component(0), component(10), component(20));
}

double UnpackSunlight(uint32_t texel) {
    return (texel >> 30) / 3.0;
}

// The mean of two texels or four, as given by the rows and columns to step over.
uint32_t Mean(const uint32_t* texel, int columns, int rows, int row_length) {
    ChVector3d normal(0, 0, 0);
    double sunlight = 0;
    for (int row = 0; row < rows; ++row) {
        for (int column = 0; column < columns; ++column) {
            normal += Unpack(texel[row * row_length + column]);
            sunlight += UnpackSunlight(texel[row * row_length + column]);
        }
    }
    return Pack(normal / (rows * columns), sunlight / (rows * columns));
}

// Level k + 1 of a map out of a level `size` texels across, of the same map or its parent's: the part of it that starts
// at (first_column, first_row), `columns` by `rows` of its texels to one.
void Reduce(const uint32_t* from, int size, int first_column, int first_row, int columns, int rows, uint32_t* to) {
    const int half = size / 2;
    for (int row = 0; row < half; ++row) {
        for (int column = 0; column < half; ++column) {
            const uint32_t* texel = from + (first_row + row * rows) * size + first_column + column * columns;
            to[row * half + column] = columns * rows == 1 ? *texel : Mean(texel, columns, rows, size);
        }
    }
}

// Where a tile lies in its parent along one axis: whether it spans all of it, or the second half.
struct Part {
    bool whole, second;
    Part(double tile_min, double tile_size, double parent_min, double parent_size)
        : whole(tile_size > 0.75 * parent_size), second(!whole && tile_min - parent_min > 0.25 * parent_size) {}
    int First(int size) const { return second ? size / 2 : 0; }
    int Step() const { return whole ? 2 : 1; }
};

// The levels of a tile's map after the first: the tile's part of its parent's map, or for a root tile the level before at
// half the size.
void FillLowerLevels(const ChTileMesh& tile, const ChTileNormalsVSG::Map& map) {
    uint32_t* level = map.texels->data();
    const uint32_t* parent_level = map.parent ? map.parent->texels->data() : nullptr;
    for (int size = kSize; size > 1; size /= 2) {
        uint32_t* next = level + size * size;
        if (parent_level) {
            const ChTileMesh& parent = *tile.parent;
            const Part east(tile.west, tile.width, parent.west, parent.width), north(tile.south, tile.height, parent.south, parent.height);
            Reduce(parent_level, size, east.First(size), north.First(size), east.Step(), north.Step(), next);
            parent_level += size * size;
        } else {
            Reduce(level, size, 0, 0, 2, 2, next);
        }
        level = next;
    }
}

}  // namespace

ChTileNormalsVSG::ChTileNormalsVSG(std::shared_ptr<const ChPlanetSurface> surface, const ChTilePlacement& placement)
    : m_surface(std::move(surface)), m_placement(placement), m_sunlight(m_surface) {}

void ChTileNormalsVSG::SetSunDirection(const ChVector3d& to_sun) {
    m_to_sun = to_sun.GetNormalized();
    m_maps.clear();
}

std::vector<std::shared_ptr<const ChTileNormalsVSG::Map>> ChTileNormalsVSG::Get(const std::vector<const ChTileMesh*>& tiles) {
    for (auto it = m_maps.begin(); it != m_maps.end();)
        it = it->second.expired() ? m_maps.erase(it) : std::next(it);

    std::vector<std::shared_ptr<const Map>> maps;
    std::vector<Request> requests;
    maps.reserve(tiles.size());
    for (const ChTileMesh* tile : tiles)
        maps.push_back(Find(*tile, requests));

    const int count = static_cast<int>(requests.size());
#pragma omp parallel for schedule(dynamic)
    for (int k = 0; k < count; ++k)
        Sample(*requests[k].tile, requests[k].map->texels->data());
    for (const Request& request : requests)
        FillLowerLevels(*request.tile, *request.map);
    return maps;
}

std::shared_ptr<const ChTileNormalsVSG::Map> ChTileNormalsVSG::Find(const ChTileMesh& tile, std::vector<Request>& requests) {
    auto& known = m_maps[std::make_tuple(tile.level, tile.west, tile.south)];
    if (auto map = known.lock())
        return map;

    vsg::Data::Properties properties(VK_FORMAT_A2B10G10R10_UNORM_PACK32);
    properties.mipLevels = static_cast<uint8_t>(kLevels);
    properties.allocatorType = vsg::ALLOCATOR_TYPE_NEW_DELETE;
    size_t count = 0;
    for (int size = kSize; size > 0; size /= 2)
        count += static_cast<size_t>(size) * size;
    auto map = std::make_shared<Map>();
    map->texels = vsg::uintArray2D::create(kSize, kSize, new uint32_t[count], properties);
    map->parent = tile.parent ? Find(*tile.parent, requests) : nullptr;
    known = map;
    requests.push_back({&tile, map});
    return map;
}

void ChTileNormalsVSG::Sample(const ChTileMesh& tile, uint32_t* texels) const {
    // Heights at the texels' centers, with a ring of texels around them for the slopes at the border
    const double step_lon = tile.width / kSize, step_lat = tile.height / kSize;
    const ChGeoGrid grid{tile.west - 0.5 * step_lon, tile.south - 0.5 * step_lat, step_lon, step_lat, kSize + 2, step_lat};
    std::vector<double> heights;
    m_surface->GetStaticElevationGrid(grid, heights);
    const std::vector<float> sunlight = m_to_sun ? m_sunlight.GetShares(grid, heights, *m_to_sun) : std::vector<float>(kSize * kSize, 1.0f);

    const double radius = m_surface->GetBody().GetRadius();
    std::vector<util::EnuFrame> meridians;  // on the equator, where north is the axis
    meridians.reserve(kSize);
    for (int column = 0; column < kSize; ++column)
        meridians.push_back(util::enuAt(tile.west + (column + 0.5) * step_lon, 0.0));
    for (int row = 0; row < kSize; ++row) {
        const double lat = util::deg2rad(std::clamp(tile.south + (row + 0.5) * step_lat, -90.0, 90.0));
        const double sin_lat = std::sin(lat), cos_lat = std::max(std::cos(lat), 1e-6);
        for (int column = 0; column < kSize; ++column) {
            const double* height = &heights[static_cast<size_t>(row + 1) * grid.n + column + 1];
            const double two_steps = 2.0 * (radius + *height) * util::deg2rad(1.0);
            const double slope_east = (height[1] - height[-1]) / (two_steps * step_lon * cos_lat);
            const double slope_north = (height[grid.n] - height[-grid.n]) / (two_steps * step_lat);
            const util::EnuFrame& meridian = meridians[column];
            const ChVector3d up = cos_lat * meridian.up + sin_lat * meridian.north, north = cos_lat * meridian.north - sin_lat * meridian.up;
            texels[row * kSize + column] = Pack(m_placement.ToOriginAxes(up - slope_east * meridian.east - slope_north * north).GetNormalized(), sunlight[row * kSize + column]);
        }
    }
}

}  // namespace planet
}  // namespace chrono
