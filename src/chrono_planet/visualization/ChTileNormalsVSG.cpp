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

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

namespace chrono {
namespace planet {

namespace {

constexpr int kSize = ChTileNormalsVSG::kSize;

// A texel is a unit normal and a share of sunlight in VK_FORMAT_A2B10G10R10_UNORM_PACK32.
uint32_t Pack(const ChVector3d& n, double sunlight) {
    auto component = [](double c) { return static_cast<uint32_t>(std::lround((std::clamp(c, -1.0, 1.0) + 1.0) * 511.5)); };
    return component(n.x()) | component(n.y()) << 10 | component(n.z()) << 20 | static_cast<uint32_t>(std::lround(3.0 * sunlight)) << 30;
}

// The mean of `columns` by `rows` texels.
uint32_t Mean(const uint32_t* texels, int columns, int rows, int row_length) {
    ChVector3d normal = VNULL;
    double sunlight = 0;
    for (int row = 0; row < rows; ++row) {
        for (int column = 0; column < columns; ++column) {
            const uint32_t texel = texels[row * row_length + column];
            auto component = [texel](int shift) { return (texel >> shift & 1023u) / 511.5 - 1.0; };
            normal += ChVector3d(component(0), component(10), component(20));
            sunlight += (texel >> 30) / 3.0;
        }
    }
    return Pack(normal / (rows * columns), sunlight / (rows * columns));
}

// The levels of a tile's map after the first: the part of its parent's map that the tile covers, or for a root tile the
// level before at half the size.
void FillLowerLevels(const ChTileMesh& tile, const ChTileNormalsVSG::Map& map) {
    uint32_t* level = map.texels->data();
    const uint32_t* from = map.parent ? map.parent->texels->data() : level;
    int columns = 2, rows = 2, east = 0, north = 0;  // texels to the mean of one, and which half of the parent's
    if (map.parent) {
        columns = tile.width < tile.parent->width ? 1 : 2;
        rows = 1;
        east = tile.west > tile.parent->west ? 1 : 0;
        north = tile.south > tile.parent->south ? 1 : 0;
    }
    for (int size = kSize; size > 1; size /= 2) {
        const int half = size / 2;
        uint32_t* to = level + size * size;
        for (int row = 0; row < half; ++row) {
            for (int column = 0; column < half; ++column) {
                const uint32_t* texel = from + (north * half + row * rows) * size + east * half + column * columns;
                to[row * half + column] = columns * rows == 1 ? *texel : Mean(texel, columns, rows, size);
            }
        }
        level = to;
        from += size * size;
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

    size_t count = 0;
    vsg::Data::Properties properties(VK_FORMAT_A2B10G10R10_UNORM_PACK32);
    properties.allocatorType = vsg::ALLOCATOR_TYPE_NEW_DELETE;
    properties.mipLevels = 0;
    for (int size = kSize; size > 0; size /= 2) {
        count += static_cast<size_t>(size) * size;
        ++properties.mipLevels;
    }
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
    const ChGeoGrid grid{tile.west - 0.5 * step_lon, tile.south - 0.5 * step_lat, step_lon, step_lat, kSize + 2, kSize + 2, step_lat};
    std::vector<double> heights;
    m_surface->GetStaticElevationGrid(grid, heights);
    const std::vector<float> sunlight = m_to_sun ? m_sunlight.GetShares(grid, heights, *m_to_sun) : std::vector<float>(kSize * kSize, 1.0f);

    std::vector<util::EnuFrame> meridians;  // on the equator, where north is the axis
    for (int column = 1; column <= kSize; ++column)
        meridians.push_back(util::enuAt(grid.GetLon(column), 0.0));
    for (int row = 0; row < kSize; ++row) {
        const double lat = std::clamp(grid.GetLat(row + 1), -90.0, 90.0), sin_lat = std::sin(util::deg2rad(lat)), cos_lat = util::cosLatClamped(lat);
        for (int column = 0; column < kSize; ++column) {
            const double* height = &heights[static_cast<size_t>(row + 1) * grid.nx + column + 1];
            const double two_degrees = 2.0 * util::metersPerDegree(m_surface->GetBody().GetRadius() + *height);
            const double slope_east = (height[1] - height[-1]) / (two_degrees * step_lon * cos_lat);
            const double slope_north = (height[grid.nx] - height[-grid.nx]) / (two_degrees * step_lat);
            const util::EnuFrame& meridian = meridians[column];
            const ChVector3d up = cos_lat * meridian.up + sin_lat * meridian.north, north = cos_lat * meridian.north - sin_lat * meridian.up;
            const ChVector3d normal = up - slope_east * meridian.east - slope_north * north;
            texels[row * kSize + column] = Pack(m_placement.FromPlanetDirection(normal).GetNormalized(), sunlight[row * kSize + column]);
        }
    }
}

}  // namespace planet
}  // namespace chrono
