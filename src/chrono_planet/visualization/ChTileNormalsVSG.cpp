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

#include "chrono_planet/core/ParallelFor.h"
#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/visualization/ChTileNormalsVSG.h"

namespace chrono {
namespace planet {

namespace {

constexpr int kSize = ChTileNormalsVSG::kSize, kBorder = ChTileNormalsVSG::kBorder, kTexels = ChTileNormalsVSG::kTexels;
constexpr int kSquare = ChTileNormalsVSG::kSquare;
constexpr int kBrightnessSize = ChTileNormalsVSG::kBrightnessSize, kBrightnessBorder = ChTileNormalsVSG::kBrightnessBorder, kBrightnessTexels = ChTileNormalsVSG::kBrightnessTexels;

// The second level has half the border, in whole texels of the parent's map
static_assert(kBrightnessBorder >= 2 && kBrightnessBorder % 2 == 0, "the border of a map is an even number of texels");
static_assert(kSize % kSquare == 0 && kBorder % kSquare == 0, "a map and its border are whole squares");

// A texel is a unit normal and a share of sunlight in VK_FORMAT_A2B10G10R10_UNORM_PACK32.
uint32_t Pack(const ChVector3d& n, double sunlight) {
    auto component = [](double c) { return static_cast<uint32_t>(std::lround((std::clamp(c, -1.0, 1.0) + 1.0) * 511.5)); };
    return component(n.x()) | component(n.y()) << 10 | component(n.z()) << 20 | static_cast<uint32_t>(std::lround(3.0 * sunlight)) << 30;
}

// A texel of brightness is VK_FORMAT_R16_UNORM.
uint16_t Pack(float brightness) {
    const double share = brightness > 0 ? std::min(brightness / ChTileNormalsVSG::kMaxBrightness, 1.0) : 0.0;
    return static_cast<uint16_t>(std::lround(share * 65535));
}

// A map of `size` texels a side, with every level under it.
template <typename Array>
vsg::ref_ptr<Array> MakeLevels(int size, VkFormat format) {
    size_t count = 0;
    vsg::Data::Properties properties(format);
    properties.allocatorType = vsg::ALLOCATOR_TYPE_NEW_DELETE;
    properties.mipLevels = 0;
    for (int level = size; level > 0; level /= 2) {
        count += static_cast<size_t>(level) * level;
        ++properties.mipLevels;
    }
    return Array::create(size, size, new typename Array::value_type[count], properties);
}

// The mean of `columns` by `rows` texels.
uint16_t Mean(const uint16_t* texels, int columns, int rows, int row_length) {
    unsigned int sum = 0;
    for (int row = 0; row < rows; ++row)
        for (int column = 0; column < columns; ++column)
            sum += texels[row * row_length + column];
    return static_cast<uint16_t>((sum + rows * columns / 2) / (rows * columns));
}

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

// The second level of a tile's map of `size` texels a side, from the first level of its parent's: the parent's texels over
// the tile and `border` / 2 past it. Along a side that the parent was split across, they are the texels of this level.
// Along one that it was not, two of them make one.
template <typename Texel>
void FillFromParent(const ChTileMesh& tile, const Texel* parent, Texel* level, int size, int border) {
    const int half = size / 2, half_texels = size / 2 - border;
    const bool narrower = tile.width < tile.parent->width;
    const int first_column = narrower ? border / 2 + (tile.west > tile.parent->west ? half_texels : 0) : 0;
    const int first_row = border / 2 + (tile.south > tile.parent->south ? half_texels : 0);
    for (int row = 0; row < half; ++row) {
        for (int column = 0; column < half; ++column) {
            const Texel* texel = parent + (first_row + row) * size + first_column + (narrower ? column : 2 * column);
            level[row * half + column] = narrower ? *texel : Mean(texel, 2, 1, size);
        }
    }
}

// The levels of a tile's map after the first. `parent` is the map of the tile above it, if there is one.
template <typename Texel>
void FillLowerLevels(const ChTileMesh& tile, Texel* map, const Texel* parent, int map_size, int border) {
    Texel* from = map;
    for (int size = map_size; size > 1; size /= 2) {
        const int half = size / 2;
        Texel* to = from + size * size;
        if (size == map_size && parent) {
            FillFromParent(tile, parent, to, map_size, border);
        } else {
            for (int row = 0; row < half; ++row)
                for (int column = 0; column < half; ++column)
                    to[row * half + column] = Mean(from + 2 * row * size + 2 * column, 2, 2, size);
        }
        from = to;
    }
}

// A value between those of a square grid of `size` a side, at a column and row of it that may lie past its sides.
double Interpolate(const std::vector<float>& values, int size, double column, double row) {
    const double x = std::clamp(column, 0.0, size - 1.0), y = std::clamp(row, 0.0, size - 1.0);
    const int i = std::min(static_cast<int>(x), size - 2), j = std::min(static_cast<int>(y), size - 2);
    const float* corner = &values[static_cast<size_t>(j) * size + i];
    const double west = x - i;
    const double south = (1.0 - west) * corner[0] + west * corner[1], north = (1.0 - west) * corner[size] + west * corner[size + 1];
    return util::lerp(south, north, y - j);
}

}  // namespace

ChTileNormalsVSG::ChTileNormalsVSG(std::shared_ptr<const ChPlanetSurface> surface, const ChTilePlacement& placement)
    : m_surface(std::move(surface)),
      m_placement(placement),
      m_sunlight(m_surface),
      m_even(vsg::ushortArray2D::create(1, 1, Pack(1.0f), vsg::Data::Properties{VK_FORMAT_R16_UNORM})) {}

void ChTileNormalsVSG::SetSunDirection(const ChVector3d& to_sun) {
    m_to_sun = to_sun.GetNormalized();
    m_maps.clear();
}

void ChTileNormalsVSG::SetBrightness(std::shared_ptr<const ChGroundBrightness> brightness) {
    m_brightness = std::move(brightness);
    m_maps.clear();
}

std::vector<std::shared_ptr<const ChTileNormalsVSG::Map>> ChTileNormalsVSG::Get(const std::vector<const ChTileMesh*>& tiles) {
    for (auto it = m_maps.begin(); it != m_maps.end();)
        it = it->second.expired() ? m_maps.erase(it) : std::next(it);

    std::vector<std::shared_ptr<const Map>> maps;
    std::vector<Request> requests;
    for (const ChTileMesh* tile : tiles)
        maps.push_back(Find(*tile, requests));
    m_num_built += static_cast<long long>(requests.size());

    ParallelFor(static_cast<int>(requests.size()), [&](int k) { Sample(*requests[k].tile, *requests[k].map); });
    for (const Request& request : requests) {
        const Map& map = *request.map;
        FillLowerLevels(*request.tile, map.texels->data(), map.parent ? map.parent->texels->data() : nullptr, kSize, kBorder);
        if (m_brightness)
            FillLowerLevels(*request.tile, map.brightness->data(), map.parent ? map.parent->brightness->data() : nullptr, kBrightnessSize, kBrightnessBorder);
    }
    return maps;
}

std::shared_ptr<const ChTileNormalsVSG::Map> ChTileNormalsVSG::Find(const ChTileMesh& tile, std::vector<Request>& requests) {
    auto& known = m_maps[std::make_tuple(tile.level, tile.west, tile.south)];
    if (auto map = known.lock())
        return map;

    auto map = std::make_shared<Map>();
    map->texels = MakeLevels<vsg::uintArray2D>(kSize, VK_FORMAT_A2B10G10R10_UNORM_PACK32);
    map->brightness = m_brightness ? MakeLevels<vsg::ushortArray2D>(kBrightnessSize, VK_FORMAT_R16_UNORM) : m_even;
    map->parent = tile.parent ? Find(*tile.parent, requests) : nullptr;
    known = map;
    requests.push_back({&tile, map});
    return map;
}

void ChTileNormalsVSG::Sample(const ChTileMesh& tile, Map& map) const {
    uint32_t* texels = map.texels->data();
    // The texels' centers. The spacing is the step in latitude, the same for every tile of a level, so that tiles agree on
    // the ground they both hold
    const double step_lon = tile.width / kTexels, step_lat = tile.height / kTexels;
    const ChGeoGrid centers{tile.west - (kBorder - 0.5) * step_lon, tile.south - (kBorder - 0.5) * step_lat, step_lon, step_lat, kSize, kSize, step_lat};
    // Heights there and around: a ring of samples for the slopes of the outermost texels
    const ChGeoGrid grid{centers.GetLon(-1), centers.GetLat(-1), step_lon, step_lat, kSize + 2, kSize + 2, step_lat};
    std::vector<double> heights;
    m_surface->GetStaticElevationGrid(grid, heights);

    // The squares of texels that sunlight and brightness are found for: their centers
    const double square_lon = tile.width / kBrightnessTexels, square_lat = tile.height / kBrightnessTexels;
    const double first_lon = tile.west - (kBrightnessBorder - 0.5) * square_lon, first_lat = tile.south - (kBrightnessBorder - 0.5) * square_lat;
    const ChGeoGrid squares{first_lon, first_lat, square_lon, square_lat, kBrightnessSize, kBrightnessSize, square_lat};
    std::vector<float> sunlight;
    if (m_to_sun) {
        std::vector<double> sunward_heights;
        m_surface->GetStaticElevationGrid(ChTileSunlight::GetHeightGrid(squares, *m_to_sun), sunward_heights);
        sunlight = m_sunlight.GetShares(squares, sunward_heights, *m_to_sun);
    }
    // Where a texel is among the squares: its column or row there
    auto among_squares = [](int texel) { return (texel + 0.5) / kSquare - 0.5; };

    std::vector<util::EnuFrame> meridians;  // on the equator, where north is the axis
    for (int column = 0; column < kSize; ++column)
        meridians.push_back(util::enuAt(centers.GetLon(column), 0.0));
    for (int row = 0; row < kSize; ++row) {
        const double lat = std::clamp(centers.GetLat(row), -90.0, 90.0), sin_lat = std::sin(util::deg2rad(lat)), cos_lat = util::cosLatClamped(lat);
        for (int column = 0; column < kSize; ++column) {
            const double* height = &heights[static_cast<size_t>(row + 1) * grid.nx + column + 1];
            const double two_degrees = 2.0 * util::metersPerDegree(m_surface->GetBody().GetRadius() + *height);
            const double slope_east = (height[1] - height[-1]) / (two_degrees * step_lon * cos_lat);
            const double slope_north = (height[grid.nx] - height[-grid.nx]) / (two_degrees * step_lat);
            const util::EnuFrame& meridian = meridians[column];
            const ChVector3d up = cos_lat * meridian.up + sin_lat * meridian.north, north = cos_lat * meridian.north - sin_lat * meridian.up;
            const ChVector3d normal = up - slope_east * meridian.east - slope_north * north;
            const double share = m_to_sun ? Interpolate(sunlight, kBrightnessSize, among_squares(column), among_squares(row)) : 1.0;
            texels[row * kSize + column] = Pack(m_placement.FromPlanetDirection(normal).GetNormalized(), share);
        }
    }

    if (m_brightness) {
        std::vector<float> brightness;
        m_brightness->GetBrightness(squares, brightness);
        std::transform(brightness.begin(), brightness.end(), map.brightness->data(), [](float value) { return Pack(value); });
    }
}

}  // namespace planet
}  // namespace chrono
