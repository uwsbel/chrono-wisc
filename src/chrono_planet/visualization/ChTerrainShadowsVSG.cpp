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
#include <chrono>
#include <cmath>

#include "chrono/utils/ChOpenMP.h"

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/visualization/ChTerrainShadowsVSG.h"

namespace chrono {
namespace planet {

namespace {

// A square of ground that spans more longitude than this (degrees) is too near a pole for a lattice of longitude and
// latitude to cover it evenly.
constexpr double kWidestDeg = 2.0;

}  // namespace

long ChTerrainShadowsVSG::ChunkOf(long sample) {
    return static_cast<long>(std::floor(static_cast<double>(sample) / kChunkSamples));
}

ChTerrainShadowsVSG::ChTerrainShadowsVSG(std::shared_ptr<const ChPlanetSurface> surface,
                                         const ChTilePlacement& placement,
                                         vsg::ref_ptr<vsg3d::ChShadowHeightsVSG> heights,
                                         double side)
    : m_surface(std::move(surface)), m_placement(placement), m_heights(std::move(heights)), m_side(side), m_sunlight(m_surface) {
    // Samples as far apart as the texels, at the latitude of the system's origin
    double lon, lat;
    m_placement.ToLonLat(VNULL, lon, lat);
    m_step_lat = m_side / m_heights->GetSize() / m_surface->GetBody().GetMetersPerDegree();
    m_step_lon = m_step_lat / util::cosLatClamped(lat);
    // One thread is enough for a map that is due once in 64 m. More of them would be a pool of OpenMP threads beside the
    // simulation's, and with more such threads than processors those of the simulation sleep between its loops
    m_thread.Start([] { ChOMP::SetNumThreads(1); });
}

void ChTerrainShadowsVSG::Follow(const ChVector3d& point, const ChVector3d& to_sun) {
    if (m_building.valid() && m_building.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const Map map = m_building.get();
        if (!map.texels.empty())
            m_heights->Set(map.texels, map.corner, m_side);
    }
    if (m_building.valid())
        return;

    // The middle of the map is on a lattice, an eighth of the side apart, and moves when the point is closer to another
    const double apart = m_side / 8;
    const bool near_middle = m_center && std::abs(point.x() - m_center->x()) <= apart && std::abs(point.y() - m_center->y()) <= apart;
    if (near_middle && to_sun == m_to_sun) {
        m_asked.reset();
        return;
    }

    // A point that sweeps over the ground asks for another map before the last one would be done: none is found until
    // it has asked for the same one for a while
    const ChVector2d asked(std::round(point.x() / apart) * apart, std::round(point.y() / apart) * apart);
    const auto now = std::chrono::steady_clock::now();
    if (!m_asked || !(*m_asked == asked)) {
        m_asked = asked;
        m_asked_at = now;
    }
    if (std::chrono::duration<double>(now - m_asked_at).count() < kRest)
        return;
    m_asked.reset();
    m_center = asked;
    m_to_sun = to_sun;
    m_building = m_thread.Start([this, center = *m_center, to_sun] { return Build(center, to_sun); });
}

ChTerrainShadowsVSG::Map ChTerrainShadowsVSG::Build(const ChVector2d& center, const ChVector3d& to_sun) {
    const int size = m_heights->GetSize();
    const double texel = m_side / size;
    Map map;
    map.corner = center - ChVector2d(0.5 * m_side, 0.5 * m_side);

    // The samples under the square, and one more on every side
    double west = 1e300, east = -1e300, south = 1e300, north = -1e300;
    for (double across : {0.0, 0.5, 1.0}) {
        for (double along : {0.0, 0.5, 1.0}) {
            double lon, lat;
            m_placement.ToLonLat(ChVector3d(map.corner.x() + across * m_side, map.corner.y() + along * m_side, 0), lon, lat);
            west = std::min(west, lon), east = std::max(east, lon), south = std::min(south, lat), north = std::max(north, lat);
        }
    }
    if (east - west > kWidestDeg)
        return map;
    auto sample_before = [](double degrees, double step) { return static_cast<long>(std::floor(degrees / step)) - 1; };
    const ChunkPlace first(ChunkOf(sample_before(west, m_step_lon)), ChunkOf(sample_before(south, m_step_lat)));
    const ChunkPlace last(ChunkOf(sample_before(east, m_step_lon) + 3), ChunkOf(sample_before(north, m_step_lat) + 3));

    // Their chunks: those of the map before, as far as it has them, and the others anew
    if (!(to_sun == m_chunk_sun))
        m_chunks.clear();
    m_chunk_sun = to_sun;
    Chunks chunks;
    std::vector<ChunkPlace> missing;
    for (long row = first.second; row <= last.second; ++row) {
        for (long column = first.first; column <= last.first; ++column) {
            const auto kept = m_chunks.find({column, row});
            if (kept != m_chunks.end())
                chunks[{column, row}] = kept->second;
            else
                missing.push_back({column, row});
        }
    }
    for (const ChunkPlace& place : missing)
        chunks[place] = BuildChunk(place, to_sun);
    m_chunks = chunks;

    // The top of the shadow at a sample of the lattice: its elevation and blur
    auto top_at = [&chunks](long column, long row) {
        const ChunkPlace place(ChunkOf(column), ChunkOf(row));
        const Chunk& chunk = *chunks.at(place);
        const size_t k = static_cast<size_t>(row - place.second * kChunkSamples) * kChunkSamples + (column - place.first * kChunkSamples);
        return ChVector2d(chunk.elevations[k], chunk.blurs[k]);
    };

    // A texel has the top between the samples around its middle, at the height where the system has it
    map.texels.resize(static_cast<size_t>(size) * size);
    for (int j = 0; j < size; ++j) {
        for (int i = 0; i < size; ++i) {
            double lon, lat;
            m_placement.ToLonLat(ChVector3d(map.corner.x() + (i + 0.5) * texel, map.corner.y() + (j + 0.5) * texel, 0), lon, lat);
            const double x = lon / m_step_lon, y = lat / m_step_lat;
            const long column = static_cast<long>(std::floor(x)), row = static_cast<long>(std::floor(y));
            const ChVector2d south_top = top_at(column, row) + (x - column) * (top_at(column + 1, row) - top_at(column, row));
            const ChVector2d north_top = top_at(column, row + 1) + (x - column) * (top_at(column + 1, row + 1) - top_at(column, row + 1));
            const ChVector2d top = south_top + (y - row) * (north_top - south_top);
            map.texels[static_cast<size_t>(j) * size + i].set(static_cast<float>(m_placement.FromLonLat(lon, lat, top.x()).z()), static_cast<float>(top.y()));
        }
    }
    return map;
}

std::shared_ptr<const ChTerrainShadowsVSG::Chunk> ChTerrainShadowsVSG::BuildChunk(const ChunkPlace& place, const ChVector3d& to_sun) const {
    const ChGeoGrid samples{place.first * kChunkSamples * m_step_lon, place.second * kChunkSamples * m_step_lat, m_step_lon, m_step_lat, kChunkSamples, kChunkSamples, m_step_lat};
    const ChGeoGrid grid = ChTileSunlight::GetHeightGrid(samples, to_sun);
    std::vector<double> heights;
    m_surface->GetStaticElevationGrid(grid, heights);
    const std::vector<ChTileSunlight::ShadowTop> tops = m_sunlight.GetShadowTops(samples, heights, to_sun);

    // The samples are among the heights, which go on past them
    const int first_column = static_cast<int>(std::lround((samples.lon0 - grid.lon0) / m_step_lon)), first_row = static_cast<int>(std::lround((samples.lat0 - grid.lat0) / m_step_lat));
    auto chunk = std::make_shared<Chunk>();
    chunk->elevations.reserve(tops.size());
    chunk->blurs.reserve(tops.size());
    for (int row = 0; row < kChunkSamples; ++row) {
        for (int column = 0; column < kChunkSamples; ++column) {
            const ChTileSunlight::ShadowTop& top = tops[static_cast<size_t>(row) * kChunkSamples + column];
            const double ground = heights[static_cast<size_t>(first_row + row) * grid.nx + first_column + column];
            chunk->elevations.push_back(static_cast<float>(ground + top.height));
            chunk->blurs.push_back(top.blur);
        }
    }
    return chunk;
}

}  // namespace planet
}  // namespace chrono
