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
#include <stdexcept>
#include <unordered_set>

#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/lod/QuadtreeTile.h"
#include "chrono_planet/lod/SphericalCoordinates.h"
#include "chrono_planet/lod/ChScreenSpaceLod.h"

namespace chrono {
namespace planet {

using Traits = SphericalTraits;

namespace {

// The active ring widens by one tile per this much altitude.
constexpr double kAltitudePerExtraTileM = 10000.0;
// Ring half-width bounds in tiles.
constexpr int kMinRingTiles = 2, kMaxRingTiles = 90;
// Tiles entirely below the camera's horizon are not refined. The horizon is taken on a sphere this far below both
// the camera and the tile's lowest point, so terrain up to that deep between them cannot wrongly hide a tile.
constexpr double kHorizonMarginM = 1000.0;
// Keeps root add/remove events distinct from per-tile mesh changes in GetMeshSetVersion().
constexpr unsigned long long kRootVersionStride = 1000003ULL;

}  // namespace

// The streaming state: the root ring, the per-root trees.
struct ChPlanetQuadtree::Impl {
    Impl(std::shared_ptr<const ChPlanetSurface> surface, int view_range)
        : m_surface(std::move(surface)),
          m_radius(m_surface->GetBody().GetRadius()),
          m_tile_size(m_surface->GetLevelOfDetail().GetRootTileSize()),
          m_view_range(view_range) {
        // Changes made before the quadtree existed are already in the tiles it builds.
        ChGeoRegion ignored;
        m_seen_version = m_surface->GetFilterChain()->GetChanges(0, ignored);
    }

    void Step(const ChVector3d& camera);
    int Invalidate(const ChGeoRegion& region);
    void PollChanges();

    std::shared_ptr<const ChPlanetSurface> m_surface;
    double m_radius;          // body radius
    double m_tile_size;       // root tile side, degrees
    int m_view_range;         // ring half-width in tiles at ground level
    std::shared_ptr<const ChLodCriterion> m_criterion = chrono_types::make_shared<ChScreenSpaceLod>();  // when tiles split and merge
    bool m_criterion_set = false;     // by the caller, with SetLodCriterion
    int m_min_zoom = 0;               // tiles above the horizon split to at least this zoom
    int m_max_zoom = 17;              // tiles never split past this zoom

    LodParams Lod() const {
        const double root_width = m_tile_size * CH_PI / 180.0 * m_radius;
        return {m_criterion.get(), root_width, kHorizonMarginM, m_radius, m_min_zoom, m_max_zoom};
    }
    std::uint64_t m_seen_version = 0;  // latest filter change already in the tiles
    long long m_rebuilt = 0;           // tiles rebuilt for changes
    ChVector3d m_camera;      // position at the last Update
    std::unordered_map<TileKey, std::unique_ptr<QuadtreeTile>> m_tiles;
    unsigned long long m_root_version = 0;  // bumped when a root tile is added or removed
};

namespace {
}  // namespace

ChPlanetQuadtree::ChPlanetQuadtree(std::shared_ptr<const ChPlanetSurface> surface, int view_range_tiles) {
    if (!surface)
        throw std::invalid_argument("ChPlanetQuadtree: null surface");
    m_impl = std::make_unique<Impl>(std::move(surface), view_range_tiles);
}

ChPlanetQuadtree::~ChPlanetQuadtree() = default;

void ChPlanetQuadtree::Update(const ChVector3d& camera) {
    m_impl->Step(camera);
    m_impl->PollChanges();
}

void ChPlanetQuadtree::Impl::PollChanges() {
    ChGeoRegion changed;
    const std::uint64_t latest = m_surface->GetFilterChain()->GetChanges(m_seen_version, changed);
    if (latest > m_seen_version) {
        m_seen_version = latest;
        Invalidate(changed);
    }
}

int ChPlanetQuadtree::Impl::Invalidate(const ChGeoRegion& region) {
    if (region.IsEmpty())
        return 0;
    int rebuilt = 0;
    for (auto& p : m_tiles)
        rebuilt += p.second->invalidate(region.min_lon, region.min_lat, region.max_lon, region.max_lat, region.max_spacing);
    m_rebuilt += rebuilt;
    return rebuilt;
}

void ChPlanetQuadtree::Impl::Step(const ChVector3d& camera) {
    m_camera = camera;

    const util::LonLat cam = util::lonLatOf(camera.x(), camera.y(), camera.z());
    const auto [centreX, centreY] = Traits::computeTileIndices({cam.lon, cam.lat}, m_tile_size);

    // Widen the active ring with altitude.
    const int extraTiles = static_cast<int>(std::ceil((camera.Length() - m_radius) / kAltitudePerExtraTileM));
    const int range = std::clamp(m_view_range + extraTiles, kMinRingTiles, kMaxRingTiles);

    const int nLon = Traits::tilesAroundEquator(m_tile_size), nLat = Traits::tilesPoleToPole(m_tile_size);

    std::unordered_set<TileKey> needed;
    for (int dy = -range; dy <= range; ++dy) {
        const int y = centreY + dy;
        if (y < 0 || y >= nLat) {
            continue;
        }
        // Tiles narrow toward the poles, so a row there needs more of them each side to reach as far over the
        // ground; the row that touches a pole meets the camera's meridian from every longitude.
        const double nearLatDeg = std::min(std::abs(y * m_tile_size - 90.0), std::abs((y + 1) * m_tile_size - 90.0));
        const bool polar = y == 0 || y == nLat - 1;
        const int rangeLon = polar ? nLon / 2 : std::min(nLon / 2, static_cast<int>(std::ceil(range / util::cosLatClamped(nearLatDeg))));
        for (int dx = -rangeLon; dx <= rangeLon; ++dx) {
            const TileKey key{((centreX + dx) % nLon + nLon) % nLon, y};
            needed.insert(key);
            if (m_tiles.count(key)) {
                continue;
            }
            const auto [cLon, cLat] = Traits::tileCenterPosition(key, m_tile_size);
            const double half = m_tile_size * 0.5;
            m_tiles[key] = std::make_unique<QuadtreeTile>(Spherical::Boundary{cLon, cLat, half, half}, m_surface);
            m_root_version++;
        }
    }

    for (auto it = m_tiles.begin(); it != m_tiles.end();) {
        if (needed.count(it->first)) {
            ++it;
            continue;
        }
        it = m_tiles.erase(it);
        m_root_version++;
    }

    const LodParams lod = Lod();
    for (auto& p : m_tiles) {
        p.second->updateLOD(camera, lod);
    }

}

int ChPlanetQuadtree::Invalidate(const ChGeoRegion& region) {
    return m_impl->Invalidate(region);
}

long long ChPlanetQuadtree::GetNumRebuiltTiles() const {
    return m_impl->m_rebuilt;
}

void ChPlanetQuadtree::SetLodCriterion(std::shared_ptr<const ChLodCriterion> criterion) {
    if (!criterion)
        throw std::invalid_argument("ChPlanetQuadtree::SetLodCriterion: null criterion");
    m_impl->m_criterion = std::move(criterion);
    m_impl->m_criterion_set = true;
}

void ChPlanetQuadtree::SetViewport(double fov, int viewport_height, double max_pixels) {
    if (!m_impl->m_criterion_set)
        m_impl->m_criterion = chrono_types::make_shared<ChScreenSpaceLod>(fov, viewport_height, max_pixels);
}

bool ChPlanetQuadtree::HasDefaultLodCriterion() const {
    return !m_impl->m_criterion_set;
}

std::shared_ptr<const ChLodCriterion> ChPlanetQuadtree::GetLodCriterion() const {
    return m_impl->m_criterion;
}

void ChPlanetQuadtree::SetMinZoom(int zoom) {
    if (zoom < 0)
        throw std::invalid_argument("ChPlanetQuadtree::SetMinZoom: must not be negative");
    m_impl->m_min_zoom = zoom;
}

int ChPlanetQuadtree::GetMinZoom() const {
    return m_impl->m_min_zoom;
}

void ChPlanetQuadtree::SetMaxZoom(int zoom) {
    if (zoom < 0)
        throw std::invalid_argument("ChPlanetQuadtree::SetMaxZoom: must not be negative");
    m_impl->m_max_zoom = zoom;
}

int ChPlanetQuadtree::GetMaxZoom() const {
    return m_impl->m_max_zoom;
}

int ChPlanetQuadtree::GetNumRootTiles() const {
    return static_cast<int>(m_impl->m_tiles.size());
}

std::shared_ptr<const ChPlanetSurface> ChPlanetQuadtree::GetSurface() const {
    return m_impl->m_surface;
}

std::vector<const ChTileMesh*> ChPlanetQuadtree::GetMeshes() const {
    std::vector<const ChTileMesh*> out;
    for (const auto& p : m_impl->m_tiles) {
        for (const auto& kv : p.second->getMeshes()) {
            if (!kv.first->isDivided()) {
                out.push_back(&kv.second);  // divided nodes keep a hidden mesh
            }
        }
    }
    std::sort(out.begin(), out.end(), [](const ChTileMesh* a, const ChTileMesh* b) { return a->id < b->id; });
    return out;
}

std::optional<double> ChPlanetQuadtree::GetElevation(double lon_deg, double lat_deg, int zoom) const {
    const auto [x, y] = Traits::computeTileIndices({lon_deg, lat_deg}, m_impl->m_tile_size);
    const auto it = m_impl->m_tiles.find(TileKey{x, y});
    if (it == m_impl->m_tiles.end()) {
        return std::nullopt;
    }
    return it->second->getElevation({lon_deg, lat_deg}, zoom);
}

unsigned long long ChPlanetQuadtree::GetMeshSetVersion() const {
    unsigned long long v = m_impl->m_root_version * kRootVersionStride;
    for (const auto& p : m_impl->m_tiles) {
        v += p.second->meshSetVersion();
    }
    return v;
}

ChVector3d ChPlanetQuadtree::GetCameraPosition() const {
    return m_impl->m_camera;
}

ChVector2d ChPlanetQuadtree::GetCameraLonLat() const {
    const ChVector3d& c = m_impl->m_camera;
    const util::LonLat ll = util::lonLatOf(c.x(), c.y(), c.z());
    return ChVector2d(ll.lon, ll.lat);
}

double ChPlanetQuadtree::GetCameraElevation() const {
    return m_impl->m_camera.Length() - m_impl->m_radius;
}

}  // namespace planet
}  // namespace chrono
