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
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/lod/QuadtreeTile.h"
#include "chrono_planet/lod/ChScreenSpaceLod.h"

namespace chrono {
namespace planet {

namespace {

// The active ring widens by one tile per this much altitude.
constexpr double kAltitudePerExtraTileM = 10000.0;
// Ring half-width bounds in tiles.
constexpr int kMinRingTiles = 2, kMaxRingTiles = 90;
// Tiles entirely below the camera's horizon are not refined. The horizon is taken on a sphere this far below both
// the camera and the tile's lowest point, so terrain up to that deep between them cannot wrongly hide a tile.
constexpr double kHorizonMarginM = 1000.0;

// Where a tile is in its parent's shape, over the distance at which the parent splits: a little before it, as the
// parent's distance is that of its nearest point on a smooth globe.
constexpr double kMorphEnd = 0.97;
// Bounds on where the change of shape starts, over where it ends.
constexpr double kLongestMorph = 0.6, kShortestMorph = 0.9;

// A root tile's place in the grid of root tiles: x counted east, wrapping round the body, and y counted north from the
// south pole.
struct TileKey {
    int x, y;
    bool operator==(const TileKey& other) const { return x == other.x && y == other.y; }
};

struct TileKeyHash {
    std::size_t operator()(const TileKey& key) const { return std::hash<int>()(key.x) ^ (std::hash<int>()(key.y) << 1); }
};

// Root tiles around the equator and from pole to pole. The tile size divides 180 degrees (ChLevelOfDetail).
int tilesAroundEquator(double tileSizeDeg) {
    return static_cast<int>(std::round(360.0 / tileSizeDeg));
}
int tilesPoleToPole(double tileSizeDeg) {
    return static_cast<int>(std::round(180.0 / tileSizeDeg));
}

// The root tile that holds a point.
TileKey rootTileAt(double lonDeg, double latDeg, double tileSizeDeg) {
    const int nLon = tilesAroundEquator(tileSizeDeg), nLat = tilesPoleToPole(tileSizeDeg);
    const int x = static_cast<int>(std::floor(util::wrapLongitude(lonDeg) / tileSizeDeg));
    const int y = static_cast<int>(std::floor((latDeg + 90.0) / tileSizeDeg));
    return {(x % nLon + nLon) % nLon, std::clamp(y, 0, nLat - 1)};
}

// Pixels per radian at the center of a view, from its vertical field of view (radians) and height (pixels).
double pixelsPerRadian(double fov, int viewportHeight) {
    return 0.5 * viewportHeight / std::tan(0.5 * fov);
}

// The narrowest vertical field of view (radians) whose resolution tiles outside the view are refined for.
constexpr double kAsideFov = CH_PI_4;

// The rectangle a root tile covers.
TileBounds rootTileBounds(const TileKey& key, double tileSizeDeg) {
    const double half = tileSizeDeg * 0.5;
    return {util::wrapLongitude((key.x + 0.5) * tileSizeDeg), (key.y + 0.5) * tileSizeDeg - 90.0, half, half};
}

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
        m_seen_version = m_surface->GetChanges(0, ignored);
    }

    void Step(const ChVector3d& camera);
    int Invalidate(const ChGeoRegion& region);
    void PollChanges();

    std::shared_ptr<const ChPlanetSurface> m_surface;
    double m_radius;          // body radius
    double m_tile_size;       // root tile side, degrees
    int m_view_range;         // ring half-width in tiles at ground level
    std::shared_ptr<const ChLodCriterion> m_criterion = chrono_types::make_shared<ChScreenSpaceLod>();  // when tiles split and merge
    double m_fov = CH_PI_4;           // vertical field of view of the view (radians)
    int m_viewport_height = 1080;     // height of the view (pixels)
    ViewCone m_view;                  // where the view looks
    int m_min_zoom = 0;               // tiles above the horizon split to at least this zoom
    int m_max_zoom = 19;              // tiles never split past this zoom

    LodParams Lod() const {
        const double root_width = util::deg2rad(m_tile_size) * m_radius;
        return {m_criterion.get(),
                root_width,
                pixelsPerRadian(m_fov, m_viewport_height),
                pixelsPerRadian(std::max(m_fov, kAsideFov), m_viewport_height),
                m_view,
                m_radius,
                kHorizonMarginM,
                m_min_zoom,
                m_max_zoom};
    }
    std::uint64_t m_seen_version = 0;  // latest filter change already in the tiles
    std::atomic<long long> m_rebuilt{0};  // tiles rebuilt for changes
    ChVector3d m_camera;      // position at the last Update
    std::unordered_map<TileKey, std::unique_ptr<QuadtreeTile>, TileKeyHash> m_tiles;
    std::atomic<int> m_num_roots{0};            // entries of m_tiles
    unsigned long long m_mesh_set_version = 0;  // bumped when the meshes of GetMeshes change
};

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
    const std::uint64_t latest = m_surface->GetChanges(m_seen_version, changed);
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
    if (rebuilt > 0)
        m_mesh_set_version++;
    return rebuilt;
}

void ChPlanetQuadtree::Impl::Step(const ChVector3d& camera) {
    m_camera = camera;

    const util::LonLat cam = util::lonLatOf(camera.x(), camera.y(), camera.z());
    const auto [centreX, centreY] = rootTileAt(cam.lon, cam.lat, m_tile_size);

    // Widen the active ring with altitude.
    const int extraTiles = static_cast<int>(std::ceil((camera.Length() - m_radius) / kAltitudePerExtraTileM));
    const int range = std::clamp(m_view_range + extraTiles, kMinRingTiles, kMaxRingTiles);

    const int nLon = tilesAroundEquator(m_tile_size), nLat = tilesPoleToPole(m_tile_size);

    bool changed = false;
    std::unordered_set<TileKey, TileKeyHash> needed;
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
            m_tiles[key] = std::make_unique<QuadtreeTile>(rootTileBounds(key, m_tile_size), m_surface);
            changed = true;
        }
    }

    for (auto it = m_tiles.begin(); it != m_tiles.end();) {
        if (needed.count(it->first)) {
            ++it;
            continue;
        }
        it = m_tiles.erase(it);
        changed = true;
    }

    m_num_roots = static_cast<int>(m_tiles.size());

    const LodParams lod = Lod();
    for (auto& p : m_tiles) {
        changed = p.second->updateLOD(camera, lod) || changed;
    }
    if (changed)
        m_mesh_set_version++;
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
}

void ChPlanetQuadtree::SetViewport(double fov, int viewport_height) {
    if (!(fov > 0 && fov < CH_PI) || viewport_height <= 0)
        throw std::invalid_argument("ChPlanetQuadtree::SetViewport: needs a field of view in (0, pi) and a positive viewport height");
    m_impl->m_fov = fov;
    m_impl->m_viewport_height = viewport_height;
}

void ChPlanetQuadtree::SetViewCone(const ChVector3d& axis, double half_angle) {
    if (!(axis.Length() > 0) || !(half_angle > 0))
        throw std::invalid_argument("ChPlanetQuadtree::SetViewCone: needs an axis and a positive half angle");
    m_impl->m_view = {axis.GetNormalized(), half_angle};
}

std::shared_ptr<const ChLodCriterion> ChPlanetQuadtree::GetLodCriterion() const {
    return m_impl->m_criterion;
}

ChMorphRange ChPlanetQuadtree::GetMorphRange(int level) const {
    const LodParams lod = m_impl->Lod();
    // Tiles of these levels are drawn at any distance
    if (level <= lod.minLevel)
        return {};
    const double parent_split = lod.criterion->GetSplitDistance(lodTileOfLevel(level - 1, lod));
    if (!(parent_split > 0))
        return {};

    // Finer tiles reach a diagonal of their parent past the distance at which that splits. They meet this level's tiles
    // in their own shape up to there, if that leaves room for the change.
    const ChLodTile tile = lodTileOfLevel(level, lod);
    const double finer_reach = level < lod.maxLevel ? lod.criterion->GetSplitDistance(tile) + CH_SQRT_2 * tile.width : 0;
    ChMorphRange range;
    range.end = kMorphEnd * parent_split;
    range.start = std::clamp(finer_reach, kLongestMorph * range.end, kShortestMorph * range.end);
    return range;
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
    return m_impl->m_num_roots;
}

std::shared_ptr<const ChPlanetSurface> ChPlanetQuadtree::GetSurface() const {
    return m_impl->m_surface;
}

std::vector<const ChTileMesh*> ChPlanetQuadtree::GetMeshes() const {
    std::vector<const ChTileMesh*> out;
    for (const auto& p : m_impl->m_tiles) {
        p.second->appendLeafMeshes(out);
    }
    std::sort(out.begin(), out.end(), [](const ChTileMesh* a, const ChTileMesh* b) { return a->id < b->id; });
    return out;
}

std::optional<double> ChPlanetQuadtree::GetElevation(double lon_deg, double lat_deg, int zoom) const {
    if (!m_impl->m_tiles.count(rootTileAt(lon_deg, lat_deg, m_impl->m_tile_size))) {
        return std::nullopt;
    }
    return m_impl->m_surface->GetElevation(lon_deg, lat_deg, m_impl->m_surface->GetSampleSpacingAtZoom(zoom));
}

unsigned long long ChPlanetQuadtree::GetMeshSetVersion() const {
    return m_impl->m_mesh_set_version;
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
