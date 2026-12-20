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

#include "chrono_planet/core/ParallelFor.h"
#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/lod/ChScreenSpaceLod.h"
#include "chrono_planet/lod/TileMeshBuilder.h"

namespace chrono {
namespace planet {

namespace {

// Split tiles merge at this many times the distance at which they split, so that a camera at rest there settles.
constexpr double kMergeRatio = 1.1;

// The horizon is taken on a sphere this far (m) below both the camera and a tile's lowest point: terrain up to that deep
// between them cannot wrongly hide the tile.
constexpr double kHorizonMargin = 1000.0;

// Tiles wholly past this latitude are not split.
constexpr double kPolarCapLat = 89.9;

// A tile narrower than this share of its height, on the ground, splits in two, north and south. Both kinds of split then
// leave tiles between 0.71 and 1.41 of square at any latitude.
constexpr double kThinAspect = 0.70710678118654752;

// The narrowest field of view (radians) that tiles outside the view are refined for.
constexpr double kAsideFov = CH_PI_4;
// How far outside the view a tile may lie and still split for it, and still keep what it split into, over the view's half
// angle. Between the two it keeps the state it has, for a camera that sways.
constexpr double kSplitCone = 1.15, kMergeCone = 1.4;

// Where a tile is in its parent's shape, over the distance at which the parent splits: a little before, as that is the
// distance of the parent's nearest point on a smooth globe. And bounds on where the change of shape starts, over where it ends.
constexpr double kMorphEnd = 0.97;
constexpr double kLongestMorph = 0.6, kShortestMorph = 0.9;

// A number that no mesh had before.
std::uint64_t NextMeshId() {
    static std::atomic<std::uint64_t> last_id{0};
    return ++last_id;
}

// Distance from a camera to the nearest point of a tile on a smooth globe, at the tile's elevation nearest the camera's.
double GetDistance(const ChTileMesh& tile, const ChVector3d& camera, double radius) {
    const util::LonLat under = util::lonLatOf(camera.x(), camera.y(), camera.z());
    const double middle = tile.west + 0.5 * tile.width;
    const double lon = middle + std::clamp(util::wrapLongitude(under.lon - middle), -0.5 * tile.width, 0.5 * tile.width);
    const double lat = std::clamp(under.lat, tile.south, tile.south + tile.height);
    const double elevation = std::clamp(camera.Length() - radius, tile.min_elevation, tile.max_elevation);
    return (camera - util::pointOnSphere(lon, lat, radius + elevation)).Length();
}

// Whether a tile at a distance is certainly below the horizon: past the points where lines of sight touch the ground.
bool IsBelowHorizon(const ChTileMesh& tile, double distance, double camera_from_center, double radius) {
    const double ground = std::min(camera_from_center, radius + tile.min_elevation) - kHorizonMargin;
    auto to_horizon = [ground](double from_center) { return std::sqrt(std::max(0.0, from_center * from_center - ground * ground)); };
    return ground > 0 && distance > to_horizon(camera_from_center) + to_horizon(radius + tile.max_elevation);
}

}  // namespace

struct ChPlanetQuadtree::Tile {
    // A tile whose mesh is yet to be built.
    Tile(double west, double south, double width, double height, const ChTileMesh* parent) {
        mesh.level = parent ? parent->level + 1 : 0;
        mesh.west = west;
        mesh.south = south;
        mesh.width = width;
        mesh.height = height;
        mesh.parent = parent;
        mesh.from_split = parent != nullptr;
    }

    ChTileMesh mesh;
    TileHeights heights;  // empty until the tile is first built again for a change
    std::vector<std::unique_ptr<Tile>> children;
    std::vector<std::unique_ptr<Tile>> kept;  // what it last split into, since it merged
    unsigned long long merge = 0;             // which of the quadtree's merges that was
};

ChPlanetQuadtree::ChPlanetQuadtree(std::shared_ptr<const ChPlanetSurface> surface)
    : m_surface(std::move(surface)), m_criterion(chrono_types::make_shared<ChScreenSpaceLod>()), m_fov(CH_PI_4), m_view_half_angle(CH_PI) {}

ChPlanetQuadtree::~ChPlanetQuadtree() = default;

void ChPlanetQuadtree::SetViewport(double fov, int height) {
    if (!(fov > 0 && fov < CH_PI) || height <= 0)
        throw std::invalid_argument("ChPlanetQuadtree::SetViewport: needs a field of view in (0, pi) and a positive height");
    m_fov = fov;
    m_view_height = height;
}

void ChPlanetQuadtree::SetViewCone(const ChVector3d& axis, double half_angle) {
    m_view_axis = axis.GetNormalized();
    m_view_half_angle = half_angle;
}

void ChPlanetQuadtree::Update(const ChVector3d& camera, int max_splits) {
    bool changed = false;
    if (m_roots.empty()) {
        ChGeoRegion ignored;
        m_seen_change = m_surface->GetChanges(0, ignored);
        const double size = ChPlanetSurface::kRootTileSize;
        std::vector<std::unique_ptr<Tile>> roots;
        std::vector<Tile*> added;
        for (double south = -90; south < 90; south += size)
            for (double west = -180; west < 180; west += size) {
                roots.push_back(std::make_unique<Tile>(west, south, size, size, nullptr));
                added.push_back(roots.back().get());
            }
        Build(added, false);
        m_roots = std::move(roots);
        changed = true;
    }
    // The tiles in the view first, then the others, as far as any may still split
    size_t splits_left = static_cast<size_t>(std::max(max_splits, 0));
    changed = Refine(camera, true, splits_left) || changed;
    if (splits_left > 0)
        changed = Refine(camera, false, splits_left) || changed;

    ChGeoRegion region;
    const std::uint64_t latest = m_surface->GetChanges(m_seen_change, region);
    if (latest > m_seen_change) {
        m_seen_change = latest;
        const int rebuilt = Rebuild(region);
        m_num_rebuilt += rebuilt;
        changed = changed || rebuilt > 0;
    }
    if (changed)
        ++m_version;
}

// Fill in the meshes of tiles, in parallel, under new ids in their order. The heights under those that change are kept.
void ChPlanetQuadtree::Build(const std::vector<Tile*>& tiles, bool keep_heights) const {
    for (Tile* tile : tiles)
        tile->mesh.id = NextMeshId();
    ParallelFor(static_cast<int>(tiles.size()), [&](int k) {
        TileHeights passing;  // most tiles never change
        BuildTileMesh(*m_surface, tiles[k]->mesh, keep_heights ? tiles[k]->heights : passing);
    });
}

void ChPlanetQuadtree::Split(const std::vector<Tile*>& tiles) const {
    std::vector<std::vector<std::unique_ptr<Tile>>> children(tiles.size());
    std::vector<Tile*> added;
    for (size_t k = 0; k < tiles.size(); ++k) {
        // The tiles it split into the last time are as good as new ones
        if (!tiles[k]->kept.empty()) {
            children[k] = std::move(tiles[k]->kept);
            tiles[k]->kept.clear();
            for (const auto& child : children[k]) {
                child->mesh.id = NextMeshId();
                child->mesh.from_split = true;
            }
            continue;
        }
        const ChTileMesh& mesh = tiles[k]->mesh;
        const double height = 0.5 * mesh.height;
        const bool thin = mesh.width * std::cos(util::deg2rad(mesh.south + height)) < kThinAspect * mesh.height;
        const double width = thin ? mesh.width : 0.5 * mesh.width;
        for (double south : {mesh.south, mesh.south + height})
            for (double west = mesh.west; west < mesh.west + mesh.width; west += width) {
                children[k].push_back(std::make_unique<Tile>(west, south, width, height, &mesh));
                added.push_back(children[k].back().get());
            }
    }
    Build(added, false);
    // Only now, so that no tile is left with children that are not built if a filter throws
    for (size_t k = 0; k < tiles.size(); ++k)
        tiles[k]->children = std::move(children[k]);
}

// Give a tile the place of those it split into. It keeps them as they were built, without what they split into in turn.
void ChPlanetQuadtree::Merge(Tile& tile) {
    tile.kept = std::move(tile.children);
    tile.children.clear();
    tile.merge = ++m_num_merges;
    for (const auto& child : tile.kept) {
        child->children.clear();
        child->kept.clear();
    }
}

// Let go of the tiles that were kept longest, until no more are kept than may be.
void ChPlanetQuadtree::DropOldestKept() {
    std::vector<Tile*> merged;
    long long kept = 0;
    for (Tile* tile : GetTiles()) {
        if (!tile->kept.empty()) {
            merged.push_back(tile);
            kept += static_cast<long long>(tile->kept.size());
        }
    }
    std::sort(merged.begin(), merged.end(), [](const Tile* a, const Tile* b) { return a->merge < b->merge; });
    for (size_t k = 0; k < merged.size() && kept > m_max_kept; ++k) {
        kept -= static_cast<long long>(merged[k]->kept.size());
        merged[k]->kept.clear();
    }
}

// Whether a tile should split or merge for a camera. Those that stay as they are may have children.
ChPlanetQuadtree::Action ChPlanetQuadtree::ChooseAction(const Tile& tile, const ChVector3d& camera) const {
    const ChTileMesh& mesh = tile.mesh;
    if (std::abs(mesh.south + 0.5 * mesh.height) - 0.5 * mesh.height >= kPolarCapLat)
        return Action::KEEP;
    const double radius = m_surface->GetBody().GetRadius();
    const double distance = GetDistance(mesh, camera, radius);
    const bool hidden = IsBelowHorizon(mesh, distance, camera.Length(), radius);
    const bool forced = mesh.level < m_min_zoom;

    const double cones = m_fov < kAsideFov ? GetViewCones(mesh, camera) : 0;
    auto split_distance = [&](double widest) { return m_criterion->GetSplitDistance(GetLodTile(mesh.level, cones > widest ? kAsideFov : m_fov)); };

    if (!hidden && mesh.level < m_max_zoom && (forced || distance < split_distance(kSplitCone)))
        return tile.children.empty() ? Action::SPLIT : Action::KEEP;
    if (!tile.children.empty() && (hidden || (!forced && distance > kMergeRatio * split_distance(kMergeCone))))
        return Action::MERGE;
    return Action::KEEP;
}

// How far a tile lies from the axis of the view, over the view's half angle: up to 1 for one that the view holds.
double ChPlanetQuadtree::GetViewCones(const ChTileMesh& mesh, const ChVector3d& camera) const {
    const ChVector3d to_center = mesh.center - camera;
    const double from_center = to_center.Length();
    if (from_center <= mesh.radius)
        return 0;
    return (std::acos(std::clamp(Vdot(to_center, m_view_axis) / from_center, -1.0, 1.0)) - std::asin(mesh.radius / from_center)) / m_view_half_angle;
}

// Split and merge the tiles for a camera: only those in the view, if `in_view`, and no more of them than `splits_left`,
// which is counted down. Returns whether the meshes to draw changed. Goes down level by level: the relief of a tile has a
// part in whether it splits, so it must be built by then, and those of a level can be built in parallel.
bool ChPlanetQuadtree::Refine(const ChVector3d& camera, bool in_view, size_t& splits_left) {
    const double radius = m_surface->GetBody().GetRadius();
    bool split = false, merged = false;
    std::vector<Tile*> level;
    for (const auto& root : m_roots)
        level.push_back(root.get());
    while (!level.empty()) {
        std::vector<Tile*> to_split, next;
        for (Tile* tile : level) {
            const Action action = ChooseAction(*tile, camera);
            if (action == Action::SPLIT && (!in_view || GetViewCones(tile->mesh, camera) <= kSplitCone))
                to_split.push_back(tile);
            else if (action == Action::MERGE)
                Merge(*tile);
            merged = merged || action == Action::MERGE;
        }
        // The nearest, where not all of them may
        if (to_split.size() > splits_left) {
            std::sort(to_split.begin(), to_split.end(), [&](const Tile* a, const Tile* b) { return GetDistance(a->mesh, camera, radius) < GetDistance(b->mesh, camera, radius); });
            to_split.resize(splits_left);
        }
        splits_left -= to_split.size();
        Split(to_split);
        split = split || !to_split.empty();
        for (const Tile* tile : level)
            for (const auto& child : tile->children)
                next.push_back(child.get());
        level = std::move(next);
    }
    if (merged)
        DropOldestKept();
    return split || merged;
}

// Build again the tiles that touch a region and are fine enough to show its change. Returns their number.
int ChPlanetQuadtree::Rebuild(const ChGeoRegion& region) {
    if (region.IsEmpty())
        return 0;
    std::vector<Tile*> pending, touched;
    for (const auto& root : m_roots)
        pending.push_back(root.get());
    while (!pending.empty()) {
        Tile* tile = pending.back();
        pending.pop_back();
        const ChTileMesh& mesh = tile->mesh;
        if (mesh.south + mesh.height < region.min_lat || mesh.south > region.max_lat || !util::longitudesOverlap(mesh.west, mesh.west + mesh.width, region.min_lon, region.max_lon))
            continue;
        tile->kept.clear();  // of the surface as it was
        if (mesh.GetSpacing() < region.max_spacing)
            touched.push_back(tile);
        for (const auto& child : tile->children)
            pending.push_back(child.get());
    }
    Build(touched, true);
    for (Tile* tile : touched)
        tile->mesh.from_split = false;
    return static_cast<int>(touched.size());
}

std::vector<const ChTileMesh*> ChPlanetQuadtree::GetMeshes() const {
    std::vector<const ChTileMesh*> meshes;
    std::vector<const Tile*> pending;
    for (const auto& root : m_roots)
        pending.push_back(root.get());
    while (!pending.empty()) {
        const Tile* tile = pending.back();
        pending.pop_back();
        if (tile->children.empty())
            meshes.push_back(&tile->mesh);
        for (const auto& child : tile->children)
            pending.push_back(child.get());
    }
    std::sort(meshes.begin(), meshes.end(), [](const ChTileMesh* a, const ChTileMesh* b) { return a->id < b->id; });
    return meshes;
}

std::vector<const ChTileMesh*> ChPlanetQuadtree::GetKeptMeshes() const {
    std::vector<const ChTileMesh*> meshes;
    for (const Tile* tile : GetTiles())
        for (const auto& kept : tile->kept)
            meshes.push_back(&kept->mesh);
    return meshes;
}

// Every tile, split or not, but for those that are only kept.
std::vector<ChPlanetQuadtree::Tile*> ChPlanetQuadtree::GetTiles() const {
    std::vector<Tile*> tiles;
    for (const auto& root : m_roots)
        tiles.push_back(root.get());
    for (size_t k = 0; k < tiles.size(); ++k)
        for (const auto& child : tiles[k]->children)
            tiles.push_back(child.get());
    return tiles;
}

ChLodTile ChPlanetQuadtree::GetLodTile(int level, double fov) const {
    const double width = std::ldexp(ChPlanetSurface::kRootTileSize * m_surface->GetBody().GetMetersPerDegree(), -level);
    return {level, width, width / ChPlanetSurface::GetTileDivisions(level), 0.5 * m_view_height / std::tan(0.5 * fov)};
}

ChMorphRange ChPlanetQuadtree::GetMorphRange(int level) const {
    // Tiles of these levels are drawn at any distance
    if (level <= m_min_zoom)
        return {};
    // Finer tiles reach a diagonal of their parent past the distance at which that splits. They meet this level's tiles in
    // their own shape up to there, if that leaves room for the change
    const ChLodTile tile = GetLodTile(level, m_fov);
    const double finer_reach = level < m_max_zoom ? m_criterion->GetSplitDistance(tile) + CH_SQRT_2 * tile.width : 0;
    ChMorphRange range;
    range.end = kMorphEnd * m_criterion->GetSplitDistance(GetLodTile(level - 1, m_fov));
    range.start = std::clamp(finer_reach, kLongestMorph * range.end, kShortestMorph * range.end);
    return range;
}

}  // namespace planet
}  // namespace chrono
