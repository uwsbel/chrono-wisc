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
    ChTileMesh mesh;
    TileHeights heights;  // empty until the tile is first built again for a change
    std::vector<std::unique_ptr<Tile>> children;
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

void ChPlanetQuadtree::Update(const ChVector3d& camera) {
    bool changed = false;
    if (m_roots.empty()) {
        ChGeoRegion ignored;
        m_seen_change = m_surface->GetChanges(0, ignored);
        const double size = ChPlanetSurface::kRootTileSize;
        for (double south = -90; south < 90; south += size)
            for (double west = -180; west < 180; west += size)
                m_roots.push_back(MakeTile(west, south, size, size, nullptr));
        changed = true;
    }
    for (const auto& root : m_roots)
        changed = Refine(*root, camera) || changed;

    ChGeoRegion region;
    const std::uint64_t latest = m_surface->GetChanges(m_seen_change, region);
    if (latest > m_seen_change) {
        m_seen_change = latest;
        int rebuilt = 0;
        for (const auto& root : m_roots)
            rebuilt += Rebuild(*root, region);
        m_num_rebuilt += rebuilt;
        changed = changed || rebuilt > 0;
    }
    if (changed)
        ++m_version;
}

std::unique_ptr<ChPlanetQuadtree::Tile> ChPlanetQuadtree::MakeTile(double west, double south, double width, double height, const Tile* parent) const {
    auto tile = std::make_unique<Tile>();
    ChTileMesh& mesh = tile->mesh;
    mesh.level = parent ? parent->mesh.level + 1 : 0;
    mesh.west = west;
    mesh.south = south;
    mesh.width = width;
    mesh.height = height;
    mesh.parent = parent ? &parent->mesh : nullptr;
    mesh.from_split = parent != nullptr;
    TileHeights heights;  // not kept, for most tiles never change
    BuildTileMesh(*m_surface, mesh, heights);
    return tile;
}

void ChPlanetQuadtree::Split(Tile& tile) const {
    const ChTileMesh& mesh = tile.mesh;
    const double height = 0.5 * mesh.height;
    const bool thin = mesh.width * std::cos(util::deg2rad(mesh.south + height)) < kThinAspect * mesh.height;
    const double width = thin ? mesh.width : 0.5 * mesh.width;
    for (double south : {mesh.south, mesh.south + height})
        for (double west = mesh.west; west < mesh.west + mesh.width; west += width)
            tile.children.push_back(MakeTile(west, south, width, height, &tile));
}

// Returns whether the meshes to draw changed.
bool ChPlanetQuadtree::Refine(Tile& tile, const ChVector3d& camera) const {
    const ChTileMesh& mesh = tile.mesh;
    if (std::abs(mesh.south + 0.5 * mesh.height) - 0.5 * mesh.height >= kPolarCapLat)
        return false;
    const double radius = m_surface->GetBody().GetRadius();
    const double distance = GetDistance(mesh, camera, radius);
    const bool hidden = IsBelowHorizon(mesh, distance, camera.Length(), radius);
    const bool forced = mesh.level < m_min_zoom;

    // How far the tile lies from the axis of the view, over the view's half angle
    double cones = 0;
    if (m_fov < kAsideFov) {
        const ChVector3d to_center = mesh.center - camera;
        const double from_center = to_center.Length();
        if (from_center > mesh.radius)
            cones = (std::acos(std::clamp(Vdot(to_center, m_view_axis) / from_center, -1.0, 1.0)) - std::asin(mesh.radius / from_center)) / m_view_half_angle;
    }
    auto split_distance = [&](double widest) { return m_criterion->GetSplitDistance(GetLodTile(mesh.level, cones > widest ? kAsideFov : m_fov)); };

    bool changed = false;
    if (!hidden && mesh.level < m_max_zoom && (forced || distance < split_distance(kSplitCone))) {
        if (tile.children.empty()) {
            Split(tile);
            changed = true;
        }
    } else if (!tile.children.empty() && (hidden || (!forced && distance > kMergeRatio * split_distance(kMergeCone)))) {
        tile.children.clear();
        changed = true;
    }
    for (const auto& child : tile.children)
        changed = Refine(*child, camera) || changed;
    return changed;
}

// Build again the tiles that touch a region and are fine enough to show its change. Returns their number.
int ChPlanetQuadtree::Rebuild(Tile& tile, const ChGeoRegion& region) const {
    ChTileMesh& mesh = tile.mesh;
    if (region.IsEmpty() || mesh.south + mesh.height < region.min_lat || mesh.south > region.max_lat ||
        !util::longitudesOverlap(mesh.west, mesh.west + mesh.width, region.min_lon, region.max_lon))
        return 0;
    int rebuilt = 0;
    if (mesh.GetSpacing() < region.max_spacing) {
        BuildTileMesh(*m_surface, mesh, tile.heights);
        mesh.from_split = false;
        ++rebuilt;
    }
    for (const auto& child : tile.children)
        rebuilt += Rebuild(*child, region);
    return rebuilt;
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
