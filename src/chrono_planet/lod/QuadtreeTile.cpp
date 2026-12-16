#include "chrono_planet/lod/QuadtreeTile.h"

#include <algorithm>
#include <cmath>

#include "chrono_planet/ChLevelOfDetail.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

namespace {

// Tiles wholly past this latitude are never refined: toward the pole they only grow thinner.
constexpr double kPolarCapLatDeg = 89.9;

// True for a tile that lies wholly inside the excluded polar cap. A tile that only reaches into it still splits, so
// the ground outside the cap is refined: a root tile that touches the pole would otherwise hold everything within its
// own height of the pole at its coarse level.
bool inPolarCap(const TileBounds& bounds) {
    return std::abs(bounds.centerLatDeg) - bounds.halfHeightDeg >= kPolarCapLatDeg;
}

// True when the whole tile is certainly below the camera's horizon: past the tangent points on a sphere
// horizonMarginM below both the camera and the tile's lowest point.
bool belowHorizon(double cameraRadiusM, double tileMinRadiusM, double tileMaxRadiusM, double distanceM, const LodParams& p) {
    const double r0 = std::min(cameraRadiusM, tileMinRadiusM) - p.horizonMarginM;
    if (r0 <= 0) {
        return false;
    }
    const double reach = std::sqrt(std::max(0.0, cameraRadiusM * cameraRadiusM - r0 * r0)) + std::sqrt(std::max(0.0, tileMaxRadiusM * tileMaxRadiusM - r0 * r0));
    return distanceM > reach;
}

}  // namespace

QuadtreeTile::QuadtreeTile(const TileBounds& bounds, std::shared_ptr<const ChPlanetSurface> surface)
    : surface_(std::move(surface)), radiusM_(surface_->GetBody().GetRadius()), root_(makeNode(bounds, 0)) {}

std::unique_ptr<QuadtreeTile::Node> QuadtreeTile::makeNode(const TileBounds& bounds, int level) const {
    auto node = std::make_unique<Node>(Node{bounds, level, TileMeshBuilder(surface_).build(bounds, level), {}, {}});
    node->mesh.fromSplit = level > 0;  // only a split makes tiles below the root
    return node;
}

bool QuadtreeTile::updateLOD(const ChVector3d& cameraM, const LodParams& lod) {
    return updateLODRec(*root_, cameraM, lod);
}

bool QuadtreeTile::updateLODRec(Node& node, const ChVector3d& cameraM, const LodParams& lod) {
    const TileBounds& bounds = node.bounds;
    if (inPolarCap(bounds)) {
        return false;
    }
    const double distance = distanceToBounds(bounds, cameraM, node.mesh.minElevation, node.mesh.maxElevation, radiusM_);
    const bool hidden = belowHorizon(cameraM.Length(), radiusM_ + node.mesh.minElevation, radiusM_ + node.mesh.maxElevation, distance, lod);
    const bool canSplit = node.level < lod.maxLevel && !hidden;
    const bool forced = node.level < lod.minLevel;  // with canSplit, not below the horizon

    // What the criterion is told. The horizon, the zoom limits and the polar cap stay the tree's own.
    ChLodTile tile;
    tile.level = node.level;
    tile.center_lon = bounds.centerLonDeg;
    tile.center_lat = bounds.centerLatDeg;
    tile.half_width = bounds.halfWidthDeg;
    tile.half_height = bounds.halfHeightDeg;
    tile.width = lod.rootWidthM / static_cast<double>(1 << std::min(node.level, 30));
    tile.spacing = tile.width / ChLevelOfDetail::GetDivisions(node.level);
    tile.min_elevation = node.mesh.minElevation;
    tile.max_elevation = node.mesh.maxElevation;
    tile.distance = distance;
    tile.viewpoint = cameraM;
    tile.pixels_per_radian = lod.pixelsPerRadian;
    tile.body_radius = radiusM_;

    bool changed = false;
    if (canSplit && (forced || lod.criterion->ShouldSplit(tile))) {
        if (!node.isDivided()) {
            const auto childrenBounds = childBounds(bounds);
            const int count = childCount(bounds);
            for (int k = 0; k < count; ++k) {
                node.children[k] = makeNode(childrenBounds[k], node.level + 1);
            }
            changed = true;
        }
        for (const std::unique_ptr<Node>& child : node.children) {
            if (child) {
                changed = updateLODRec(*child, cameraM, lod) || changed;
            }
        }
    } else if (hidden || (!forced && lod.criterion->ShouldMerge(tile))) {
        if (node.isDivided()) {
            node.children = {};
            changed = true;
        }
    }
    return changed;
}

int QuadtreeTile::invalidate(double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg) {
    return invalidateRec(*root_, minLon, minLat, maxLon, maxLat, maxSpacingDeg);
}

int QuadtreeTile::invalidateRec(Node& node, double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg) {
    const TileBounds& b = node.bounds;
    if (b.centerLatDeg + b.halfHeightDeg < minLat || b.centerLatDeg - b.halfHeightDeg > maxLat) {
        return 0;
    }
    if (!util::longitudesOverlap(b.centerLonDeg - b.halfWidthDeg, b.centerLonDeg + b.halfWidthDeg, minLon, maxLon)) {
        return 0;
    }
    int rebuilt = 0;
    if (2.0 * b.halfWidthDeg / ChLevelOfDetail::GetDivisions(node.level) < maxSpacingDeg) {
        // A new mesh with a new id, which is how a renderer knows to replace the old one.
        node.mesh = TileMeshBuilder(surface_).build(b, node.level, &node.heights);
        ++rebuilt;
    }
    for (const std::unique_ptr<Node>& child : node.children) {
        if (child) {
            rebuilt += invalidateRec(*child, minLon, minLat, maxLon, maxLat, maxSpacingDeg);
        }
    }
    return rebuilt;
}

void QuadtreeTile::appendLeafMeshes(std::vector<const ChTileMesh*>& out) const {
    std::vector<const Node*> pending{root_.get()};
    while (!pending.empty()) {
        const Node* node = pending.back();
        pending.pop_back();
        if (!node->isDivided()) {
            out.push_back(&node->mesh);
            continue;
        }
        for (const std::unique_ptr<Node>& child : node->children) {
            if (child) {
                pending.push_back(child.get());
            }
        }
    }
}

}  // namespace planet
}  // namespace chrono
