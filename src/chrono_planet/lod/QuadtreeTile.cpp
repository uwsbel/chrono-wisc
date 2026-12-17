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

// How far outside the view a tile may lie and still split for the view's resolution, and still keep what it split into,
// as multiples of the cone's half angle. Between the two it keeps the state it has, so a swaying camera does not make
// tiles split and merge over and over.
constexpr double kSplitCone = 1.15, kMergeCone = 1.4;

// The least angle between the view's axis and a direction the tile may be seen in, over the cone's half angle.
double conesFromAxis(const TileBounds& b, const ChVector3d& cameraM, double minElev, double maxElev, double sphereRadiusM, const ViewCone& view) {
    const double widestLat = std::max(0.0, std::abs(b.centerLatDeg) - b.halfHeightDeg);
    const double halfWidth = util::deg2rad(b.halfWidthDeg) * std::cos(util::deg2rad(widestLat)), halfHeight = util::deg2rad(b.halfHeightDeg);
    const double reach = (sphereRadiusM + maxElev) * std::hypot(halfWidth, halfHeight) + 0.5 * (maxElev - minElev);
    const ChVector3d toCenter = util::pointOnSphere(b.centerLonDeg, b.centerLatDeg, sphereRadiusM + 0.5 * (minElev + maxElev)) - cameraM;
    const double distance = toCenter.Length();
    if (distance <= reach) {
        return 0.0;
    }
    const double offAxis = std::acos(std::clamp(Vdot(toCenter, view.axis) / distance, -1.0, 1.0));
    return std::max(0.0, offAxis - std::asin(reach / distance)) / view.halfAngle;
}

}  // namespace

ChLodTile lodTileOfLevel(int level, const LodParams& lod) {
    ChLodTile tile;
    tile.level = level;
    tile.width = std::ldexp(lod.rootWidthM, -level);
    tile.spacing = tile.width / ChLevelOfDetail::GetDivisions(level);
    tile.pixels_per_radian = lod.pixelsPerRadian;
    tile.body_radius = lod.radiusM;
    return tile;
}

QuadtreeTile::QuadtreeTile(const TileBounds& bounds, std::shared_ptr<const ChPlanetSurface> surface)
    : surface_(std::move(surface)), radiusM_(surface_->GetBody().GetRadius()), root_(makeNode(bounds, 0, nullptr)) {}

std::unique_ptr<QuadtreeTile::Node> QuadtreeTile::makeNode(const TileBounds& bounds, int level, const Node* parent) const {
    auto node = std::make_unique<Node>(Node{bounds, level, TileMeshBuilder(surface_).build(bounds, level, parent ? &parent->bounds : nullptr), {}, {}});
    node->mesh.from_split = parent != nullptr;
    node->mesh.parent = parent ? &parent->mesh : nullptr;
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
    const double distance = distanceToBounds(bounds, cameraM, node.mesh.min_elevation, node.mesh.max_elevation, radiusM_);
    const bool hidden = belowHorizon(cameraM.Length(), radiusM_ + node.mesh.min_elevation, radiusM_ + node.mesh.max_elevation, distance, lod);
    const bool canSplit = node.level < lod.maxLevel && !hidden;
    const bool forced = node.level < lod.minLevel;  // with canSplit, not below the horizon

    // What the criterion is told. The horizon, the zoom limits and the polar cap stay the tree's own.
    ChLodTile tile = lodTileOfLevel(node.level, lod);
    tile.center_lon = bounds.centerLonDeg;
    tile.center_lat = bounds.centerLatDeg;
    tile.half_width = bounds.halfWidthDeg;
    tile.half_height = bounds.halfHeightDeg;
    tile.min_elevation = node.mesh.min_elevation;
    tile.max_elevation = node.mesh.max_elevation;
    tile.distance = distance;
    tile.viewpoint = cameraM;

    // Tiles outside a narrow view are refined as for a wider one
    ChLodTile mergeTile = tile;
    if (lod.pixelsPerRadianAside < lod.pixelsPerRadian) {
        const double cones = conesFromAxis(bounds, cameraM, node.mesh.min_elevation, node.mesh.max_elevation, radiusM_, lod.view);
        if (cones > kSplitCone) {
            tile.pixels_per_radian = lod.pixelsPerRadianAside;
        }
        if (cones > kMergeCone) {
            mergeTile.pixels_per_radian = lod.pixelsPerRadianAside;
        }
    }

    bool changed = false;
    if (canSplit && (forced || lod.criterion->ShouldSplit(tile))) {
        if (!node.isDivided()) {
            const auto childrenBounds = childBounds(bounds);
            const int count = childCount(bounds);
            for (int k = 0; k < count; ++k) {
                node.children[k] = makeNode(childrenBounds[k], node.level + 1, &node);
            }
            changed = true;
        }
    } else if (node.isDivided() && (hidden || (!forced && lod.criterion->ShouldMerge(mergeTile)))) {
        node.children = {};
        changed = true;
    }
    for (const std::unique_ptr<Node>& child : node.children) {
        if (child) {
            changed = updateLODRec(*child, cameraM, lod) || changed;
        }
    }
    return changed;
}

int QuadtreeTile::invalidate(double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg) {
    return invalidateRec(*root_, nullptr, minLon, minLat, maxLon, maxLat, maxSpacingDeg);
}

int QuadtreeTile::invalidateRec(Node& node, const Node* parent, double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg) {
    const TileBounds& b = node.bounds;
    if (b.centerLatDeg + b.halfHeightDeg < minLat || b.centerLatDeg - b.halfHeightDeg > maxLat) {
        return 0;
    }
    if (!util::longitudesOverlap(b.centerLonDeg - b.halfWidthDeg, b.centerLonDeg + b.halfWidthDeg, minLon, maxLon)) {
        return 0;
    }
    int rebuilt = 0;
    if (2.0 * b.halfHeightDeg / ChLevelOfDetail::GetDivisions(node.level) < maxSpacingDeg) {
        // A new mesh with a new id, which is how a renderer knows to replace the old one.
        node.mesh = TileMeshBuilder(surface_).build(b, node.level, parent ? &parent->bounds : nullptr, &node.heights);
        node.mesh.parent = parent ? &parent->mesh : nullptr;
        ++rebuilt;
    }
    for (const std::unique_ptr<Node>& child : node.children) {
        if (child) {
            rebuilt += invalidateRec(*child, &node, minLon, minLat, maxLon, maxLat, maxSpacingDeg);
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
