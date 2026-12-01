#include "chrono_planet/lod/QuadtreeTile.h"

#include <cmath>

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/lod/SphericalCoordinates.h"

namespace chrono {
namespace planet {

namespace {

// Tiles wholly past this latitude are never refined: toward the pole they only grow thinner.
constexpr double kPolarCapLatDeg = 89.9;

// True for a tile that lies wholly inside the excluded polar cap. A tile that only reaches into it still splits, so
// the ground outside the cap is refined: a root tile that touches the pole would otherwise hold everything within its
// own height of the pole at its coarse level.
bool inPolarCap(const Spherical::Boundary& boundary) {
    return std::abs(boundary.centerLatDeg) - boundary.halfHeightDeg >= kPolarCapLatDeg;
}

}   // namespace

QuadtreeTile::QuadtreeTile(Boundary b, std::shared_ptr<const ChPlanetSurface> surface)
    : surface_(std::move(surface)), radiusM_(surface_->GetBody().GetRadius()), tree_(std::make_unique<Node>(b)) {
    tree_->onInit = [this](Node* node) { buildMesh(node); };
    tree_->onDestroy = [this](Node* node) {
        caches_.erase(node);
        if (meshes_.erase(node)) {
            meshSetVersion_++;
        }
    };
    tree_->onSplit = [this](Node* parent) {
        parent->getType()->morphFromParent = true;
        for (Node* c : parent->children()) {
            if (c) {
                c->getType()->morphFromParent = true;
            }
        }
        meshSetVersion_++;
    };
    tree_->onMerge = [this](Node*) { meshSetVersion_++; };
    buildMesh(tree_.get());
}

QuadtreeTile::~QuadtreeTile() = default;

void QuadtreeTile::updateLOD(const ChVector3d& cameraM, const LodParams& lod) {
    updateLODRec(tree_.get(), cameraM, lod);
}

double QuadtreeTile::distanceTo(const Node* node, const ChVector3d& cameraM, bool& hidden, const LodParams& lod) const {
    const TileMetadata& meta = *node->getType();
    const double distance = SphericalTraits::distanceToBounds(node->getBoundary(), cameraM, meta.minElevation, meta.maxElevation, radiusM_);
    hidden = belowHorizon(cameraM.Length(), radiusM_ + meta.minElevation, radiusM_ + meta.maxElevation, distance, lod);
    return distance;
}

void QuadtreeTile::updateLODRec(Node* node, const ChVector3d& cameraM, const LodParams& lod) {
    const Boundary boundary = node->getBoundary();
    if (inPolarCap(boundary)) {
        return;
    }
    bool hidden = false;
    const double distance = distanceTo(node, cameraM, hidden, lod);
    const int level = node->getLevel();
    const bool canSplit = level < lod.maxLevel && !hidden;
    const bool forced = level < lod.minLevel;  // with canSplit, not below the horizon

    // What the criterion is told. The horizon, the zoom limits and the polar cap stay the tree's own.
    const TileMetadata& meta = *node->getType();
    ChLodTile tile;
    tile.level = level;
    tile.center_lon = boundary.centerLonDeg;
    tile.center_lat = boundary.centerLatDeg;
    tile.half_width = boundary.halfWidthDeg;
    tile.half_height = boundary.halfHeightDeg;
    tile.width = lod.rootWidthM / static_cast<double>(1 << std::min(level, 30));
    tile.spacing = tile.width / ChLevelOfDetail::GetDivisions(level);
    tile.min_elevation = meta.minElevation;
    tile.max_elevation = meta.maxElevation;
    tile.distance = distance;
    tile.viewpoint = cameraM;
    tile.body_radius = radiusM_;

    if (canSplit && (forced || lod.criterion->ShouldSplit(tile))) {
        if (!node->isDivided()) {
            node->subdivide();   // onInit builds each child mesh before the split becomes visible
        }
        for (Node* c : node->children()) {
            if (c) {
                updateLODRec(c, cameraM, lod);
            }
        }
    } else if (hidden || (!forced && lod.criterion->ShouldMerge(tile))) {
        if (node->isDivided()) {
            node->getType()->morphFromParent = false;   // back at full detail, no split ease
            node->merge();
        }
    }
}

void QuadtreeTile::buildMesh(Node* node) {
    Mesh m = generateMesh(node->getBoundary(), node->getLevel());
    m.fromSplit = node->getLevel() > 0;  // only a split creates nodes below the root
    storeMesh(node, std::move(m));
}

void QuadtreeTile::rebuildMesh(Node* node) {
    storeMesh(node, TileMeshBuilder(surface_).build(node->getBoundary(), node->getLevel(), &caches_[node]));
}

void QuadtreeTile::storeMesh(Node* node, Mesh m) {
    TileMetadata& meta = *node->getType();
    meta.maxElevation = m.maxElevation;
    meta.minElevation = m.minElevation;
    meshes_[node] = std::move(m);
    meshSetVersion_++;
}

Mesh QuadtreeTile::generateMesh(const Boundary& bounds, int level) const {
    return TileMeshBuilder(surface_).build(bounds, level);
}

int QuadtreeTile::invalidate(double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg) {
    return invalidateRec(tree_.get(), minLon, minLat, maxLon, maxLat, maxSpacingDeg);
}

int QuadtreeTile::invalidateRec(Node* node, double minLon, double minLat, double maxLon, double maxLat,
                                              double maxSpacingDeg) {
    const Boundary b = node->getBoundary();
    if (b.centerLatDeg + b.halfHeightDeg < minLat || b.centerLatDeg - b.halfHeightDeg > maxLat) {
        return 0;
    }
    bool overlaps = false;
    for (double shift : {0.0, 360.0, -360.0}) {
        const double lon0 = b.centerLonDeg - b.halfWidthDeg + shift, lon1 = b.centerLonDeg + b.halfWidthDeg + shift;
        overlaps = overlaps || !(lon1 < minLon || lon0 > maxLon);
    }
    if (!overlaps) {
        return 0;
    }
    const double halfWidth = b.halfWidthDeg;
    int rebuilt = 0;
    const int level = node->getLevel();
    if (2.0 * halfWidth / MeshTopology::divisions(level) < maxSpacingDeg) {
        rebuildMesh(node);
        ++rebuilt;
    }
    if (node->isDivided()) {
        for (Node* c : node->children()) {
            if (c) {
                rebuilt += invalidateRec(c, minLon, minLat, maxLon, maxLat, maxSpacingDeg);
            }
        }
    }
    return rebuilt;
}

double QuadtreeTile::getElevation(Position pos, int zoomLevel) const {
    return surface_->GetElevationAtZoom(pos.lon, pos.lat, zoomLevel);
}

}  // namespace planet
}  // namespace chrono
