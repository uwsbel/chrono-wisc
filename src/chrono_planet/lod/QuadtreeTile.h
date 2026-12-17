#ifndef CH_PLANET_QUADTREE_TILE_H
#define CH_PLANET_QUADTREE_TILE_H

#include <array>
#include <memory>
#include <vector>

#include "chrono/core/ChVector3.h"

#include "chrono_planet/lod/ChLodCriterion.h"
#include "chrono_planet/lod/ChTileMesh.h"
#include "chrono_planet/lod/TileBounds.h"
#include "chrono_planet/lod/TileMeshBuilder.h"

namespace chrono {
namespace planet {

class ChPlanetSurface;

// The directions a view covers: those within an angle of its axis, which is planet-centered and of unit length.
struct ViewCone {
    ChVector3d axis = VECT_Z;
    double halfAngle = CH_PI;  // radians; every direction by default
};

// How the tree refines, shared by every root tile of a quadtree.
struct LodParams {
    const ChLodCriterion* criterion;  // when a tile splits and merges
    double rootWidthM;                // ground width of a root tile (m); a tile at level L is this / 2^L wide
    double pixelsPerRadian;           // resolution of the view at its center
    double pixelsPerRadianAside;      // resolution that tiles outside the view are refined for
    ViewCone view;
    double radiusM;                   // body radius
    double horizonMarginM;            // assumed terrain depth below the camera and the tile for horizon tests (m)
    int minLevel = 0;                 // tiles above the horizon split to at least this level
    int maxLevel = 19;                // tiles never split past this level
};

// What a criterion is told about every tile of a level alike (see ChLodCriterion::GetSplitDistance).
ChLodTile lodTileOfLevel(int level, const LodParams& lod);

// One root tile and the tree of tiles it has split into. Every tile of the tree keeps its mesh, built with the tile,
// so a split shows its children at once and a merge shows the parent again without a build.
class QuadtreeTile {
  public:
    // Builds the root mesh from the surface.
    QuadtreeTile(const TileBounds& bounds, std::shared_ptr<const ChPlanetSurface> surface);

    // One LOD step for a camera position (meters): splits tiles, building their children, and merges them.
    // Returns whether the meshes to show changed.
    bool updateLOD(const ChVector3d& cameraM, const LodParams& lod);

    // Rebuilds every tile that touches the rectangle and has vertices closer than the spacing (all in degrees).
    // Returns the number of tiles rebuilt.
    int invalidate(double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg);

    // Appends the meshes to show: those of the tiles that are not split.
    void appendLeafMeshes(std::vector<const ChTileMesh*>& out) const;

  private:
    struct Node {
        TileBounds bounds;
        int level;
        ChTileMesh mesh;
        // Static-stage heights, filled when the tile is first rebuilt for a change, so later changes re-run only the
        // dynamic filters.
        TileHeightCache heights;
        // In childBounds order. All null unless split; the last two null where the tile split in two.
        std::array<std::unique_ptr<Node>, 4> children;

        bool isDivided() const { return children[0] != nullptr; }
    };

    std::unique_ptr<Node> makeNode(const TileBounds& bounds, int level, const Node* parent) const;
    bool updateLODRec(Node& node, const ChVector3d& cameraM, const LodParams& lod);
    int invalidateRec(Node& node, const Node* parent, double minLon, double minLat, double maxLon, double maxLat, double maxSpacingDeg);

    std::shared_ptr<const ChPlanetSurface> surface_;
    double radiusM_;  // body radius, for the LOD distances
    std::unique_ptr<Node> root_;
};

}  // namespace planet
}  // namespace chrono

#endif  // CH_PLANET_QUADTREE_TILE_H
