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
//
// Level-of-detail quadtree of terrain tiles streamed around a moving viewpoint.
//
// =============================================================================

#ifndef CH_PLANET_QUADTREE_H
#define CH_PLANET_QUADTREE_H

#include <memory>
#include <optional>
#include <vector>

#include "chrono/core/ChVector2.h"
#include "chrono/core/ChVector3.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/lod/ChLodCriterion.h"
#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Distances from the camera (m) between which a tile changes from its own shape to its parent's. Equal if it never does.
struct ChMorphRange {
    double start = 0, end = 0;
};

/// Terrain tiles for rendering: a ring of root tiles around the camera, each refined by its own
/// quadtree. Child meshes are built synchronously when a tile splits.
/// Tiles are built from a ChPlanetSurface, so they show exactly the terrain physics sees on the same
/// surface. Root tile size comes from the surface (ChPlanetSurface::SetLevelOfDetail). The tree depends
/// only on the camera positions Update was given, in order: tiles merge a little later than they split.
///
/// Filters that change at run time (for example a ChDeformationFilter fed by a soil model) report what
/// they changed; every Update polls the surface's filter chain and rebuilds the resident tiles fine
/// enough to show the change. Invalidate does the same for changes made outside the chain.
class CH_PLANET_API ChPlanetQuadtree {
  public:
    /// Build over a surface, keeping a ring of `view_range_tiles` root tiles each side of the camera.
    ChPlanetQuadtree(std::shared_ptr<const ChPlanetSurface> surface, int view_range_tiles);
    ~ChPlanetQuadtree();

    ChPlanetQuadtree(const ChPlanetQuadtree&) = delete;
    ChPlanetQuadtree& operator=(const ChPlanetQuadtree&) = delete;

    /// Bring the tiles up to date for a camera at the given planet-centered position (m): move the ring of root
    /// tiles, split and merge, and rebuild what a filter changed. Splits are complete before it returns.
    void Update(const ChVector3d& camera);

    /// Set the rule by which tiles split into finer ones and merge back (default: ChScreenSpaceLod, a tile splits
    /// when the distance between its vertices would cover more than 7 pixels of the view). See ChLodCriterion for
    /// the module's rules and for writing one. It takes effect at the next Update. Throws std::invalid_argument if null.
    void SetLodCriterion(std::shared_ptr<const ChLodCriterion> criterion);
    std::shared_ptr<const ChLodCriterion> GetLodCriterion() const;

    /// Set the view the quadtree is drawn in, for the rules that count pixels: the vertical field of view (radians)
    /// and the height of the viewport (pixels). Default: 45 degrees and 1080 pixels. A renderer calls this when its
    /// window or camera changes; ChPlanetVisualizationVSG does. Throws std::invalid_argument on a field of view
    /// outside (0, pi) or a height that is not positive.
    void SetViewport(double fov, int viewport_height);

    /// Set where the view looks: the directions within half_angle (radians) of a planet-centered axis. With a field of
    /// view below 45 degrees, tiles outside the cone, by a margin, are refined only as for 45 degrees: a long lens
    /// otherwise magnifies the ground all around the camera, and the tiles no one sees fill the memory. Default: every
    /// direction. Throws std::invalid_argument on a zero axis or a half angle that is not positive.
    void SetViewCone(const ChVector3d& axis, double half_angle);

    /// Where the vertices of a level's tiles should change to their parent's shape (ChTileVertex::parent_position and
    /// parent_slope). A renderer that moves them there by their distance from the camera hides the level of detail: a
    /// tile has its parent's shape when it takes its place or gives it back, and along an edge with a coarser tile.
    /// No range where the criterion has no split distance (ChLodCriterion::GetSplitDistance).
    /// The edges match if a tile splits at least two of its widths away; nearer, the far corners of the finer tiles can
    /// miss a neighbor by part of a level.
    ChMorphRange GetMorphRange(int level) const;

    /// Split every tile above the camera's horizon to at least this zoom (quadtree level below the root tiles),
    /// however far the camera is (default: 0). Root tiles have 2 x 2 cells and each zoom doubles that, up to
    /// 64 x 64, so from far away a minimum zoom keeps the planet from being drawn as a coarse polyhedron: at 3,
    /// with 15 degree root tiles, cells are about 1/8 degree.
    void SetMinZoom(int zoom);
    int GetMinZoom() const;

    /// Never split tiles past this zoom (default: 19). With 15 degree root tiles, cells at zoom 19 are about 1.5 cm
    /// across on the Moon and 5 cm on the Earth, fine enough for regolith roughness to show up close; each zoom less
    /// doubles them. Past the zoom a camera gets near enough to split, it has no effect.
    void SetMaxZoom(int zoom);
    int GetMaxZoom() const;

    /// Number of resident root tiles. May be called while another thread updates the quadtree.
    int GetNumRootTiles() const;

    /// Every leaf tile mesh, in ChTileMesh::id order. A tile whose mesh is rebuilt reappears with a new
    /// id. Pointers stay valid until the next Update().
    std::vector<const ChTileMesh*> GetMeshes() const;

    /// Surface height at a point as a mesh at `zoom` carries it, or nullopt outside the resident root tiles.
    std::optional<double> GetElevation(double lon_deg, double lat_deg, int zoom = 0) const;

    /// Rebuild the resident tiles that touch a region and whose vertex spacing is below
    /// region.max_spacing. Returns the number of tiles rebuilt.
    int Invalidate(const ChGeoRegion& region);

    /// Tiles rebuilt so far because their surface changed. May be called while another thread updates the quadtree.
    long long GetNumRebuiltTiles() const;

    /// A number that changes whenever any tile's mesh set or the root ring changes.
    unsigned long long GetMeshSetVersion() const;

    /// The surface the tiles are built from.
    std::shared_ptr<const ChPlanetSurface> GetSurface() const;

    /// Camera position at the last Update (planet-centered, m).
    ChVector3d GetCameraPosition() const;
    /// Camera longitude (x) and latitude (y) at the last Update, in degrees.
    ChVector2d GetCameraLonLat() const;
    /// Camera height above the reference sphere at the last Update (m).
    double GetCameraElevation() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
