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
// Level-of-detail quadtree of terrain tiles around a moving viewpoint.
//
// =============================================================================

#ifndef CH_PLANET_QUADTREE_H
#define CH_PLANET_QUADTREE_H

#include <atomic>
#include <memory>
#include <vector>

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

/// The whole surface of a body as tiles for rendering, finer near a viewpoint. The meshes show exactly the terrain that
/// physics samples from the same ChPlanetSurface. Tiles split and merge with the distance (see ChLodCriterion), never
/// split below the viewpoint's horizon, and are built again where a ChDynamicFilter of the surface changed.
class CH_PLANET_API ChPlanetQuadtree {
  public:
    explicit ChPlanetQuadtree(std::shared_ptr<const ChPlanetSurface> surface);
    ~ChPlanetQuadtree();

    /// The surface the tiles are built from.
    std::shared_ptr<const ChPlanetSurface> GetSurface() const { return m_surface; }

    /// Bring the tiles up to date for a camera at a planet-centered position (m).
    void Update(const ChVector3d& camera);

    /// Set the rule by which tiles split and merge (default: ChScreenSpaceLod, at 7 pixels).
    void SetLodCriterion(std::shared_ptr<const ChLodCriterion> criterion) { m_criterion = std::move(criterion); }

    /// Set the vertical field of view (radians) and the height (pixels) of the view the tiles are drawn in (default: 45
    /// degrees and 1080). ChPlanetVisualizationVSG does this for its window.
    void SetViewport(double fov, int height);

    /// Set where the view looks: the directions within half_angle (radians) of a planet-centered axis (default: all). With
    /// a field of view below 45 degrees, tiles outside are refined only as for 45 degrees: a long lens would otherwise
    /// magnify the ground all around the camera, and fill the memory with tiles no one sees.
    void SetViewCone(const ChVector3d& axis, double half_angle);

    /// Split every tile above the horizon to at least this zoom, however far it is (default: 0).
    void SetMinZoom(int zoom) { m_min_zoom = zoom; }

    /// Never split tiles past this zoom. At 19, the default, vertices are 1.5 cm apart on the Moon and 5 cm on the Earth.
    void SetMaxZoom(int zoom) { m_max_zoom = zoom; }

    /// The meshes to draw, in the order they were built. They cover the body once, and are valid until the next Update.
    std::vector<const ChTileMesh*> GetMeshes() const;

    /// A number that changes whenever those meshes do.
    unsigned long long GetMeshSetVersion() const { return m_version; }

    /// Where the vertices of a level's tiles should move to their parent's shape (ChTileVertex::parent_position and
    /// parent_slope), by their distance from the camera. A tile then has its parent's shape when it takes its place or
    /// gives it back, and along an edge with a coarser tile, which hides the level of detail.
    ChMorphRange GetMorphRange(int level) const;

    /// Number of tiles built again so far because the surface changed. May be called while another thread updates.
    long long GetNumRebuiltTiles() const { return m_num_rebuilt; }

  private:
    struct Tile;

    std::unique_ptr<Tile> MakeTile(double west, double south, double width, double height, const Tile* parent) const;
    void Split(Tile& tile) const;
    bool Refine(Tile& tile, const ChVector3d& camera) const;
    int Rebuild(Tile& tile, const ChGeoRegion& region) const;
    ChLodTile GetLodTile(int level, double fov) const;

    std::shared_ptr<const ChPlanetSurface> m_surface;
    std::shared_ptr<const ChLodCriterion> m_criterion;
    double m_fov;
    int m_view_height = 1080;
    ChVector3d m_view_axis = VECT_Z;
    double m_view_half_angle;
    int m_min_zoom = 0, m_max_zoom = 19;
    std::vector<std::unique_ptr<Tile>> m_roots;
    std::uint64_t m_seen_change;  ///< latest change of the surface already in the tiles
    unsigned long long m_version = 0;
    std::atomic<long long> m_num_rebuilt{0};
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
