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
// Quadtree terrain tiles as visual shapes on a fixed body.
//
// =============================================================================

#ifndef CH_PLANET_VISUAL_MESH_H
#define CH_PLANET_VISUAL_MESH_H

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"

#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/painters/ChTilePainter.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Quadtree terrain tiles around a viewpoint, as triangle-mesh visual shapes on a fixed body, one per tile. A tile's mesh is
/// never modified: when the tile set changes, the body's shapes are replaced, which is how renderers that stage a system's
/// visual models (Chrono::Sensor with Vulkan or Metal ray tracing) notice. One that reads meshes only once (the OptiX
/// backend) will not see changes. Give it its own quadtree, which its viewpoint drives. Make settings before the first
/// update.
class CH_PLANET_API ChPlanetVisualMesh {
  public:
    /// Add the terrain body to `sys`, whose frame is that of a site, with the planet laid out as given.
    ChPlanetVisualMesh(ChSystem* sys, std::shared_ptr<ChPlanetQuadtree> quadtree, const ChSiteFrame& site, ChTilePlacement::Shape shape = ChTilePlacement::Shape::SITE);

    /// Set the material of the ground (default: a matte gray).
    void SetMaterial(std::shared_ptr<ChVisualMaterial> material) { m_material = std::move(material); }

    /// Change the look of the ground from place to place. How much of it shows depends on the renderer, which may not draw
    /// vertex colors.
    void AddPainter(std::shared_ptr<const ChTilePainter> painter) { m_painters.push_back(std::move(painter)); }

    /// Ground lowered past a depth (m), and the material it is drawn with there.
    struct CompactionLevel {
        double min_depth;
        std::shared_ptr<ChVisualMaterial> material;
    };

    /// Draw faces that a deformation filter has lowered with other materials, such as darker ones for regolith compacted by
    /// wheels: that of the deepest level reached. Levels are given from the shallowest on.
    void SetCompaction(std::shared_ptr<ChDeformationFilter> filter, std::vector<CompactionLevel> levels) {
        m_compaction = std::move(filter);
        m_compaction_levels = std::move(levels);
    }

    /// Ease tiles in over this much simulation time (s, default: 0.5) when their parent splits, from its shape to their
    /// own. 0 turns it off.
    void SetMorphTime(double time) { m_morph_time = time; }

    /// Leave out tiles farther than this from the viewpoint (m, default: 5000).
    void SetMaxDistance(double distance) { m_max_distance = distance; }

    /// Advance the level of detail to `time` for a viewpoint in the system's frame. Returns whether the tile shapes were
    /// replaced.
    bool Update(const ChVector3d& viewpoint, double time);

    std::shared_ptr<ChBody> GetBody() const { return m_body; }
    size_t GetNumTiles() const { return m_tiles.size(); }
    size_t GetNumTriangles() const { return m_num_triangles; }
    unsigned int GetNumRebuilds() const { return m_num_rebuilds; }

  private:
    std::shared_ptr<ChVisualShapeTriangleMesh> BuildShape(const ChTileMesh& tile, double morph) const;

    std::shared_ptr<ChPlanetQuadtree> m_quadtree;
    ChTilePlacement m_placement;
    std::shared_ptr<ChBody> m_body;
    std::shared_ptr<ChVisualMaterial> m_material;
    std::vector<std::shared_ptr<const ChTilePainter>> m_painters;
    std::shared_ptr<ChDeformationFilter> m_compaction;
    std::vector<CompactionLevel> m_compaction_levels;
    double m_max_distance = 5000;
    double m_morph_time = 0.5;
    std::unordered_map<std::uint64_t, std::shared_ptr<ChVisualShapeTriangleMesh>> m_tiles;  ///< by ChTileMesh::id
    std::unordered_map<std::uint64_t, double> m_morphs;                                     ///< start time of each tile easing in, by id
    std::uint64_t m_last_id = 0;                                                            ///< newest tile drawn so far
    unsigned long long m_mesh_version = 0;
    size_t m_num_triangles = 0;
    unsigned int m_num_rebuilds = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
