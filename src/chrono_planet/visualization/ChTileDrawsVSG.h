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
// Terrain tiles in a VSG scene.
//
// =============================================================================

#ifndef CH_TILE_DRAWS_VSG_H
#define CH_TILE_DRAWS_VSG_H

#include <chrono>
#include <deque>
#include <memory>
#include <unordered_map>
#include <vector>

#include "chrono_vsg/ChVisualSystemVSG.h"

#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/painters/ChTilePainter.h"
#include "chrono_planet/visualization/ChGroundDetail.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Draws terrain tiles that come and go under a VSG switch node. Tiles of one material share one set of pipeline state, so
/// adding a tile costs only the upload of its vertices. Each tile changes on the GPU from its own shape to its parent's with
/// distance from the camera, and a tile that comes too late for that to hide it can ease in over time. Used by
/// ChPlanetVisualizationVSG.
class CH_PLANET_API ChTileDrawsVSG {
  public:
    /// What the GPU is given of a tile.
    struct Geometry {
        std::shared_ptr<ChVisualMaterial> material;
        vsg::ref_ptr<vsg::VertexIndexDraw> draw;
        vsg::ref_ptr<vsg::uintArray2D> normal_map;
        vsg::ref_ptr<vsg::ushortArray2D> brightness_map;
        vsg::dsphere bound;  ///< around the tile in both its shapes
    };

    /// One tile on the GPU: its node, and the state of its material that it is drawn under.
    struct Draw {
        vsg::ref_ptr<vsg::StateGroup> state;
        vsg::ref_ptr<vsg::Node> node;
    };

    /// How far the relief detail is pressed flat at a vertex, from 0 to 1: in the tile's own shape (x) and its parent's (y).
    using Flattening = ChVector2d;

    ChTileDrawsVSG(vsg3d::ChVisualSystemVSG* vsys, vsg::ref_ptr<vsg::Switch> scene, const ChGroundDetail& detail);

    /// The geometry of a tile. `flattening` has a value per vertex, or none. The maps are those of ChTileNormalsVSG.
    /// `ease_group` is 0 for a tile that has the shape for its distance as soon as it is drawn. A tile that eases in
    /// instead has the number of its group: all that are first drawn together, counted from 1 (see StartEase).
    /// Thread-safe.
    static Geometry MakeGeometry(const ChTileMesh& tile,
                                 const ChTilePlacement& placement,
                                 const ChTileLook& look,
                                 const std::vector<Flattening>& flattening,
                                 vsg::ref_ptr<vsg::uintArray2D> normal_map,
                                 vsg::ref_ptr<vsg::ushortArray2D> brightness_map,
                                 unsigned int ease_group = 0);

    /// Copy tiles to the GPU, all at once, which costs much less than one by one. They are not drawn yet.
    std::vector<Draw> Upload(const std::vector<Geometry>& tiles);

    /// Draw a tile from now on.
    void Show(const Draw& draw) { draw.state->addChild(draw.node); }

    /// Stop drawing a tile.
    void Remove(const Draw& draw);

    /// Ease in the tiles of a group, which are drawn from now on: they start in their parents' shapes, as the tiles they
    /// replace had them, and take `duration` (s) to reach the shapes for their distance; none if it is 0. Groups start in
    /// the order of their numbers.
    void StartEase(unsigned int group, double duration);

    /// Remove every tile and the state built for them, and draw those to come as given.
    void Reset(bool wireframe, bool cast_shadows);

    /// Start a frame: set where the tiles of each level change shape, for a camera at a position in the scene's frame,
    /// and how far along the groups that ease in are.
    void BeginFrame(const ChVector3d& camera, const std::vector<ChMorphRange>& ranges);

  private:
    /// State shared by the tiles of a material.
    struct MaterialState {
        vsg::ref_ptr<vsg::StateGroup> group;
        vsg::ref_ptr<vsg::PipelineLayout> layout;
    };

    /// A group of tiles on its way to the shapes for their distance.
    struct Ease {
        unsigned int group;
        std::chrono::steady_clock::time_point start;
        double duration;
    };

    const MaterialState& StateFor(const std::shared_ptr<ChVisualMaterial>& material);

    vsg3d::ChVisualSystemVSG* m_vsys;
    vsg::ref_ptr<vsg::Switch> m_scene;
    ChGroundDetail m_detail;
    vsg::ref_ptr<vsg::vec4Array> m_morph;  ///< the camera, the morph range of each level, then the eases (see ChGroundShadingVSG)
    std::vector<Ease> m_eases;             ///< under way
    unsigned int m_latest_group = 0;       ///< the last to start
    vsg::ref_ptr<vsg::Sampler> m_normal_sampler;
    std::unordered_map<std::shared_ptr<ChVisualMaterial>, MaterialState> m_states;
    /// What was removed in each of the last frames, the latest last: the GPU may still be drawing it.
    std::deque<std::vector<vsg::ref_ptr<vsg::Node>>> m_removed;
    bool m_wireframe = false;
    bool m_cast_shadows = true;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
