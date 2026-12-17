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
// The terrain tiles in a VSG scene, added and removed as the quadtree changes.
//
// =============================================================================

#ifndef CH_TILE_DRAWS_VSG_H
#define CH_TILE_DRAWS_VSG_H

#include <deque>
#include <memory>
#include <unordered_map>
#include <vector>

#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_vsg/ChVisualSystemVSG.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/visualization/ChGroundDetail.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Draws terrain tiles that come and go under a VSG switch node. Tiles of one material share one set of pipeline state,
/// built on first use, so adding a tile costs only the upload of its vertices. Each tile changes on the GPU from its own
/// shape to its parent's with distance from the camera, so it can take its parent's place, or give it back, unseen.
/// Use from a plugin's OnRender, save for MakeGeometry.
class CH_PLANET_API ChTileDrawsVSG {
  public:
    /// What the GPU is given of a tile.
    struct Geometry {
        vsg::ref_ptr<vsg::VertexIndexDraw> draw;
        vsg::ref_ptr<vsg::uintArray2D> normal_map;
        vsg::dsphere bound;  ///< around the tile in both its shapes
    };

    /// One tile on the GPU: its node, and the state of its material that it is drawn under.
    struct Draw {
        vsg::ref_ptr<vsg::StateGroup> state;
        vsg::ref_ptr<vsg::Node> node;
    };

    ChTileDrawsVSG(vsg3d::ChVisualSystemVSG* vsys, vsg::ref_ptr<vsg::Switch> scene);

    /// What the ground is like at a vertex. Where a pair of values is given, they are for the tile's own shape (x) and
    /// for its parent's (y), each from 0 to 1.
    struct Ground {
        ChVector2d place;       ///< in the tile, from its south-west corner (0, 0) to its north-east one (1, 1)
        ChVector2d flattening;  ///< share of the relief detail pressed flat
        ChVector2d disturbed;   ///< how far the mesh's normal stands in for the normal map's, which is of undisturbed ground
    };

    /// The geometry of a tile of a quadtree level, given in the scene's frame in its own shape and in its parent's. The
    /// two meshes have the same faces, and a normal per vertex. If the first has a color per vertex
    /// (ChTriangleMeshConnected::GetCoordsColors) it multiplies the material's, and if it has a texture coordinate per
    /// vertex (GetCoordsUV) the material's textures are drawn by them. `ground` has an entry per vertex.
    /// Thread-safe.
    static Geometry MakeGeometry(const ChTriangleMeshConnected& mesh,
                                 const ChTriangleMeshConnected& parent_shape,
                                 const std::vector<Ground>& ground,
                                 const vsg::ref_ptr<vsg::uintArray2D>& normal_map,
                                 int level);

    /// A tile to be drawn with a material.
    struct Request {
        Geometry geometry;
        std::shared_ptr<ChVisualMaterial> material;
    };

    /// Copy tiles to the GPU, all at once, which costs much less than one by one. They are not drawn yet.
    std::vector<Draw> Upload(const std::vector<Request>& tiles);

    /// Draw a tile from now on.
    void Show(const Draw& draw) { draw.state->addChild(draw.node); }

    /// Stop drawing a tile.
    void Remove(const Draw& draw);

    /// Remove every tile, and the state built for them.
    void Clear();

    /// Start a frame: set where the tiles of each level change shape, for a camera at a position in the scene's frame.
    void BeginFrame(const ChVector3d& camera, const std::vector<ChMorphRange>& ranges);

    /// Set the detail drawn on tiles whose state is built from now on.
    void SetDetail(const ChGroundDetail& detail) { m_detail = detail; }

    /// Build state for wireframe drawing from now on (default: false); Clear to apply it to tiles drawn so far.
    void SetWireframe(bool val) { m_wireframe = val; }

    /// Show or hide the tiles.
    void SetVisible(bool val);

    /// Draw the tiles into the visual system's shadow maps, too (default: true).
    void SetCastShadows(bool val);

  private:
    /// State shared by the tiles of a material.
    struct MaterialState {
        vsg::ref_ptr<vsg::StateGroup> group;
        vsg::ref_ptr<vsg::PipelineLayout> layout;
    };

    const MaterialState& StateFor(const std::shared_ptr<ChVisualMaterial>& material);

    /// Which of the scene's traversals draw the tiles.
    vsg::Mask GetMask() const;

    vsg3d::ChVisualSystemVSG* m_vsys;
    vsg::ref_ptr<vsg::Switch> m_scene;
    vsg::ref_ptr<vsg::vec4Array> m_morph;  ///< the camera, then the morph range of each level
    std::unordered_map<std::shared_ptr<ChVisualMaterial>, MaterialState> m_states;
    vsg::ref_ptr<vsg::Sampler> m_normal_sampler;
    /// What was removed in each of the last frames, the latest last: the GPU may still be drawing it.
    std::deque<std::vector<vsg::ref_ptr<vsg::Node>>> m_removed;
    ChGroundDetail m_detail;
    bool m_wireframe = false;
    bool m_visible = true;
    bool m_cast_shadows = true;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
