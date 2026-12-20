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
// VSG plugin that draws the terrain of a planet.
//
// =============================================================================

#ifndef CH_PLANET_VISUALIZATION_VSG_H
#define CH_PLANET_VISUALIZATION_VSG_H

#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

#include "chrono_vsg/ChGuiComponentVSG.h"
#include "chrono_vsg/ChVisualSystemVSG.h"

#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/painters/ChTilePainter.h"
#include "chrono_planet/visualization/ChGroundDetail.h"
#include "chrono_planet/visualization/ChTileDrawsVSG.h"
#include "chrono_planet/visualization/ChTerrainShadowsVSG.h"
#include "chrono_planet/visualization/ChTileLoaderVSG.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// VSG plugin that draws the tiles of a quadtree, whose level of detail follows the camera and the window. New tiles are
/// made ready in the background, a few frames behind the camera and a few at a time: where the camera looks first, and
/// the coarsest first. Each lot takes the place of the tiles it replaces all at once. Settings may change at any time,
/// which builds the tiles again, unless stated otherwise.
class CH_PLANET_API ChPlanetVisualizationVSG : public vsg3d::ChVisualSystemVSGPlugin {
  public:
    /// Draw a quadtree in the frame of a system at the given site, which has the planet laid out as `shape`. From the first
    /// frame on the quadtree is updated on another thread: make its settings before.
    ChPlanetVisualizationVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChSiteFrame& site, ChTilePlacement::Shape shape = ChTilePlacement::Shape::SITE);

    /// Set the material of the ground (default: a matte neutral grey).
    void SetMaterial(std::shared_ptr<ChVisualMaterial> material);

    /// Change the look of the ground from place to place. Painters work in the order they were added.
    void AddPainter(std::shared_ptr<const ChTilePainter> painter);

    /// Set how bright the ground is from place to place, in the detail of pixels (default: none, the same everywhere). It
    /// multiplies the color that the material and the painters give the ground.
    void SetGroundBrightness(std::shared_ptr<const ChGroundBrightness> brightness);

    /// Set what is drawn on the ground below the detail of its mesh (default: fine relief and tones of a regolith). Where a
    /// ChDeformationFilter has the ground pressed down, its relief goes flat. Call before the first frame.
    void SetGroundDetail(const ChGroundDetail& detail) { m_detail = detail; }

    /// Fix the Sun in the planet's sky, at a planet-centered direction. The visual system's light then shines from there, and
    /// the terrain casts shadows on itself, and on what else the system draws within 256 m of where the camera looks (see
    /// ChTerrainShadowsVSG), if the plugin was attached before the system was initialized. By default the light stays as
    /// set in the visual system and terrain casts none.
    void SetSunDirection(const ChVector3d& to_sun);

    /// Draw tiles as wireframe (default: false).
    void SetWireframe(bool val);

    /// Color the ground by the depth (m) of ruts, with a checkbox for it on the panel (see ChDeformationPainter).
    void SetDeformationColoring(std::shared_ptr<ChDeformationFilter> filter, double range = 0.05);

    /// Hold each frame until the ground of the view before it is loaded (default: false, tiles come when they are ready
    /// and coarser ones are drawn until then). It is for a camera that passes over ground faster than tiles load, as when
    /// a clock runs fast: frames then take as long as their tiles do, and none shows ground that is still coarse.
    void SetWaitForTiles(bool val) { m_wait_for_tiles = val; }

    /// Set how long (s) a tile takes to come in when it is late: when the camera is already nearer than where the tile
    /// would have taken the place of a coarser one unseen (default: 0.5; 0: at once). It starts in the shape and shading
    /// of the coarser tile and eases to its own, instead of showing all its detail from one frame to the next.
    void SetEaseTime(double seconds) { m_ease_time = seconds; }

    /// Show a small "Planet terrain" panel (default: true). Call before attaching the plugin.
    void SetShowGui(bool val) { m_show_gui = val; }

    /// Number of tiles currently in the scene.
    size_t GetNumTiles() const { return m_tiles.size(); }

    virtual void OnAttach() override;
    virtual void OnBindAssets() override;
    virtual void OnRender() override;

  private:
    class GuiVSG;

    /// Tiles on their way to the scene.
    struct Arrival {
        ChTileLoaderVSG::Change change;
        std::vector<ChTileDrawsVSG::Draw> uploaded;  ///< of the first of those added
    };

    /// Bring what was loaded into the scene, and start loading for a view.
    void StreamTiles(const ChTileLoaderVSG::View& view);
    /// Take the next step with the tiles on their way, or all of them.
    void Receive(bool wait);
    /// Put the tiles on their way, all uploaded, in the place of those they replace.
    void Show();

    std::shared_ptr<ChPlanetQuadtree> m_quadtree;
    ChTilePlacement m_placement;
    std::shared_ptr<ChVisualMaterial> m_material;
    std::vector<std::shared_ptr<const ChTilePainter>> m_painters;
    std::shared_ptr<const ChGroundBrightness> m_brightness;
    std::shared_ptr<const ChTilePainter> m_deformation_painter;
    bool m_coloring = true;  ///< use the deformation painter, if there is one
    ChGroundDetail m_detail;
    std::optional<ChVector3d> m_to_sun;
    bool m_wireframe = false;
    bool m_wait_for_tiles = false;
    double m_ease_time = 0.5;
    bool m_show_gui = true;
    bool m_rebuild = true;  ///< something that is part of the tiles changed since the last load

    vsg::ref_ptr<vsg::MatrixTransform> m_frame;  ///< where the round planet lies under the camera
    std::unique_ptr<ChTileDrawsVSG> m_draws;
    std::unordered_map<std::uint64_t, ChTileDrawsVSG::Draw> m_tiles;  ///< tiles in the scene, by mesh id
    std::vector<ChMorphRange> m_morph_ranges;                         ///< where they change shape, by level
    double m_lowest = 0, m_highest = 0;                               ///< elevations among them
    std::future<ChTileLoaderVSG::Change> m_loading;                   ///< valid while tiles are being loaded
    std::optional<Arrival> m_arrival;
    ChTileLoaderVSG m_loader;  ///< has the quadtree from the first frame on
    std::unique_ptr<ChTerrainShadowsVSG> m_terrain_shadows;  ///< on what is not terrain
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
