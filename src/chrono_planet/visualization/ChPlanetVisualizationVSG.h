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
// VSG plugin drawing the quadtree terrain around the camera in a site frame.
//
// =============================================================================

#ifndef CH_PLANET_VISUALIZATION_VSG_H
#define CH_PLANET_VISUALIZATION_VSG_H

#include <cstdint>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

#include "chrono/assets/ChColormap.h"
#include "chrono/assets/ChVisualMaterial.h"

#include "chrono_vsg/ChGuiComponentVSG.h"
#include "chrono_vsg/ChVisualSystemVSG.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/ChGroundImage.h"
#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/filters/ChDeformationFilter.h"
#include "chrono_planet/painters/ChTilePainter.h"
#include "chrono_planet/visualization/ChTileDrawsVSG.h"
#include "chrono_planet/visualization/ChTileLoaderVSG.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// VSG plugin that mirrors the quadtree's resident tiles into the scene.
/// The level of detail follows the camera. New tiles are made ready in the background, a few frames behind it, and take
/// the place of the old ones all at once (see SetLoadInBackground). The planet is drawn round, while the site frame
/// physics runs in is flat: the two touch under the camera, wherever it goes, so the drawn ground about it is the
/// surface that vehicle::PlanetTerrain and vehicle::PlanetSCMTerrain put under the wheels, and at a distance d it lies
/// d^2 / 2R lower, less than a pixel for kilometers. The site frame must be on the same body as the quadtree's surface.
/// For a system whose own frame has the planet round, see the constructor.
/// Tiles use the visual system's PBR pipeline with one material.
class CH_PLANET_API ChPlanetVisualizationVSG : public vsg3d::ChVisualSystemVSGPlugin {
  public:
    /// Construct the plugin over a quadtree, drawn in the frame of a system at the given site. `shape` is how that
    /// system has the planet laid out: as the site's flat frame, for physics on the ground, or as a SPHERE that stays
    /// where it is, for one that takes off from the site or lands there, however far that brings it.
    ChPlanetVisualizationVSG(std::shared_ptr<ChPlanetQuadtree> quadtree,
                             const ChSiteFrame& site,
                             ChTilePlacement::Shape shape = ChTilePlacement::Shape::SITE);
    ~ChPlanetVisualizationVSG();

    /// Set the material of the ground (default: a matte neutral grey). Painters change it from tile to tile.
    void SetMaterial(std::shared_ptr<ChVisualMaterial> material);

    /// Change the look of the ground from place to place, with a painter of your own or one of the module's (see
    /// ChTilePainter). Painters work in the order they were added, after the ground image and before the deformation
    /// coloring. The tiles in the scene are painted again.
    void AddPainter(std::shared_ptr<const ChTilePainter> painter);
    /// Take a painter away again.
    void RemovePainter(const std::shared_ptr<const ChTilePainter>& painter);

    /// Set what is drawn on the ground below the detail of its mesh (default: fine relief and tones of a regolith).
    /// Where a ChDeformationFilter of the drawn surface has the ground pressed down, its relief goes flat with the
    /// mesh's. Call before the first frame.
    void SetGroundDetail(const ChGroundDetail& detail) { m_detail = detail; }

    /// Fix the Sun in the planet's sky, at a planet-centered direction. The visual system's light then shines from there,
    /// turning as the planet rolls along under the camera, and the terrain casts shadows on itself, out to where the body
    /// curves away. By default the light stays as set in the visual system and terrain casts none.
    /// The shadows are part of the tiles, which a call while running rebuilds. They hold for the terrain only, without
    /// what a filter changes at run time. The terrain is then left out of the visual system's shadow maps, where it would
    /// cast them again.
    void SetSunDirection(const ChVector3d& to_sun);

    /// Drape an image of the ground over the terrain inside the rectangle it covers, as a ChImagePainter does. One image:
    /// add painters for more. An empty image is none.
    void SetGroundImage(const ChGroundImage& image);

    /// Draw tiles as wireframe (default: false). Can be toggled at any time, which rebuilds the tiles in the scene.
    void SetWireframe(bool val);
    bool GetWireframe() const { return m_wireframe; }

    /// Color the terrain by the depth of a deformation filter's changes, as a ChDeformationPainter does, with a checkbox
    /// for it on the panel. Pass null to turn it off.
    void SetDeformationColoring(std::shared_ptr<ChDeformationFilter> filter,
                                double range = 0.05,
                                ChColormap::Type colormap = ChColormap::Type::JET);

    /// Turn deformation coloring on or off, keeping the filter.
    void EnableDeformationColoring(bool val);
    bool IsDeformationColoringEnabled() const { return m_coloring; }
    bool HasDeformationColoring() const { return m_deformation_painter != nullptr; }

    /// Leave the terrain out of a rectangle of site x/y, cutting the faces that cross its edges, where other ground
    /// takes over, such as a work site modeled on its own. The tiles in the scene are rebuilt.
    void AddHole(const ChSiteRegion& hole) {
        m_holes.push_back(hole);
        m_rebuild = true;
    }

    /// Load tiles in the background while frames go on (true, the default), or have each frame wait for the tiles of its
    /// own view (false): for a sequence of images that must come out the same every time.
    /// The first frame always waits.
    void SetLoadInBackground(bool val) { m_load_in_background = val; }
    bool GetLoadInBackground() const { return m_load_in_background; }

    /// Stop (false) or resume (true, the default) telling the quadtree the window's height and the camera's field of
    /// view, which keeps the detail on screen the same when the window is resized. Stop it when the quadtree's detail
    /// should follow another camera than the window's, and call ChPlanetQuadtree::SetViewport for that one.
    void SetLodFromWindow(bool val) { m_lod_from_window = val; }
    bool GetLodFromWindow() const { return m_lod_from_window; }

    /// Show a small "Planet terrain" panel with a wireframe checkbox and tile counts (default: true).
    /// Call before attaching the plugin to have it take effect from the first frame.
    void SetShowGui(bool val);

    /// Show or hide the terrain.
    void SetVisible(bool val);

    /// Number of tiles currently in the scene.
    size_t GetNumTiles() const { return m_tiles.size(); }

    /// The quadtree this plugin drives. From the first frame on it is updated on another thread, and only its counts of
    /// root tiles and rebuilt tiles may be asked for: make its settings before.
    std::shared_ptr<ChPlanetQuadtree> GetQuadtree() const { return m_quadtree; }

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

    /// Start loading the tiles for a view, and bring what was loaded before into the scene.
    void StreamTiles(const ChTileLoaderVSG::View& view);
    /// Start loading, with the settings made since the last time.
    void StartLoading(const ChTileLoaderVSG::View& view);
    /// Upload the next of the tiles on their way, or all of them.
    void Upload(bool all);
    /// Put the tiles on their way, all uploaded, in the place of those they replace.
    void Show();

    /// Distance (m) from a camera at an elevation to the farthest ground that can show over the body's horizon.
    double GetViewDistance(double elevation) const;

    std::shared_ptr<ChPlanetQuadtree> m_quadtree;
    ChTilePlacement m_system;     // how the planet lies in the system's frame
    ChTilePlacement m_placement;  // where the tiles are: on the round planet, which rolls along under the camera if the system's is flat
    std::shared_ptr<ChVisualMaterial> m_material;
    ChGroundDetail m_detail;
    bool m_wireframe = false;
    bool m_visible = true;
    bool m_show_gui = true;
    std::shared_ptr<const ChTilePainter> m_image_painter;  ///< the ground image, if any
    std::vector<std::shared_ptr<const ChTilePainter>> m_painters;
    std::shared_ptr<const ChTilePainter> m_deformation_painter;  ///< the deformation coloring, if any
    bool m_coloring = false;
    std::vector<ChSiteRegion> m_holes;  ///< rectangles of site x/y left out
    std::optional<ChVector3d> m_to_sun;  ///< planet-centered unit vector, if the Sun is fixed in the planet's sky
    bool m_rebuild = true;              ///< something that is part of the tiles changed since the last load
    std::shared_ptr<vsg3d::ChGuiComponentVSG> m_gui;

    vsg::ref_ptr<vsg::MatrixTransform> m_roll;  ///< where the planet has rolled to
    vsg::ref_ptr<vsg::Switch> m_terrain_scene;  ///< VSG scene holding the tiles
    /// Draws the tiles. They all share the pipeline state of one material, so a new tile costs the upload of its
    /// vertices and no more.
    std::unique_ptr<ChTileDrawsVSG> m_draws;
    std::unordered_map<std::uint64_t, ChTileDrawsVSG::Draw> m_tiles;     ///< tiles in the scene, by mesh id; no node if nothing of it shows
    std::optional<Arrival> m_arrival;
    std::vector<ChMorphRange> m_morph_ranges;  ///< where the tiles in the scene change shape, by level
    double m_lowest = 0, m_highest = 0;        ///< elevations among the tiles in the scene
    bool m_load_in_background = true;
    bool m_lod_from_window = true;             ///< tell the quadtree the window's size and field of view
    ChTileLoaderVSG m_loader;                  ///< has the quadtree from the first frame on
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
