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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "chrono_vsg/utils/ChDataUtilsVSG.h"

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/painters/ChDeformationPainter.h"
#include "chrono_planet/visualization/ChPlanetVisualizationVSG.h"

namespace chrono {
namespace planet {

namespace {

// Tiles uploaded per frame: at least so many, which keeps up with the tiles that load in a frame's time, and enough to
// have those of one change over with in so many frames. A tile takes a fifth of a millisecond, but now and then an upload
// takes tens of milliseconds, and longer the more tiles it has.
constexpr size_t kFewestUploads = 24, kUploadFrames = 30;

// The terrain's shadows on what else is drawn are kept over a square of ground of this side (m), in a map of so many
// texels a side.
constexpr double kShadowSide = 512;
constexpr int kShadowTexels = 1024;

}  // namespace

class ChPlanetVisualizationVSG::GuiVSG : public vsg3d::ChGuiComponentVSG {
  public:
    explicit GuiVSG(ChPlanetVisualizationVSG* plugin) : m_plugin(plugin) {}

    virtual void render(vsg::CommandBuffer& cb) override {
        // Top right, below the logo, then where the user moves it. The display has no size on the first frame
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        if (!m_placed && display.x > 0) {
            ImGui::SetNextWindowPos(ImVec2(display.x - 10.0f, 100.0f), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
            m_placed = true;
        }
        ImGui::SetNextWindowSize(ImVec2(0.0f, 0.0f));
        ImGui::Begin("Planet terrain");
        if (ImGui::Checkbox("Wireframe", &m_plugin->m_wireframe))
            m_plugin->m_rebuild = true;
        if (m_plugin->m_deformation_painter && ImGui::Checkbox("Color by deformation", &m_plugin->m_coloring))
            m_plugin->m_rebuild = true;
        ImGui::Text("Tiles in scene: %zu", m_plugin->GetNumTiles());
        ImGui::Text("Tiles rebuilt for changes: %lld", m_plugin->m_quadtree->GetNumRebuiltTiles());
        ImGui::End();
    }

  private:
    ChPlanetVisualizationVSG* m_plugin;
    bool m_placed = false;
};

ChPlanetVisualizationVSG::ChPlanetVisualizationVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChSiteFrame& site, ChTilePlacement::Shape shape)
    : m_quadtree(std::move(quadtree)), m_placement(site, shape), m_material(chrono_types::make_shared<ChVisualMaterial>()), m_loader(m_quadtree, m_placement) {
    m_material->SetDiffuseColor(ChColor(0.72f, 0.71f, 0.69f));
    m_material->SetRoughness(1.0f);
    m_material->SetMetallic(0.0f);
}

void ChPlanetVisualizationVSG::SetMaterial(std::shared_ptr<ChVisualMaterial> material) {
    m_material = std::move(material);
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::AddPainter(std::shared_ptr<const ChTilePainter> painter) {
    m_painters.push_back(std::move(painter));
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::SetGroundBrightness(std::shared_ptr<const ChGroundBrightness> brightness) {
    m_brightness = std::move(brightness);
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::SetSunDirection(const ChVector3d& to_sun) {
    m_to_sun = to_sun.GetNormalized();
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::SetWireframe(bool val) {
    m_wireframe = val;
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::SetDeformationColoring(std::shared_ptr<ChDeformationFilter> filter, double range) {
    m_deformation_painter = chrono_types::make_shared<ChDeformationPainter>(std::move(filter), range);
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::OnAttach() {
    m_vsys->SetCameraVertical(CameraVerticalDir::Z);
    // What the system binds from here on reads the terrain's shadows, which there are once the Sun has a direction
    m_terrain_shadows = std::make_unique<ChTerrainShadowsVSG>(m_quadtree->GetSurface(), m_placement, m_vsys->EnableShadowHeights(kShadowTexels), kShadowSide);
    if (m_show_gui)
        m_vsys->AddGuiComponent(chrono_types::make_shared<GuiVSG>(this));
}

void ChPlanetVisualizationVSG::OnBindAssets() {
    auto tiles = vsg::Switch::create();
    m_frame = vsg::MatrixTransform::create();
    m_frame->addChild(tiles);
    m_vsys->GetVSGScene()->addChild(m_frame);
    m_draws = std::make_unique<ChTileDrawsVSG>(m_vsys, tiles, m_detail);
}

void ChPlanetVisualizationVSG::OnRender() {
    const ChVector3d camera = m_vsys->GetCameraPosition();
    const ChFrame<> frame = m_placement.GetFrame(camera);
    auto to_planet = [&](const ChVector3d& p) { return m_placement.ToPlanet(frame.TransformPointParentToLocal(p)); };

    ChTileLoaderVSG::View view{to_planet(camera), 0, 0, VNULL, 0};
    if (m_vsys->GetWindow()) {
        const VkExtent2D window = m_vsys->GetWindow()->extent2D();
        view.fov = util::deg2rad(m_vsys->GetCameraAngleDeg());
        view.height = static_cast<int>(window.height);  // none if minimized
        view.axis = to_planet(m_vsys->GetCameraTarget()) - view.camera;
        view.half_angle = std::atan(std::tan(0.5 * view.fov) * std::hypot(1.0, static_cast<double>(window.width) / std::max(window.height, 1u)));
    }
    StreamTiles(view);

    m_frame->matrix = vsg::dmat4CH(frame, 1.0);
    m_draws->BeginFrame(frame.TransformPointParentToLocal(camera), m_morph_ranges);
    if (m_to_sun) {
        const ChVector3d to_sun = frame.TransformDirectionLocalToParent(m_placement.FromPlanetDirection(*m_to_sun));
        m_vsys->SetLightDirection(std::fmod(std::atan2(to_sun.y(), to_sun.x()) + CH_2PI, CH_2PI), std::asin(std::clamp(to_sun.z(), -1.0, 1.0)));
    }

    // See as far as a line of sight that grazes the lowest ground, and on to the highest ground behind it
    if (m_to_sun && m_terrain_shadows)
        m_terrain_shadows->Follow(m_vsys->GetCameraTarget(), *m_to_sun);

    const double radius = m_quadtree->GetSurface()->GetBody().GetRadius(), elevation = view.camera.Length() - radius;
    const double lowest = std::min(m_lowest, elevation), highest = std::max(m_highest, elevation);
    auto to_horizon = [&](double height) { return std::sqrt((height - lowest) * (2.0 * radius + lowest + height)); };
    m_vsys->SetCameraFarDistance(std::max(m_vsys->GetCameraFarDistance(), to_horizon(elevation) + to_horizon(highest)));
}

void ChPlanetVisualizationVSG::StreamTiles(const ChTileLoaderVSG::View& view) {
    auto load = [&] {
        if (std::exchange(m_rebuild, false)) {
            auto painters = m_painters;
            if (m_coloring && m_deformation_painter)
                painters.push_back(m_deformation_painter);
            m_loader.Reset({m_material, painters, m_to_sun, m_brightness});
        }
        // The first frame shows the ground as fine as it will be. Later tiles come a few at a time, unless frames wait
        m_loading = m_loader.Start(view, m_tiles.empty() || m_wait_for_tiles);
    };
    const bool first = m_tiles.empty();
    if (first)
        load();
    Receive(first || m_wait_for_tiles);
    // The next tiles are loaded while those that arrived are still on their way to the scene
    if (!m_loading.valid())
        load();
}

void ChPlanetVisualizationVSG::Receive(bool wait) {
    if (!m_arrival) {
        if (!wait && m_loading.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            return;
        m_arrival = Arrival{m_loading.get(), {}};
    }
    auto& [change, uploaded] = *m_arrival;
    if (change.all && uploaded.empty()) {
        // None of the state they were drawn with may be left
        m_draws->Reset(m_wireframe, !m_to_sun);
        m_tiles.clear();
    }
    const size_t count = change.geometry.size(), first = uploaded.size();
    const size_t last = wait || change.all ? count : std::min(count, first + std::max(kFewestUploads, count / kUploadFrames + 1));
    const auto draws = m_draws->Upload({change.geometry.begin() + first, change.geometry.begin() + last});
    uploaded.insert(uploaded.end(), draws.begin(), draws.end());
    if (last == count)
        Show();
}

void ChPlanetVisualizationVSG::Show() {
    const auto& [change, uploaded] = *m_arrival;
    for (const std::uint64_t id : change.dropped) {
        const auto tile = m_tiles.find(id);
        m_draws->Remove(tile->second);
        m_tiles.erase(tile);
    }
    for (size_t k = 0; k < uploaded.size(); ++k) {
        m_draws->Show(uploaded[k]);
        m_tiles.emplace(change.added[k], uploaded[k]);
    }
    // Tiles that frames wait for are never late
    if (change.ease_group > 0)
        m_draws->StartEase(change.ease_group, m_wait_for_tiles ? 0 : m_ease_time);
    m_morph_ranges = change.morph_ranges;
    m_lowest = change.lowest;
    m_highest = change.highest;
    m_arrival.reset();
}

}  // namespace planet
}  // namespace chrono
