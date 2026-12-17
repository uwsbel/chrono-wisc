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
#include <cmath>
#include <utility>

#include "chrono_vsg/utils/ChDataUtilsVSG.h"

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/painters/ChDeformationPainter.h"
#include "chrono_planet/painters/ChImagePainter.h"
#include "chrono_planet/visualization/ChPlanetVisualizationVSG.h"

namespace chrono {
namespace planet {

namespace {

// Tiles uploaded per frame: at least so many, and enough to have those of one change over with in so many frames.
constexpr size_t kFewestUploads = 16, kUploadFrames = 30;

}  // namespace

// The plugin's panel: a wireframe toggle and what the quadtree holds.
class ChPlanetVisualizationVSG::GuiVSG : public vsg3d::ChGuiComponentVSG {
  public:
    explicit GuiVSG(ChPlanetVisualizationVSG* plugin) : m_plugin(plugin) {}

    virtual void render(vsg::CommandBuffer& cb) override {
        // Top right, below the logo, clear of the visual system's own panel at the top left. Placed once the
        // display has a size (it is zero on the first frame), then left where the user moves it.
        const ImVec2 display = ImGui::GetIO().DisplaySize;
        if (!m_placed && display.x > 0) {
            ImGui::SetNextWindowPos(ImVec2(display.x - 10.0f, 100.0f), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
            m_placed = true;
        }
        ImGui::SetNextWindowSize(ImVec2(0.0f, 0.0f));
        ImGui::Begin("Planet terrain");
        bool wireframe = m_plugin->GetWireframe();
        if (ImGui::Checkbox("Wireframe", &wireframe))
            m_plugin->SetWireframe(wireframe);
        if (m_plugin->HasDeformationColoring()) {
            bool coloring = m_plugin->IsDeformationColoringEnabled();
            if (ImGui::Checkbox("Color by deformation", &coloring))
                m_plugin->EnableDeformationColoring(coloring);
        }
        ImGui::Text("Tiles in scene: %zu", m_plugin->GetNumTiles());
        ImGui::Text("Tiles rebuilt for changes: %lld", m_plugin->GetQuadtree()->GetNumRebuiltTiles());
        ImGui::End();
    }

  private:
    ChPlanetVisualizationVSG* m_plugin;
    bool m_placed = false;
};

ChPlanetVisualizationVSG::ChPlanetVisualizationVSG(std::shared_ptr<ChPlanetQuadtree> quadtree, const ChSiteFrame& site, ChTilePlacement::Shape shape)
    : m_quadtree(std::move(quadtree)),
      m_system(site, shape),
      m_placement(site, ChTilePlacement::Shape::SPHERE),
      m_loader(m_quadtree, m_placement) {
    m_material = chrono_types::make_shared<ChVisualMaterial>();
    m_material->SetDiffuseColor(ChColor(0.72f, 0.71f, 0.69f));
    m_material->SetRoughness(1.0f);
    m_material->SetMetallic(0.0f);
}

ChPlanetVisualizationVSG::~ChPlanetVisualizationVSG() {}

void ChPlanetVisualizationVSG::OnAttach() {
    m_vsys->SetCameraVertical(CameraVerticalDir::Z);
    m_gui = chrono_types::make_shared<GuiVSG>(this);
    m_gui->SetVisibility(m_show_gui);
    m_vsys->AddGuiComponent(m_gui);
}

void ChPlanetVisualizationVSG::SetMaterial(std::shared_ptr<ChVisualMaterial> material) {
    m_material = std::move(material);
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::AddPainter(std::shared_ptr<const ChTilePainter> painter) {
    m_painters.push_back(std::move(painter));
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::RemovePainter(const std::shared_ptr<const ChTilePainter>& painter) {
    m_painters.erase(std::remove(m_painters.begin(), m_painters.end(), painter), m_painters.end());
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::SetWireframe(bool val) {
    m_rebuild = m_rebuild || val != m_wireframe;
    m_wireframe = val;
}

void ChPlanetVisualizationVSG::SetDeformationColoring(std::shared_ptr<ChDeformationFilter> filter, double range, ChColormap::Type colormap) {
    m_deformation_painter = filter ? chrono_types::make_shared<ChDeformationPainter>(std::move(filter), range, colormap) : nullptr;
    m_coloring = m_deformation_painter != nullptr;
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::EnableDeformationColoring(bool val) {
    val = val && m_deformation_painter;
    m_rebuild = m_rebuild || val != m_coloring;
    m_coloring = val;
}

void ChPlanetVisualizationVSG::SetShowGui(bool val) {
    m_show_gui = val;
    if (m_gui)
        m_gui->SetVisibility(val);
}

void ChPlanetVisualizationVSG::SetSunDirection(const ChVector3d& to_sun) {
    m_to_sun = to_sun.GetNormalized();
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::SetGroundImage(const ChGroundImage& image) {
    m_image_painter = image.IsEmpty() ? nullptr : chrono_types::make_shared<ChImagePainter>(image);
    m_rebuild = true;
}

void ChPlanetVisualizationVSG::OnBindAssets() {
    m_terrain_scene = vsg::Switch::create();
    m_roll = vsg::MatrixTransform::create();
    m_roll->addChild(m_terrain_scene);
    m_vsys->GetVSGScene()->addChild(m_roll);
    m_draws = std::make_unique<ChTileDrawsVSG>(m_vsys, m_terrain_scene);
    m_draws->SetDetail(m_detail);
    m_draws->SetVisible(m_visible);
}

void ChPlanetVisualizationVSG::OnRender() {
    const ChVector3d camera = m_vsys->GetCameraPosition();
    const ChFrame<> roll = m_system.GetShape() == ChTilePlacement::Shape::SPHERE ? ChFrame<>() : m_placement.RollTo(camera);
    auto to_planet = [&](const ChVector3d& p) { return m_placement.ToPlanet(roll.TransformPointParentToLocal(p)); };

    // The view the tiles are drawn in, for the rules that count its pixels. A minimized window has no height
    ChTileLoaderVSG::View view{m_system.ToPlanet(camera), std::nullopt};
    if (m_lod_from_window && m_vsys->GetWindow()) {
        const VkExtent2D window = m_vsys->GetWindow()->extent2D();
        if (window.height > 0) {
            const double fov = util::deg2rad(m_vsys->GetCameraAngleDeg()), aspect = static_cast<double>(window.width) / window.height;
            view.window = {fov, static_cast<int>(window.height), to_planet(m_vsys->GetCameraTarget()) - to_planet(camera),
                           std::atan(std::tan(0.5 * fov) * std::hypot(1.0, aspect))};
        }
    }
    StreamTiles(view);

    m_roll->matrix = vsg::dmat4CH(roll, 1.0);
    m_draws->BeginFrame(roll.TransformPointParentToLocal(camera), m_morph_ranges);
    if (m_to_sun) {
        const ChVector3d to_sun = roll.TransformDirectionLocalToParent(m_placement.ToOriginAxes(*m_to_sun));
        m_vsys->SetLightDirection(std::fmod(std::atan2(to_sun.y(), to_sun.x()) + CH_2PI, CH_2PI), std::asin(std::clamp(to_sun.z(), -1.0, 1.0)));
    }
    const double elevation = view.camera.Length() - m_quadtree->GetSurface()->GetBody().GetRadius();
    m_vsys->SetCameraFarDistance(std::max(m_vsys->GetCameraFarDistance(), GetViewDistance(elevation)));
}

void ChPlanetVisualizationVSG::SetVisible(bool val) {
    m_visible = val;
    if (m_draws)
        m_draws->SetVisible(val);
}

double ChPlanetVisualizationVSG::GetViewDistance(double elevation) const {
    const double lowest = std::min(m_lowest, elevation), highest = std::max(m_highest, elevation);
    // From a height to where a line of sight grazes the lowest ground, and on to the highest ground behind it
    const double radius = m_quadtree->GetSurface()->GetBody().GetRadius() + lowest;
    auto to_horizon = [radius](double height) { return std::sqrt(height * (2.0 * radius + height)); };
    return to_horizon(elevation - lowest) + to_horizon(highest - lowest);
}

void ChPlanetVisualizationVSG::StreamTiles(const ChTileLoaderVSG::View& view) {
    auto receive = [this](bool wait) {
        if (!m_arrival)
            if (auto change = m_loader.Take(wait))
                m_arrival = Arrival{std::move(*change), {}};
        if (!m_arrival)
            return;
        Upload(wait || m_arrival->change.all);
        if (m_arrival->uploaded.size() == m_arrival->change.added.size())
            Show();
    };

    const bool wait = !m_load_in_background || m_tiles.empty();
    if (wait) {
        // What is on its way is for an earlier view
        while (m_arrival || !m_loader.IsIdle())
            receive(true);
        StartLoading(view);
    }
    receive(wait);
    if (!wait && m_loader.IsIdle())
        StartLoading(view);
}

void ChPlanetVisualizationVSG::StartLoading(const ChTileLoaderVSG::View& view) {
    if (std::exchange(m_rebuild, false)) {
        std::vector<std::shared_ptr<const ChTilePainter>> painters = m_painters;
        if (m_image_painter)
            painters.insert(painters.begin(), m_image_painter);
        if (m_coloring)
            painters.push_back(m_deformation_painter);
        m_loader.Reset({m_holes, m_to_sun, m_material, painters});
    }
    m_loader.Start(view);
}

void ChPlanetVisualizationVSG::Upload(bool all) {
    auto& [change, uploaded] = *m_arrival;
    if (change.all && uploaded.empty()) {
        // None of the state they were drawn with may be left
        m_draws->Clear();
        m_draws->SetWireframe(m_wireframe);
        m_draws->SetCastShadows(!m_to_sun);
        m_tiles.clear();
    }

    const size_t count = change.added.size(), first = uploaded.size();
    const size_t last = all ? count : std::min(count, first + std::max(kFewestUploads, count / kUploadFrames + 1));
    std::vector<ChTileDrawsVSG::Request> requests;
    for (size_t k = first; k < last; ++k)
        if (const auto& geometry = change.added[k].geometry)
            requests.push_back({*geometry, change.added[k].material});
    const auto draws = m_draws->Upload(requests);
    auto draw = draws.begin();
    for (size_t k = first; k < last; ++k)
        uploaded.push_back(change.added[k].geometry ? *draw++ : ChTileDrawsVSG::Draw());
}

void ChPlanetVisualizationVSG::Show() {
    const auto& [change, uploaded] = *m_arrival;
    for (const std::uint64_t id : change.dropped) {
        const auto tile = m_tiles.find(id);
        if (tile->second.node)
            m_draws->Remove(tile->second);
        m_tiles.erase(tile);
    }
    for (size_t k = 0; k < uploaded.size(); ++k) {
        if (uploaded[k].node)
            m_draws->Show(uploaded[k]);
        m_tiles.emplace(change.added[k].id, uploaded[k]);
    }
    m_morph_ranges = change.morph_ranges;
    m_lowest = change.lowest;
    m_highest = change.highest;
    m_arrival.reset();
}

}  // namespace planet
}  // namespace chrono
