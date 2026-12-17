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
// Curiosity on Mars. The rover drives a gentle S-curve over the ground of the
// Mars preset (ChMars): craters with Martian depth and rim laws, a patchy cover
// of rocks and regolith roughness, under Mars gravity. It rides a PlanetTerrain
// collision patch that is rebuilt as the rover nears its edge, among procedural
// boulders spawned around it as it goes. The ChPlanetVisualizationVSG plugin
// streams the quadtree tiles around the chase camera, and an ImGui panel shows
// where the rover is on the planet.
//
// Command line: one JSON terrain file (see ChPlanetTerrainFile.h), or raster
// paths (any GDAL elevation raster, such as a MOLA or HiRISE terrain model) to
// drive on real terrain; with none, the preset's procedural ground. Flags:
// --no-rocks, --wireframe.
//
// =============================================================================

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolver.h"

#include "chrono_models/robot/curiosity/Curiosity.h"

#include "chrono_planet/ChRockBodies.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/mars/ChMars.h"

#include "PlanetDemoSetup.h"
#include "chrono_planet/visualization/ChPlanetVisualizationVSG.h"

#include "chrono_vehicle/terrain/PlanetTerrain.h"

#include "chrono_vsg/ChGuiComponentVSG.h"
#include "chrono_vsg/ChVisualSystemVSG.h"


using namespace chrono;
using namespace chrono::planet;
using namespace chrono::vehicle;
using namespace chrono::curiosity;

// Where on Mars (Gale crater's coordinates; the preset's ground is procedural, so any place does) and the quadtree
// zoom the physics surface is sampled at.
const double site_lon = 137.44;
const double site_lat = -4.59;
const int zoom = 15;

// Quadtree root tile size (deg) and ring half-width (tiles).
const double root_tile_deg = 15.0;
const int view_range_tiles = 10;

// Physics
const double gravity = ChMars::kGravity;
const double step_size = 1e-3;
const int render_steps = 20;  // simulation steps per rendered frame

// Rigid patch that follows the rover
const double patch_size = 40.0;
const double patch_resolution = 0.25;
const double rebuild_margin = 8.0;

// Boulders: every rock at least this big within this distance of the rover. Mars is rocky (the preset covers 8% of
// the ground on average), and each rock is a body, so smaller ones are left out: they are in neither the drawn
// ground nor the contact.
const double rock_min_radius = 0.2;
const double rock_spawn_radius = 25.0;

// Curiosity's wheels. The rover is drawn with its real wheels, but for contact each wheel's triangle mesh is
// replaced by a cylinder: Bullet resolves a cylinder against the terrain mesh far faster than mesh against
// mesh (the terrain patch is tens of thousands of triangles), and on rigid ground the grousers add little.
// Set cylinder_wheel_collision to false to keep the wheel meshes for contact.
const CuriosityWheelType wheel_type = CuriosityWheelType::RealWheel;
const bool cylinder_wheel_collision = true;
const double wheel_radius = 0.25;
const double wheel_width = 0.40;

// -----------------------------------------------------------------------------
// Values the GUI panel shows
// -----------------------------------------------------------------------------
struct RoverStats {
    double lon = 0, lat = 0, elev = 0;
    double speed = 0, distance = 0;
    double pitch_deg = 0, roll_deg = 0;
    int tiles = 0, rebuilds = 0, rocks = 0;
};

class PlanetStatsVSG : public vsg3d::ChGuiComponentVSG {
  public:
    PlanetStatsVSG(const RoverStats& stats) : m_stats(stats) {}

    virtual void render(vsg::CommandBuffer& cb) override {
        ImGui::SetNextWindowSize(ImVec2(0.0f, 0.0f));
        ImGui::Begin("Planet");
        if (ImGui::BeginTable("Rover", 2, ImGuiTableFlags_BordersOuter | ImGuiTableFlags_SizingFixedFit)) {
            Row("Longitude (deg)", "%10.6f", m_stats.lon);
            Row("Latitude (deg)", "%10.6f", m_stats.lat);
            Row("Elevation (m)", "%10.2f", m_stats.elev);
            Row("Speed (m/s)", "%6.2f", m_stats.speed);
            Row("Distance (m)", "%8.1f", m_stats.distance);
            Row("Pitch / roll (deg)", "%5.1f / %5.1f", m_stats.pitch_deg, m_stats.roll_deg);
            ImGui::EndTable();
        }
        if (ImGui::BeginTable("Terrain", 2, ImGuiTableFlags_BordersOuter | ImGuiTableFlags_SizingFixedFit)) {
            Row("Tiles in scene", "%d", m_stats.tiles);
            Row("Patch rebuilds", "%d", m_stats.rebuilds);
            Row("Boulders", "%d", m_stats.rocks);
            ImGui::EndTable();
        }
        ImGui::End();
    }

  private:
    template <typename... Args>
    static void Row(const char* label, const char* fmt, Args... args) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(label);
        ImGui::TableNextColumn();
        ImGui::Text(fmt, args...);
    }

    const RoverStats& m_stats;
};

// -----------------------------------------------------------------------------

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    // Command line: flags, then GeoTIFF paths.
    bool use_rocks = true;
    bool wireframe = false;
    std::vector<ChGeoTiffSource> dems;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--no-rocks"))
            use_rocks = false;
        else if (!std::strcmp(argv[i], "--wireframe"))
            wireframe = true;
        else {
            dems.push_back({argv[i]});
        }
    }

    // Surface, site frame and quadtree world
    // One surface for physics and rendering, so the wheels ride the drawn ground.
    auto surface = CreatePresetSurface(ChMars(), dems, zoom, root_tile_deg);
    if (!surface)
        return 1;
    ChSiteFrame site = surface->MakeSiteFrame(site_lon, site_lat);
    std::cout << "Site origin elevation: " << site.GetOriginElevation() << " m" << std::endl;

    auto world = chrono_types::make_shared<ChPlanetQuadtree>(surface, view_range_tiles);

    // Multibody system
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -gravity));
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(150);
    sys.SetNumThreads(1, 1, 4);

    auto ground_mat = chrono_types::make_shared<ChContactMaterialNSC>();
    ground_mat->SetFriction(0.9f);
    ground_mat->SetRestitution(0.01f);

    // Rigid terrain patch
    PlanetTerrain terrain(&sys, surface, site);
    terrain.SetPatchSize(patch_size);
    terrain.SetPatchResolution(patch_resolution);
    terrain.SetRebuildMargin(rebuild_margin);
    terrain.SetContactMaterial(ground_mat);
    terrain.Initialize();
    // The ground body gets the family the boulders ignore; a rebuild creates a new body, so this is repeated then.
    terrain.GetGroundBody()->GetCollisionModel()->SetFamily(ChRockBodies::kTerrainFamily);

    // Rover, facing east, resting just above the highest ground under its wheels
    auto driver = chrono_types::make_shared<CuriosityDCMotorControl>();
    Curiosity rover(&sys, CuriosityChassisType::FullRover, wheel_type);
    rover.SetDriver(driver);
    rover.SetWheelContactMaterial(ground_mat);

    double ground = -1e9;
    for (double wx : {-1.163, -0.089, 1.095})
        for (double wy : {-1.194, 1.194})
            ground = std::max(ground, terrain.GetHeight(ChVector3d(wx, wy, 0)));
    // The rover's frame is at the level of the ground under its wheels
    rover.Initialize(ChFrame<>(ChVector3d(0, 0, ground + 0.15), QUNIT));
    auto chassis = rover.GetChassis()->GetBody();

    // Swap the wheel collision meshes for cylinders (before the first step, when collision models are bound).
    // The wheel spins about its local y axis, so the cylinder's axis (z by default) is rotated onto y.
    if (cylinder_wheel_collision) {
        for (auto id : {C_LF, C_RF, C_LM, C_RM, C_LB, C_RB}) {
            auto wheel = rover.GetWheel(id)->GetBody();
            wheel->GetCollisionModel()->Clear();
            auto cyl = chrono_types::make_shared<ChCollisionShapeCylinder>(ground_mat, wheel_radius, wheel_width);
            wheel->AddCollisionShape(cyl, ChFrame<>(VNULL, Q_ROTATE_Z_TO_Y));
        }
    }

    // Boulder field, seeded around the site before the rover moves
    ChRockBodies boulders(&sys, surface, site, ground_mat, rock_min_radius);
    boulders.SetColor(ChColor(0.66f, 0.43f, 0.32f));
    if (use_rocks)
        boulders.Update(chassis->GetPos(), rock_spawn_radius);
    std::cout << "Boulders around the site: " << boulders.GetNumRocks() << std::endl;

    // Visualization: quadtree tiles around the camera, plus the rover and rocks
    auto vis_planet = chrono_types::make_shared<ChPlanetVisualizationVSG>(world, site);
    auto ground_vis = chrono_types::make_shared<ChVisualMaterial>();  // rust-colored regolith
    ground_vis->SetDiffuseColor(ChColor(0.76f, 0.48f, 0.33f));
    ground_vis->SetRoughness(1.0f);
    ground_vis->SetMetallic(0.0f);
    vis_planet->SetMaterial(ground_vis);
    ChGroundDetail detail;  // patches of darker sand
    detail.tone_wavelength = 160;
    detail.tone_octaves = 10;
    detail.tone_variation = 0.1;
    detail.patch_color = ChColor(0.60f, 0.36f, 0.25f);
    detail.patch_strength = 0.6;
    vis_planet->SetGroundDetail(detail);
    vis_planet->SetWireframe(wireframe);

    RoverStats stats;
    auto vis = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
    vis->AttachSystem(&sys);
    vis->AttachPlugin(vis_planet);
    vis->AddGuiComponent(chrono_types::make_shared<PlanetStatsVSG>(stats));
    vis->SetWindowTitle("Curiosity on Mars");
    vis->SetWindowSize(1280, 800);
    vis->SetWindowPosition(100, 100);
    vis->SetBackgroundColor(ChColor(0.80f, 0.63f, 0.47f));  // a dusty sky
    vis->AddCamera(chassis->GetPos() + ChVector3d(-6, -4, 2.5), chassis->GetPos());
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->SetCameraAngleDeg(40.0);
    vis->SetLightIntensity(1.0f);
    vis->SetLightDirection(1.2, 0.35);
    vis->Initialize();

    // Simulation loop
    const auto wall_start = std::chrono::steady_clock::now();
    int step = 0;
    ChVector3d last_pos = chassis->GetPos();
    while (vis->Run()) {
        const double time = sys.GetChTime();
        const ChVector3d pos = chassis->GetPos();
        const ChQuaterniond rot = chassis->GetRot();

        if (step % render_steps == 0) {
            // Chase camera behind the rover, along its heading
            const ChVector3d heading = rot.GetAxisX();
            vis->SetCameraPosition(pos - 6.0 * heading + ChVector3d(0, 0, 2.5));
            vis->SetCameraTarget(pos + ChVector3d(0, 0, 0.5));

            vis->BeginScene();
            vis->Render();
            vis->EndScene();
        }

        // Steering schedule: straight for 10 s, then a gentle S-curve (about 13 m turning radius) so the rover
        // keeps making headway and crosses patch and boulder spawn boundaries
        const double steering = time < 10.0 ? 0.0 : 0.10 * std::sin(0.20 * (time - 10.0));
        driver->SetSteering(steering);

        sys.DoStepDynamics(step_size);
        rover.Update();

        // Keep the collision patch and the boulder field around the rover
        if (terrain.UpdatePatch(pos)) {
            ++stats.rebuilds;
            terrain.GetGroundBody()->GetCollisionModel()->SetFamily(ChRockBodies::kTerrainFamily);
        }
        if (use_rocks && step % 200 == 0)
            boulders.Update(pos, rock_spawn_radius, vis.get());

        // Stats
        stats.distance += (pos - last_pos).Length();
        last_pos = pos;
        if (step % render_steps == 0) {
            site.ToLonLat(pos.x(), pos.y(), stats.lon, stats.lat);
            stats.elev = site.GetOriginElevation() + pos.z();
            stats.speed = chassis->GetLinVel().Length();
            const ChVector3d euler = rot.GetCardanAnglesXYZ();
            stats.roll_deg = euler.x() * CH_RAD_TO_DEG;
            stats.pitch_deg = euler.y() * CH_RAD_TO_DEG;
            stats.tiles = static_cast<int>(vis_planet->GetNumTiles());
            stats.rocks = static_cast<int>(boulders.GetNumRocks());
        }

        if (++step % 2000 == 0) {
            const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
            std::cout << "t = " << time << " s (" << time / wall << "x real time), at (" << pos.x() << ", " << pos.y()
                      << ") m, distance " << stats.distance
                      << " m, speed " << stats.speed << " m/s, patch rebuilds " << stats.rebuilds << ", boulders "
                      << stats.rocks << ", tiles " << stats.tiles << std::endl;
        }
    }

    return 0;
}
