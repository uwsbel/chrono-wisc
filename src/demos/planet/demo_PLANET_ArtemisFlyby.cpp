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
// The Moon's far south as the crew of Artemis II saw it on 6 April 2026. The
// camera rides along Orion's path past the Moon, from JPL Horizons, under the Sun
// of that day, and stops where the crew took three photographs, with the lens
// they used and the aim and roll worked out from the pictures. To compare, look
// up the photograph's number in the panel at images.nasa.gov. After the last one
// the camera follows the southern end of the lit Moon to the closest approach.
//
// Orion passed over the equator, so the ground in sight ends near 80 degrees
// south: the pole itself stays behind the edge of the Moon, and was in the dark.
//
// The ground is LOLA's, of the whole Moon and of its south pole (see
// data/planet/moon/README.md). Flags: --photo <1 to 3> (stay at that photograph),
// --speed <factor> (flight time over real time, default 60).
//
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChRealtimeStep.h"
#include "chrono/physics/ChSystemNSC.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/visualization/ChPlanetVisualizationVSG.h"

#include "chrono_vsg/ChGuiComponentVSG.h"
#include "chrono_vsg/ChVisualSystemVSG.h"

#include "PlanetDemoSetup.h"

using namespace chrono;
using namespace chrono::planet;

// Quadtree zoom of the surface, root tile size (deg), and ring half-width (tiles): the whole Moon.
const int zoom = 15;
const double root_tile_deg = 15.0;
const int view_range_tiles = 12;

// Frame time, and how long the flight stops at a photograph (s).
const double frame_time = 1.0 / 60.0;
const double stop_time = 6.0;

// The light, over what the demos on the ground use: about as the photographs are exposed.
const float exposure = 1.6f;

// Height of the camera's sensor (mm).
const double sensor_height = 23.9;

// When the flight starts and ends (s since 6 April 2026, 00:00 UTC).
const double start_time = 21 * 3600 + 15 * 60;
const double end_time = 23 * 3600 + 5 * 60;

// How a camera points: at a place on the Moon (degrees), with a planet-centered direction up in the picture.
struct Aim {
    double lon, lat;
    ChVector3d up;
    double focal_length;  // mm
};

struct Photograph {
    const char* id;
    double time;  // s since 6 April 2026, 00:00 UTC, from the camera's clock
    Aim aim;
};

// The aims are fitted: they bring the Moon's relief under that Sun over the picture.
const std::array<Photograph, 3> photographs = {{
    {"art002e020686", 21 * 3600 + 27 * 60 + 20, {-115.598, -45.226, {0.4780, -0.3458, 0.8074}, 152.5}},
    {"art002e010327", 21 * 3600 + 48 * 60 + 4, {-128.261, 1.325, {-0.5696, 0.8194, 0.0635}, 81.7}},
    {"art002e009283", 21 * 3600 + 58 * 60 + 14, {-134.712, -55.112, {-0.2357, 0.6041, 0.7613}, 397.6}},
}};

// What the camera holds at the end of the flight: the southern end of the lit Moon, north up.
const Aim last_aim = {-133.0, -66.0, {0.0, 0.0, 1.0}, 220.0};

// -----------------------------------------------------------------------------
// Orion's path
// -----------------------------------------------------------------------------
class Path {
  public:
    // Read lines of a time (s), and longitude and latitude (deg) and distance (km) from the Moon's center, then the
    // longitude and latitude under the Sun.
    explicit Path(const std::string& filename) {
        std::ifstream file(filename);
        std::string line;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#')
                continue;
            std::replace(line.begin(), line.end(), ',', ' ');
            std::istringstream fields(line);
            double time, lon, lat, distance, sun_lon, sun_lat;
            if (fields >> time >> lon >> lat >> distance >> sun_lon >> sun_lat) {
                m_times.push_back(time);
                m_positions.push_back(ChPlanetBody("Orion", 1000.0 * distance).ToCartesian(lon, lat, 0.0));
                m_suns.push_back(ChPlanetBody("Sun", 1.0).ToCartesian(sun_lon, sun_lat, 0.0));
            }
        }
    }

    bool Covers(double from, double to) const { return m_times.size() >= 4 && m_times[1] <= from && m_times[m_times.size() - 2] >= to; }

    // Orion's planet-centered position (m), and the direction toward the Sun.
    ChVector3d GetPosition(double time) const { return Interpolate(m_positions, time); }
    ChVector3d GetSun(double time) const { return Interpolate(m_suns, time).GetNormalized(); }

  private:
    // The cubic through the four nearest points: good to a meter at five minutes between them.
    ChVector3d Interpolate(const std::vector<ChVector3d>& points, double time) const {
        const auto next = std::upper_bound(m_times.begin(), m_times.end(), time) - m_times.begin();
        const auto first = std::clamp<std::ptrdiff_t>(next - 2, 0, static_cast<std::ptrdiff_t>(m_times.size()) - 4);
        ChVector3d sum = VNULL;
        for (auto i = first; i < first + 4; ++i) {
            double weight = 1;
            for (auto j = first; j < first + 4; ++j)
                if (j != i)
                    weight *= (time - m_times[j]) / (m_times[i] - m_times[j]);
            sum += weight * points[i];
        }
        return sum;
    }

    std::vector<double> m_times;
    std::vector<ChVector3d> m_positions, m_suns;
};

// -----------------------------------------------------------------------------
// The camera's aim over the flight
// -----------------------------------------------------------------------------
static double Ease(double s) {
    s = std::clamp(s, 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
}

// Part of the way from one aim to another. The lens zooms by the same factor in equal times.
static Aim Blend(const Aim& from, const Aim& to, double share) {
    Aim aim;
    aim.lon = from.lon + share * (to.lon - from.lon);
    aim.lat = from.lat + share * (to.lat - from.lat);
    aim.up = (from.up + share * (to.up - from.up)).GetNormalized();
    aim.focal_length = from.focal_length * std::pow(to.focal_length / from.focal_length, share);
    return aim;
}

static Aim AimAt(double time) {
    const Photograph* last = nullptr;
    for (const Photograph& next : photographs) {
        if (time < next.time)
            return last ? Blend(last->aim, next.aim, Ease((time - last->time) / (next.time - last->time))) : next.aim;
        last = &next;
    }
    return Blend(last->aim, last_aim, Ease((time - last->time) / 1200.0));
}

// -----------------------------------------------------------------------------
// The panel
// -----------------------------------------------------------------------------
struct FlightStats {
    double time = 0, altitude = 0, lon = 0, lat = 0, focal_length = 0;
    const char* photograph = nullptr;
};

class FlightStatsVSG : public vsg3d::ChGuiComponentVSG {
  public:
    FlightStatsVSG(const FlightStats& stats) : m_stats(stats) {}

    virtual void render(vsg::CommandBuffer& cb) override {
        const int seconds = static_cast<int>(m_stats.time);
        ImGui::SetNextWindowSize(ImVec2(0.0f, 0.0f));
        ImGui::Begin("Artemis II, 6 April 2026");
        ImGui::Text("%02d:%02d:%02d UTC", seconds / 3600, seconds / 60 % 60, seconds % 60);
        ImGui::Text("%.0f km over %.1f E, %.1f N", m_stats.altitude / 1000, m_stats.lon, m_stats.lat);
        ImGui::Text("Lens %.0f mm", m_stats.focal_length);
        ImGui::Text("Photograph %s", m_stats.photograph ? m_stats.photograph : "-");
        ImGui::End();
    }

  private:
    const FlightStats& m_stats;
};

// A camera in the axes a visual system has under it: east, north and up at the ground below.
struct CameraPose {
    ChVector3d position, target, up;
};

static CameraPose PoseAt(const ChSiteFrame& site, const ChPlanetBody& body, const ChVector3d& position, const Aim& aim) {
    const double distance = position.Length();
    const double lat = std::asin(position.z() / distance), lon = std::atan2(position.y(), position.x());
    const ChVector3d east(-std::sin(lon), std::cos(lon), 0), up = position / distance, north = Vcross(up, east);
    auto turn = [&](const ChVector3d& v) { return ChVector3d(Vdot(v, east), Vdot(v, north), Vdot(v, up)); };

    CameraPose pose;
    pose.position = site.ToLocal(lon * CH_RAD_TO_DEG, lat * CH_RAD_TO_DEG, distance - body.GetRadius());
    pose.target = pose.position + turn(body.ToCartesian(aim.lon, aim.lat, 0.0) - position);
    pose.up = turn(aim.up);
    return pose;
}

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    const Photograph* only = nullptr;
    double speed = 60.0;
    for (int i = 1; i + 1 < argc; i += 2) {
        if (!std::strcmp(argv[i], "--photo"))
            only = &photographs[std::clamp(std::atoi(argv[i + 1]), 1, static_cast<int>(photographs.size())) - 1];
        else if (!std::strcmp(argv[i], "--speed"))
            speed = std::max(std::atof(argv[i + 1]), 0.0);
    }

    const Path path(GetChronoDataFile("planet/moon/artemis2_flyby.csv"));
    if (!path.Covers(start_time, end_time)) {
        std::cerr << "No path past the Moon in planet/moon/artemis2_flyby.csv" << std::endl;
        return 1;
    }

    const ChMoon moon;
    const char* global = moon.GetDems().IsAvailable(ChMoon::DEM_GLOBAL) ? ChMoon::DEM_GLOBAL : ChMoon::DEM_GLOBAL_MEDIUM_RES;
    std::cout << "DEM: " << moon.GetDems().GetEntry(global).description << std::endl;
    std::shared_ptr<ChPlanetSurface> surface;
    try {
        surface = moon.CreateSurface(std::vector<std::string>{global, ChMoon::DEM_SOUTH_POLE}, zoom);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_deg));

    // The visual system's frame lies on the equator under the middle of the flight.
    const ChPlanetBody body = surface->GetBody();
    const ChSiteFrame site(body, -160.0, 0.0, 0.0);

    // The shadows are those of the Sun at the second photograph. It moves by half a degree over the flight.
    auto world = chrono_types::make_shared<ChPlanetQuadtree>(surface, view_range_tiles);
    auto vis_planet = chrono_types::make_shared<ChPlanetVisualizationVSG>(world, site);
    vis_planet->SetGroundImage(moon.GetGroundImage());
    vis_planet->SetSunDirection(path.GetSun(photographs[1].time));
    vis_planet->SetShowGui(false);

    // An empty system: there is no physics.
    ChSystemNSC sys;

    FlightStats stats;
    double time = only ? only->time : start_time;
    const CameraPose first = PoseAt(site, body, path.GetPosition(time), AimAt(time));
    auto vis = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
    vis->AttachSystem(&sys);
    vis->AttachPlugin(vis_planet);
    vis->AddGuiComponent(chrono_types::make_shared<FlightStatsVSG>(stats));
    vis->SetWindowTitle("Artemis II past the Moon's far south");
    vis->SetWindowSize(1200, 800);  // the photographs' shape
    vis->SetWindowPosition(100, 100);
    vis->SetBackgroundColor(ChColor(0.0f, 0.0f, 0.0f));
    vis->AddCamera(first.position, first.target);
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->SetLightIntensity(exposure);
    vis->SetAmbientLightFraction(0.0f);  // shadows are black, as in the photographs
    vis->SetMultisampling(4);  // a smooth edge of the Moon against the sky
    vis->SetBaseGuiVisibility(false);
    vis->HideLogo();
    vis->Initialize();

    ChRealtimeStepTimer realtime;
    std::size_t next_photograph = 0;
    double stopped = 0;  // time spent at the photograph
    while (vis->Run()) {
        const ChVector3d position = path.GetPosition(time);
        const Aim aim = AimAt(time);
        const CameraPose pose = PoseAt(site, body, position, aim);
        vis->SetCameraPosition(pose.position);
        vis->SetCameraTarget(pose.target);
        vis->SetCameraUp(pose.up);
        vis->SetCameraAngleDeg(2 * std::atan(0.5 * sensor_height / aim.focal_length) * CH_RAD_TO_DEG);

        const bool at_photograph = !only && next_photograph < photographs.size() && time == photographs[next_photograph].time;
        stats.time = time;
        stats.altitude = position.Length() - body.GetRadius();
        stats.lon = std::atan2(position.y(), position.x()) * CH_RAD_TO_DEG;
        stats.lat = std::asin(position.z() / position.Length()) * CH_RAD_TO_DEG;
        stats.focal_length = aim.focal_length;
        stats.photograph = only ? only->id : at_photograph ? photographs[next_photograph].id : nullptr;

        vis->BeginScene();
        vis->Render();
        vis->EndScene();
        realtime.Spin(frame_time);

        if (only)
            continue;
        if (at_photograph && stopped < stop_time) {
            stopped += frame_time;
            continue;
        }
        if (at_photograph) {
            ++next_photograph;
            stopped = 0;
        }
        const double latest = next_photograph < photographs.size() ? photographs[next_photograph].time : end_time;
        time = std::min(time + speed * frame_time, latest);
    }

    return 0;
}
