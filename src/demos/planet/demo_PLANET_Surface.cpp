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
// Headless survey of a planetary surface, with no visualization. Around a lunar
// landing site this demo
//   - shows what each layer of the surface adds at each level of detail,
//   - samples an elevation grid in the site frame, reports relief and slope
//     statistics and writes it out as a Wavefront OBJ mesh,
//   - counts the procedural boulders in the same area and writes them as CSV,
//   - and checks that the finest mesh of a quadtree is the surface physics
//     samples, which PlanetTerrain and the renderer rely on.
//
// --site mons_mouton takes the demo to a mountain near the Moon's south pole, in
// place of the Apollo 17 landing site. The elevation models are downloaded the
// first time.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "chrono/core/ChDataPath.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/input_output/ChWriterCSV.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/lod/ChPlanetQuadtree.h"
#include "chrono_planet/planets/moon/ChMoon.h"
#include "chrono_planet/procedural/ChRockField.h"

#include "PlanetDemoSetup.h"

using namespace chrono;
using namespace chrono::planet;

// Survey grid in the site frame: n x n samples at this spacing (m), centered on the site.
const int grid_n = 201;
const double grid_step = 0.5;

// What each layer adds to the ground at the site, by level of detail. Each keeps only the features that a mesh of that
// spacing can show, so finer levels add finer craters, beds of rocks and roughness.
void PrintLayers(const ChPlanetSurface& surface, const DemoSite& place) {
    std::cout << "\nzoom  spacing (m)  elevation data (m)  + craters (m)  + rock beds (m)  + roughness (m)\n";
    for (int zoom = 8; zoom <= 17; ++zoom) {
        const double spacing = ChPlanetSurface::GetSampleSpacingAtZoom(zoom);
        double height = surface.GetDataElevation(place.lon, place.lat, spacing);
        std::cout << std::setw(4) << zoom << std::setw(13) << spacing * surface.GetBody().GetMetersPerDegree() << std::setw(20) << height;
        for (const auto& filter : surface.GetFilters()) {
            const double filtered = filter->Apply(place.lon, place.lat, spacing, height);
            std::cout << std::setw(15) << filtered - height;
            height = filtered;
        }
        std::cout << "\n";
    }
}

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2026 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl;

    const std::string out_dir = GetChronoOutputPath() + "PLANET_Surface";
    if (!CreateOutputDirectory(out_dir)) {
        std::cerr << "Error creating directory " << out_dir << std::endl;
        return 1;
    }

    const DemoSite place = argc == 3 && !std::strcmp(argv[1], "--site") ? GetDemoSite(argv[2]) : GetDemoSite();
    auto surface = ChMoon::CreateSurface(place.dems);
    const ChSiteFrame site = surface->MakeSiteFrame(place.lon, place.lat);
    std::cout << std::fixed << std::setprecision(3) << "Site " << place.lon << " E, " << place.lat << " N, at " << site.GetOriginElevation() << " m\n";
    PrintLayers(*surface, place);

    // Elevation grid, even in longitude and latitude
    const double half = 0.5 * (grid_n - 1) * grid_step;
    double lon0, lat0, lon1, lat1;
    site.ToLonLat(-half, -half, lon0, lat0);
    site.ToLonLat(half, half, lon1, lat1);
    const ChGeoGrid grid{lon0, lat0, (lon1 - lon0) / (grid_n - 1), (lat1 - lat0) / (grid_n - 1), grid_n, grid_n, surface->GetSampleSpacing()};
    std::vector<double> heights(grid.GetNumSamples());
    surface->GetElevationGrid(grid, heights);

    ChTriangleMeshConnected mesh;
    for (int j = 0; j < grid_n; ++j)
        for (int i = 0; i < grid_n; ++i)
            mesh.GetCoordsVertices().push_back(site.ToLocal(grid.GetLon(i), grid.GetLat(j), heights[j * grid_n + i]));
    double slope_sum = 0, slope_max = 0;
    for (int j = 0; j < grid_n - 1; ++j)
        for (int i = 0; i < grid_n - 1; ++i) {
            const int a = j * grid_n + i, b = a + 1, c = a + grid_n, d = c + 1;
            for (const ChVector3i& face : {ChVector3i(a, b, d), ChVector3i(a, d, c)}) {
                mesh.GetIndicesVertices().push_back(face);
                const auto& nodes = mesh.GetCoordsVertices();
                const ChVector3d normal = Vcross(nodes[face[1]] - nodes[face[0]], nodes[face[2]] - nodes[face[0]]);
                const double slope = std::hypot(normal.x(), normal.y()) / normal.z();
                slope_sum += slope * slope;
                slope_max = std::max(slope_max, slope);
            }
        }
    const auto [lowest, highest] = std::minmax_element(heights.begin(), heights.end());
    std::cout << "\nGround " << 2 * half << " m square: " << *lowest - site.GetOriginElevation() << " to " << *highest - site.GetOriginElevation()
              << " m about the site, slope RMS " << std::atan(std::sqrt(slope_sum / mesh.GetNumTriangles())) * CH_RAD_TO_DEG << " deg, at most "
              << std::atan(slope_max) * CH_RAD_TO_DEG << " deg\n";
    ChTriangleMeshConnected::WriteWavefront(out_dir + "/patch.obj", {mesh});

    // Boulders in the same area
    const auto rocks = surface->FindFilter<ChRockField>()->Query(lon0, lat0, lon1, lat1, 0.0);
    double covered = 0;
    ChWriterCSV csv(",");
    csv << "id,x,y,z_ground,radius" << std::endl;
    for (const auto& rock : rocks) {
        covered += CH_PI * rock.radius * rock.radius;
        const ChVector3d position = site.ToLocal(rock.lon, rock.lat, surface->GetElevation(rock.lon, rock.lat));
        csv << rock.id << position.x() << position.y() << position.z() << rock.radius << std::endl;
    }
    csv.WriteToFile(out_dir + "/rocks.csv");
    std::cout << "Boulders there: " << rocks.size() << ", over " << 100 * covered / (4 * half * half) << " % of the ground\n";

    // The quadtree's mesh under a camera at the site, against the surface
    ChPlanetQuadtree quadtree(surface);
    const ChPlanetBody& body = surface->GetBody();
    quadtree.Update(body.ToCartesian(place.lon, place.lat, site.GetOriginElevation() + 2.0));
    double worst = 0;
    int compared = 0;
    for (const ChTileMesh* tile : quadtree.GetMeshes()) {
        if (tile->level != surface->GetZoom())
            continue;
        const int side = ChPlanetSurface::GetTileDivisions(tile->level) + 1;
        for (int k = 0; k < side * side; ++k) {  // without the skirts, which follow
            const ChVector2d lon_lat = tile->GetLonLat(tile->vertices[k]);
            const double height = tile->GetPosition(tile->vertices[k]).Length() - body.GetRadius();
            worst = std::max(worst, std::abs(height - surface->GetElevation(lon_lat.x(), lon_lat.y())));
            ++compared;
        }
    }
    std::cout << "Quadtree: " << quadtree.GetMeshes().size() << " tiles; " << compared << " vertices at the zoom of physics, off its surface by at most " << worst
              << " m\n\nWrote patch.obj and rocks.csv to " << out_dir << std::endl;
    return 0;
}
