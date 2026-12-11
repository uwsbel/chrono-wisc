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
// Demo helper: the Moon surface every planet demo runs on, from GeoTIFF paths
// given on the command line or else the Moon DEM resources shipped with Chrono.
//
// =============================================================================

#ifndef DEMO_PLANET_DEMO_SETUP_H
#define DEMO_PLANET_DEMO_SETUP_H

#include <exception>
#include <iostream>
#include <memory>
#include <vector>

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChPlanetTerrainFile.h"
#ifdef CHRONO_PLANET_TERRAINGEN
#include "chrono_planet/terraingen/ChTerrainGenFile.h"
#endif
#include "chrono_planet/planets/moon/ChMoon.h"

/// A surface of a preset planet for a demo, shared by its physics and its renderer. With one path to a JSON terrain
/// file (see ChPlanetTerrainFile.h), the surface that file describes. With raster paths, those form the elevation
/// stack of the preset's surface. With none, the preset's own ground: its fallback and relief, no elevation data.
/// Prints the reason and returns null if a file cannot be used.
inline std::shared_ptr<chrono::planet::ChPlanetSurface> CreatePresetSurface(const chrono::planet::ChPlanetPreset& preset,
                                                                            const std::vector<chrono::planet::ChGeoTiffSource>& rasters,
                                                                            int zoom,
                                                                            double root_tile_deg = 15.0) {
    using namespace chrono::planet;
    std::shared_ptr<ChPlanetSurface> surface;
    try {
        const auto is_terrain_file = [](const std::string& path) { return path.size() > 5 && path.compare(path.size() - 5, 5, ".json") == 0; };
        if (rasters.size() == 1 && is_terrain_file(rasters[0].path)) {
#ifdef CHRONO_PLANET_TERRAINGEN
            RegisterTerrainGenTypes();  // so that a terrain file can name a TerrainGen terrain
#endif
            surface = ReadSurfaceJSON(rasters[0].path);
        }
        else
            surface = preset.CreateSurface(rasters, zoom);
        surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_deg));
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return nullptr;
    }
    return surface;
}

/// The Moon surface a demo runs on, shared by its physics and its renderer.
/// With one path to a JSON terrain file (see ChPlanetTerrainFile.h, and data/planet/moon/apollo17.json for an
/// example), the surface that file describes, on any planet. With GeoTIFF paths, those form the DEM stack of a Moon
/// surface. Without, the shipped Moon DEM resources do: the low
/// resolution global model and the Apollo 17 landing site (add ChMoon::DEM_GLOBAL for the 64 px/deg
/// global model once its file is installed). Prints the reason and returns null if a DEM cannot be used.
inline std::shared_ptr<chrono::planet::ChPlanetSurface> CreateDemoSurface(
    const std::vector<chrono::planet::ChGeoTiffSource>& geotiffs,
    int zoom,
    double root_tile_deg = 15.0) {
    using namespace chrono::planet;
    std::shared_ptr<ChPlanetSurface> surface;
    try {
        const ChMoon moon;
        const auto is_terrain_file = [](const std::string& path) { return path.size() > 5 && path.compare(path.size() - 5, 5, ".json") == 0; };
        if (geotiffs.size() == 1 && is_terrain_file(geotiffs[0].path)) {
#ifdef CHRONO_PLANET_TERRAINGEN
            RegisterTerrainGenTypes();  // so that a terrain file can name a TerrainGen terrain
#endif
            surface = ReadSurfaceJSON(geotiffs[0].path);
        }
        else if (geotiffs.empty())
            surface = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_APOLLO17_LANDING_SITE}, zoom);
        else
            surface = moon.CreateSurface(geotiffs, zoom);
        surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_deg));
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return nullptr;
    }
    return surface;
}

/// The Moon surface around the Apollo 17 site from the best Moon DEM resources installed, for demos that view
/// the site from altitude or at the scale of meters. With GeoTIFF paths, those form the DEM stack, as in
/// CreateDemoSurface. Without, the low resolution global model, then each of the 64 px/deg global model,
/// SLDEM2015 around the site and the LROC NAC DTM of the site that is installed (see
/// data/planet/moon/README.md), and the shipped LOLA site grid only if the NAC DTM is not: that grid is
/// striped by LOLA's ground tracks. Prints the stack, and returns null if a DEM cannot be used.
inline std::shared_ptr<chrono::planet::ChPlanetSurface> CreateSiteSurface(
    const std::vector<chrono::planet::ChGeoTiffSource>& geotiffs,
    int zoom,
    double root_tile_deg = 15.0) {
    using namespace chrono::planet;
    if (!geotiffs.empty())
        return CreateDemoSurface(geotiffs, zoom, root_tile_deg);
    const ChMoon moon;
    std::vector<std::string> stack = {ChMoon::DEM_GLOBAL_LOW_RES};
    for (const char* dem : {ChMoon::DEM_GLOBAL, ChMoon::DEM_APOLLO17_SLDEM2015, ChMoon::DEM_APOLLO17_NAC_DTM}) {
        if (moon.IsDemAvailable(dem))
            stack.push_back(dem);
        else
            std::cout << "Not installed (see data/planet/moon/README.md): " << moon.GetDem(dem).description << std::endl;
    }
    if (!moon.IsDemAvailable(ChMoon::DEM_APOLLO17_NAC_DTM))
        stack.push_back(ChMoon::DEM_APOLLO17_LANDING_SITE);
    for (const auto& dem : stack)
        std::cout << "DEM: " << moon.GetDem(dem).description << std::endl;
    std::shared_ptr<ChPlanetSurface> surface;
    try {
        surface = moon.CreateSurface(stack, zoom);
        surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_deg));
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return nullptr;
    }
    return surface;
}

#endif
