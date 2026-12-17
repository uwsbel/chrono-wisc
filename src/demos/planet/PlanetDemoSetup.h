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
// given on the command line or else from models of the Moon preset's catalog.
//
// =============================================================================

#ifndef DEMO_PLANET_DEMO_SETUP_H
#define DEMO_PLANET_DEMO_SETUP_H

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/terrain_file/ChPlanetTerrainFile.h"
#ifdef CHRONO_PLANET_TERRAINGEN
#include "chrono_planet/terraingen/ChTerrainGenFile.h"
#endif
#include "chrono_planet/planets/moon/ChMoon.h"

/// Whether a demo was given one path, to a JSON terrain file (see ChPlanetTerrainFile), and not rasters.
inline bool IsTerrainFile(const std::vector<chrono::planet::ChGeoTiffSource>& paths) {
    if (paths.size() != 1)
        return false;
    const std::string& path = paths[0].path;
    return path.size() > 5 && path.compare(path.size() - 5, 5, ".json") == 0;
}

/// Where on the Moon a demo takes place (degrees).
struct DemoSite {
    double lon, lat;
};

/// The place the terrain file a demo was given names as its "Site", or else the Apollo 17 landing site.
inline DemoSite GetDemoSite(const std::vector<chrono::planet::ChGeoTiffSource>& paths) {
    DemoSite site{30.75, 20.19};
    if (IsTerrainFile(paths))
        if (const auto named = chrono::planet::ChPlanetTerrainFile(paths[0].path).GetSite())
            site = {named->x(), named->y()};
    return site;
}

/// The elevation of the Sun (rad) a demo asks for, or the highest the Sun ever stands over its site if that is lower:
/// the Moon's axis leans 1.54 degrees, so near a pole the Sun only skims the horizon.
inline double SunElevationAt(const DemoSite& site, double elevation) {
    return std::min(elevation, (90 - std::abs(site.lat) + 1.54) * chrono::CH_DEG_TO_RAD);
}

/// A surface of a preset planet for a demo, shared by its physics and its renderer. With one path to a JSON terrain
/// file (see ChPlanetTerrainFile), the surface that file describes. With raster paths, those form the elevation
/// stack of the preset's surface. With none, the preset's own ground: its fallback and relief, no elevation data.
/// Prints the reason and returns null if a file cannot be used.
inline std::shared_ptr<chrono::planet::ChPlanetSurface> CreatePresetSurface(const chrono::planet::ChPlanetPreset& preset,
                                                                            const std::vector<chrono::planet::ChGeoTiffSource>& rasters,
                                                                            int zoom,
                                                                            double root_tile_deg = 15.0) {
    using namespace chrono::planet;
    std::shared_ptr<ChPlanetSurface> surface;
    try {
        if (IsTerrainFile(rasters)) {
#ifdef CHRONO_PLANET_TERRAINGEN
            RegisterTerrainGenTypes();  // so that a terrain file can name a TerrainGen terrain
#endif
            surface = ChPlanetTerrainFile(rasters[0].path).CreateSurface();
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
/// With one path to a JSON terrain file (see ChPlanetTerrainFile, and data/planet/moon/apollo17.json for an
/// example), the surface that file describes, on any planet. With GeoTIFF paths, those form the DEM stack of a Moon
/// surface. Without, the low resolution global model and SLDEM2015 around the Apollo 17 landing site do,
/// downloaded on first use. Prints the reason and returns null if a DEM cannot be used.
inline std::shared_ptr<chrono::planet::ChPlanetSurface> CreateDemoSurface(
    const std::vector<chrono::planet::ChGeoTiffSource>& geotiffs,
    int zoom,
    double root_tile_deg = 15.0) {
    using namespace chrono::planet;
    std::shared_ptr<ChPlanetSurface> surface;
    try {
        const ChMoon moon;
        if (IsTerrainFile(geotiffs)) {
#ifdef CHRONO_PLANET_TERRAINGEN
            RegisterTerrainGenTypes();  // so that a terrain file can name a TerrainGen terrain
#endif
            surface = ChPlanetTerrainFile(geotiffs[0].path).CreateSurface();
        }
        else if (geotiffs.empty())
            surface = moon.CreateSurface(std::vector<std::string>{ChMoon::DEM_GLOBAL_LOW_RES, ChMoon::DEM_APOLLO17_SLDEM2015}, zoom);
        else
            surface = moon.CreateSurface(geotiffs, zoom);
        surface->SetLevelOfDetail(ChLevelOfDetail(root_tile_deg));
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return nullptr;
    }
    return surface;
}

/// The image to draw over the surface CreateDemoSurface makes from the same arguments: what a terrain file names, or for
/// rasters and without arguments the Moon's own. Empty for a terrain file that names none.
inline chrono::planet::ChGroundImage GetDemoGroundImage(const std::vector<chrono::planet::ChGeoTiffSource>& geotiffs) {
    using namespace chrono::planet;
    return IsTerrainFile(geotiffs) ? ChPlanetTerrainFile(geotiffs[0].path).GetGroundImage() : ChMoon().GetGroundImage();
}

/// The Moon surface around the Apollo 17 site from the best Moon DEM resources installed, for demos that view
/// the site from altitude or at the scale of meters. With GeoTIFF paths, those form the DEM stack, as in
/// CreateDemoSurface. Without, what CreateDemoSurface takes, and of the 64 px/deg global model and the LROC NAC DTM
/// of the site, some 500 MB each, those that are in the data directory. Prints the stack, and returns null if a DEM
/// cannot be used.
inline std::shared_ptr<chrono::planet::ChPlanetSurface> CreateSiteSurface(
    const std::vector<chrono::planet::ChGeoTiffSource>& geotiffs,
    int zoom,
    double root_tile_deg = 15.0) {
    using namespace chrono::planet;
    if (!geotiffs.empty())
        return CreateDemoSurface(geotiffs, zoom, root_tile_deg);
    const ChMoon moon;
    std::vector<std::string> stack = {ChMoon::DEM_GLOBAL_LOW_RES};
    if (moon.GetDems().IsAvailable(ChMoon::DEM_GLOBAL))
        stack.push_back(ChMoon::DEM_GLOBAL);
    stack.push_back(ChMoon::DEM_APOLLO17_SLDEM2015);
    if (moon.GetDems().IsAvailable(ChMoon::DEM_APOLLO17_NAC_DTM))
        stack.push_back(ChMoon::DEM_APOLLO17_NAC_DTM);
    for (const auto& dem : stack)
        std::cout << "DEM: " << moon.GetDems().GetEntry(dem).description << std::endl;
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
