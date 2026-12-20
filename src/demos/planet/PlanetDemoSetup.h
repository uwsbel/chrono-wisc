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
// Demo helper: the places on the Moon the planet demos run at.
//
// =============================================================================

#ifndef DEMO_PLANET_DEMO_SETUP_H
#define DEMO_PLANET_DEMO_SETUP_H

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono_planet/planets/moon/ChMoon.h"

/// A place on the Moon (degrees), and the elevation models of the ground there, downloaded when first used.
struct DemoSite {
    double lon, lat;
    std::vector<chrono::planet::ChGeoTiffSource> dems;
};

/// The demos' sites: "apollo17", the landing site in the Taurus-Littrow valley, and "mons_mouton", a level spot on a
/// mountain near the south pole that NASA chose for the VIPER rover.
inline DemoSite GetDemoSite(const std::string& name = "apollo17") {
    using chrono::planet::ChMoon;
    if (name == "apollo17")
        return {30.75, 20.19, {ChMoon::GlobalDem(4), ChMoon::Apollo17Dem()}};
    if (name == "mons_mouton")
        return {35.765, -84.976, {ChMoon::GlobalDem(4), ChMoon::SouthPoleDem(), ChMoon::MonsMoutonDem()}};
    throw std::invalid_argument("No demo site named " + name + ": use apollo17 or mons_mouton");
}

/// The same with the models of some 500 MB that are in the data directory, which are not downloaded for a demo: for those
/// that view the site from high up or at the scale of meters.
inline DemoSite GetDetailedDemoSite(const std::string& name = "apollo17") {
    using chrono::planet::ChMoon;
    DemoSite site = GetDemoSite(name);
    if (ChMoon::GlobalDem(64).IsAvailable())
        site.dems.push_back(ChMoon::GlobalDem(64));
    if (name == "apollo17" && ChMoon::Apollo17NacDem().IsAvailable())
        site.dems.push_back(ChMoon::Apollo17NacDem());
    return site;
}

/// The elevation of the Sun (rad) a demo asks for, or the highest the Sun ever stands over its site if that is lower:
/// the Moon's axis leans 1.54 degrees, so near a pole the Sun only skims the horizon.
inline double SunElevationAt(const DemoSite& site, double elevation) {
    return std::min(elevation, (90 - std::abs(site.lat) + 1.54) * chrono::CH_DEG_TO_RAD);
}

/// The planet-centered direction to the Sun, for ChPlanetVisualizationVSG::SetSunDirection, where it stands over a site at an
/// azimuth from the east toward the north and at SunElevationAt (rad).
inline chrono::ChVector3d SunDirectionAt(const DemoSite& site, double azimuth, double elevation) {
    const chrono::planet::ChPlanetBody sky("Sky", 1.0);
    const chrono::ChVector3d up = sky.ToCartesian(site.lon, site.lat, 0);
    const chrono::ChVector3d east = Vcross(chrono::VECT_Z, up).GetNormalized(), north = Vcross(up, east);
    const double height = SunElevationAt(site, elevation);
    return std::cos(height) * (std::cos(azimuth) * east + std::sin(azimuth) * north) + std::sin(height) * up;
}

#endif
