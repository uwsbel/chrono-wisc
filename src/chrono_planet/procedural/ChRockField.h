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
// Base class for what places rocks on a planet.
//
// =============================================================================

#ifndef CH_ROCK_FIELD_H
#define CH_ROCK_FIELD_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "chrono/core/ChRotation.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One rock on the ground.
struct CH_PLANET_API ChRockInstance {
    std::uint64_t id = 0;              ///< stable and unique per rock
    double lon = 0, lat = 0;           ///< center (degrees)
    float radius = 0;                  ///< half the longest axis (m)
    float yaw = 0;                     ///< spin about the local up (rad)
    float tilt = 0, tilt_azimuth = 0;  ///< lean off vertical, and the direction it leans in (rad)
    float bury_fraction = 0;           ///< share of the height below ground
    std::uint16_t shape_index = 0;     ///< its shape, for ChRockShape::Get

    /// Its yaw and lean, as a rotation in the local east-north-up frame.
    ChQuaterniond GetOrientation() const {
        const ChVector3d lean_axis(-std::sin(double(tilt_azimuth)), std::cos(double(tilt_azimuth)), 0.0);
        return (QuatFromAngleAxis(double(tilt), lean_axis) * QuatFromAngleZ(double(yaw))).GetNormalized();
    }

    /// Height (m) of its origin above the ground, for a shape whose lowest point is `bottom_extent` below its origin and
    /// whose height is `total_height` once oriented. At least 3 cm, or a quarter of a rock lower than 12 cm, are buried, so
    /// that no daylight shows under it where the ground is drawn coarser than it is, and never more than half.
    double GetCenterRise(double bottom_extent, double total_height) const {
        return bottom_extent - std::min(0.5 * total_height, std::max(std::min(0.03, 0.25 * total_height), bury_fraction * total_height));
    }
};

/// Something that places rocks, the same ones on every query. ChRockLayer is the module's; derive from this class for
/// others (debris, a surveyed map) and give them to ChRockBodies. One that is also a filter of a surface is found there
/// with `surface->FindFilter<ChRockField>()`.
class CH_PLANET_API ChRockField {
  public:
    virtual ~ChRockField() {}

    /// Rocks with radius >= min_radius (m) whose centers lie in a longitude/latitude rectangle (degrees), without its
    /// east and north edges, so that adjacent queries neither repeat nor drop a rock.
    virtual std::vector<ChRockInstance> Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const = 0;

    /// Largest radius (m) any rock can have.
    virtual double GetMaxRadius() const = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
