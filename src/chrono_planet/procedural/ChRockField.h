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
// Rocks placed on the ground, and the interface of whatever places them.
//
// =============================================================================

#ifndef CH_ROCK_FIELD_H
#define CH_ROCK_FIELD_H

#include <cstdint>
#include <vector>

#include "chrono/core/ChQuaternion.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One rock on the ground.
struct CH_PLANET_API ChRockInstance {
    std::uint64_t id = 0;                   ///< stable and unique per rock
    double lon = 0, lat = 0;                ///< center (degrees)
    float radius = 0;                       ///< half the longest axis (m)
    float yaw = 0;                          ///< spin about the local up (rad)
    float tilt = 0, tilt_azimuth = 0;       ///< lean off vertical, and the direction it leans in (rad)
    float bury_fraction = 0;                ///< share of the height below ground
    std::uint16_t shape_index = 0;          ///< its shape, for ChRockShapeLibrary::GetShape
    std::uint8_t size_class = 0;            ///< 0 for the finest class

    /// The rock's yaw and lean, as a rotation in its local east-north-up frame.
    ChQuaterniond GetOrientation() const;
};

/// Something that places rocks on a planet, as a pure function of longitude and latitude: the same rocks on every
/// query and every run. ChRockLayer is the module's; derive from this class for a field of your own (debris, a
/// surveyed rock map), and code that turns rocks into bodies or drawings finds it on a surface with
/// `surface->FindFilter<ChRockField>()` if it is also a filter.
class CH_PLANET_API ChRockField {
  public:
    virtual ~ChRockField() {}

    /// Rocks with radius >= min_radius (m) whose centers lie in a longitude/latitude rectangle (degrees),
    /// half-open on the max edges so adjacent queries neither repeat nor drop a rock.
    virtual std::vector<ChRockInstance> Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const = 0;

    /// Largest radius (m) any rock can have.
    virtual double GetMaxRadius() const = 0;

    /// Height of a rock's origin above the ground once buried, for a shape whose lowest point is `bottom_extent`
    /// below its origin and whose height is `total_height` (both m, after orientation). Default: buried by the
    /// rock's own share of its height, and never past its middle.
    virtual double GetCenterRise(const ChRockInstance& rock, double bottom_extent, double total_height) const;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
