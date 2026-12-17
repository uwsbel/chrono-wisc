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
// Description of a spherical planetary body: name, reference radius, surface
// gravity and the geographic coordinate system its DEMs are read in.
//
// =============================================================================

#ifndef CH_PLANET_BODY_H
#define CH_PLANET_BODY_H

#include <string>

#include "chrono/core/ChVector3.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// A planetary body modeled as a sphere of its mean radius. Every elevation in the module is a height above that sphere,
/// and every longitude and latitude is on it.
class CH_PLANET_API ChPlanetBody {
  public:
    /// A body of the given radius (m) and surface gravity (m/s^2). Throws std::invalid_argument if the radius is not
    /// positive.
    ChPlanetBody(const std::string& name, double radius, double surface_gravity = 0);

    const std::string& GetName() const { return m_name; }
    double GetRadius() const { return m_radius; }            ///< reference sphere radius (m)
    double GetSurfaceGravity() const { return m_gravity; }  ///< surface gravity (m/s^2), for a ChSystem. The module does not apply it

    /// Ground distance of one degree along a meridian (m).
    double GetMetersPerDegree() const;

    /// Planet-centered Cartesian position of a point at the given longitude, latitude (degrees)
    /// and height above the reference sphere (m). +z is the north pole, +x the prime meridian.
    ChVector3d ToCartesian(double lon_deg, double lat_deg, double height) const;

  private:
    std::string m_name;
    double m_radius;
    double m_gravity;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
