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
// Where a round planet's tiles are drawn in the frame of a system at a site.
//
// =============================================================================

#ifndef CH_TILE_PLACEMENT_H
#define CH_TILE_PLACEMENT_H

#include "chrono/core/ChFrame.h"

#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Places quadtree tiles in the frame of a system at a site. Tiles are given in east-north-up axes at the site origin, at
/// their true positions on the round planet, and drawn in the frame that GetFrame gives for the viewpoint.
class CH_PLANET_API ChTilePlacement {
  public:
    /// How the system has the planet laid out.
    enum class Shape {
        /// In the flat site frame, for physics on the ground. The round planet rolls along under the viewpoint and touches
        /// the flat frame there, so the ground about it is where physics has it, to within d^2 / 2R at a distance d.
        SITE,
        /// Round and at rest, for a system that takes off from the site or lands there.
        SPHERE
    };

    struct Vertex {
        ChVector3d position, normal;
    };

    ChTilePlacement(const ChSiteFrame& site, Shape shape);

    /// The frame to draw the tiles in for a viewpoint in the system's frame.
    ChFrame<> GetFrame(const ChVector3d& viewpoint) const;

    /// Planet-centered position of a point given in the tiles' axes.
    ChVector3d ToPlanet(const ChVector3d& p) const { return m_origin.TransformPointLocalToParent(p); }

    /// The longitude and latitude (degrees) of the ground under a point of the system's frame.
    void ToLonLat(const ChVector3d& p, double& lon_deg, double& lat_deg) const;

    /// Where the system has a point of the planet (degrees, m): in the flat site frame, or on the round planet at rest.
    ChVector3d FromLonLat(double lon_deg, double lat_deg, double elevation) const;

    /// A planet-centered direction in the tiles' axes.
    ChVector3d FromPlanetDirection(const ChVector3d& v) const { return m_origin.TransformDirectionParentToLocal(v); }

    /// A vertex of a tile in the tiles' axes, blended from its parent's shape (`morph` 0) to its own (1).
    Vertex Place(const ChTileMesh& tile, const ChTileVertex& vertex, double morph = 1) const;

  private:
    ChSiteFrame m_site;
    Shape m_shape;
    ChFrame<> m_origin;  ///< the tiles' axes, planet-centered
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
