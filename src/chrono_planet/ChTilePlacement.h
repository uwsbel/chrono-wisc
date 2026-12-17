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
// Placement of terrain tiles in the frame of a system at a site.
//
// =============================================================================

#ifndef CH_TILE_PLACEMENT_H
#define CH_TILE_PLACEMENT_H

#include <memory>

#include "chrono/core/ChFrame.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/lod/ChTileMesh.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Places quadtree tiles in the frame of a system at a site, as triangle meshes any renderer can draw.
class CH_PLANET_API ChTilePlacement {
  public:
    /// How the planet is laid out in the system's frame.
    enum class Shape {
        /// In the site frame's equirectangular coordinates, exactly where physics on the same site has the
        /// ground. The frame is flat, so this only holds up for the few kilometers around the site it is meant for.
        SITE,
        /// At their true positions on the planet, in east-north-up axes at the site origin. Near the origin this
        /// matches SITE to within d^2 / 2R at a distance d (a millimeter at 60 m on the Moon, 0.3 m at 1 km), and
        /// farther out it keeps the planet round, for views from altitude or orbit.
        SPHERE
    };

    explicit ChTilePlacement(const ChSiteFrame& site, Shape shape = Shape::SITE);

    Shape GetShape() const { return m_shape; }

    /// Planet-centered position of a point in the system's frame.
    ChVector3d ToPlanet(const ChVector3d& p) const;

    /// For tiles placed as SPHERE: the frame to draw them in so that the round planet touches the site's flat frame, where
    /// physics has the ground, under the point `p` of it instead of at the origin. With the camera at `p`, the ground
    /// about it is where SITE places it, to within d^2 / 2R at a distance d from the camera, however far that is from
    /// the site.
    ChFrame<> RollTo(const ChVector3d& p) const;

    /// A tile in the system's frame: its vertices, in the tile's order, with normals and UVs, and its triangles (grid
    /// and skirts) counter-clockwise seen from outside. `morph` blends the vertices from the parent tile's shape (0)
    /// to the tile's own (1). The mesh is empty for a tile that SITE cannot show, on the far side of the body across
    /// the meridian opposite the site.
    std::shared_ptr<ChTriangleMeshConnected> BuildMesh(const ChTileMesh& tile, double morph = 1.0) const;

    /// Components in the system's frame of a direction given planet-centered, for tiles placed as SPHERE.
    ChVector3d ToOriginAxes(const ChVector3d& v) const { return ChVector3d(Vdot(v, m_east), Vdot(v, m_north), Vdot(v, m_up)); }

  private:
    /// Whether a tile's vertices lie at both ends of the site's flat map.
    bool SpansSiteMap(const ChTileMesh& tile, const std::vector<ChVector3d>& vertices) const;

    ChSiteFrame m_site;
    Shape m_shape;
    ChVector3d m_origin;               ///< site origin, planet-centered (m)
    ChVector3d m_east, m_north, m_up;  ///< east-north-up axes at the site origin
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
