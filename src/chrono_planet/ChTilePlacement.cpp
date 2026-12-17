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

#include "chrono_planet/ChTilePlacement.h"
#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

namespace {

// East, north and up at a point of the sphere that a site frame touches at its origin.
ChFrame<> AxesAt(const ChSiteFrame& site, double lon, double lat) {
    const util::EnuFrame enu = util::enuAt(lon, lat);
    return ChFrame<>(util::pointOnSphere(lon, lat, site.GetRadius() + site.GetOriginElevation()), ChMatrix33<>(enu.east, enu.north, enu.up));
}

}  // namespace

ChTilePlacement::ChTilePlacement(const ChSiteFrame& site, Shape shape)
    : m_site(site), m_shape(shape), m_origin(AxesAt(site, site.GetOriginLongitude(), site.GetOriginLatitude())) {}

ChFrame<> ChTilePlacement::GetFrame(const ChVector3d& viewpoint) const {
    if (m_shape == Shape::SPHERE)
        return ChFrame<>();
    double lon, lat;
    m_site.ToLonLat(viewpoint.x(), viewpoint.y(), lon, lat);
    // The axes under the viewpoint become the system's
    return ChFrame<>(ChVector3d(viewpoint.x(), viewpoint.y(), 0)) * AxesAt(m_site, lon, lat).GetInverse() * m_origin;
}

ChTilePlacement::Vertex ChTilePlacement::Place(const ChTileMesh& tile, const ChTileVertex& vertex, double morph) const {
    auto blend = [morph](float parent, float own) { return parent + (own - parent) * morph; };
    ChVector3d position = tile.center;
    for (int k = 0; k < 3; ++k)
        position[k] += blend(vertex.parent_position[k], vertex.position[k]);
    const ChVector2d at = tile.GetLonLat(vertex);
    const util::EnuFrame enu = util::enuAt(at.x(), at.y());
    const ChVector3d normal = enu.east * blend(vertex.parent_slope[0], vertex.slope[0]) + enu.north * blend(vertex.parent_slope[1], vertex.slope[1]) + enu.up;
    return {m_origin.TransformPointParentToLocal(position), FromPlanetDirection(normal).GetNormalized()};
}

}  // namespace planet
}  // namespace chrono
