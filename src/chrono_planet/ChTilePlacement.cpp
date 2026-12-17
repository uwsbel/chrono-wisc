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

#include <algorithm>
#include <cmath>

#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {

namespace {

// A tile vertex blended from its parent's shape (morph 0) to its own (1).
struct MorphedVertex {
    ChVector3d position;  // relative to the tile's center
    double slope_east, slope_north;

    MorphedVertex(const ChTileVertex& v, double morph)
        : position(Blend(v.parent_position[0], v.position[0], morph), Blend(v.parent_position[1], v.position[1], morph), Blend(v.parent_position[2], v.position[2], morph)),
          slope_east(Blend(v.parent_slope[0], v.slope[0], morph)),
          slope_north(Blend(v.parent_slope[1], v.slope[1], morph)) {}

    // The difference is taken in single precision, like its terms.
    static double Blend(float parent, float own, double morph) { return parent + (own - parent) * morph; }
};

}  // namespace

ChTilePlacement::ChTilePlacement(const ChSiteFrame& site, Shape shape) : m_site(site), m_shape(shape) {
    const util::EnuFrame enu = util::enuAt(site.GetOriginLongitude(), site.GetOriginLatitude());
    m_origin = util::pointOnSphere(site.GetOriginLongitude(), site.GetOriginLatitude(), site.GetRadius() + site.GetOriginElevation());
    m_east = enu.east;
    m_north = enu.north;
    m_up = enu.up;
}

ChVector3d ChTilePlacement::ToPlanet(const ChVector3d& p) const {
    if (m_shape == Shape::SPHERE)
        return m_origin + p.x() * m_east + p.y() * m_north + p.z() * m_up;
    double lon, lat;
    m_site.ToLonLat(p.x(), p.y(), lon, lat);
    return util::pointOnSphere(lon, lat, m_site.GetRadius() + m_site.GetOriginElevation() + p.z());
}

ChFrame<> ChTilePlacement::RollTo(const ChVector3d& p) const {
    double lon, lat;
    m_site.ToLonLat(p.x(), p.y(), lon, lat);
    const util::EnuFrame enu = util::enuAt(lon, lat);
    const ChVector3d touching = util::pointOnSphere(lon, lat, m_site.GetRadius() + m_site.GetOriginElevation());
    // The axes there become the system's; the tiles are in those at the site origin
    const ChMatrix33<> origin_axes(m_east, m_north, m_up), axes(enu.east, enu.north, enu.up);
    return ChFrame<>(ChVector3d(p.x(), p.y(), 0) + axes.transpose() * (m_origin - touching), ChMatrix33<>(axes.transpose() * origin_axes));
}

std::shared_ptr<ChTriangleMeshConnected> ChTilePlacement::BuildMesh(const ChTileMesh& tile, double morph) const {
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    auto& vertices = mesh->GetCoordsVertices();
    auto& normals = mesh->GetCoordsNormals();
    auto& uvs = mesh->GetCoordsUV();
    vertices.reserve(tile.vertices.size());
    normals.reserve(tile.vertices.size());
    uvs.reserve(tile.vertices.size());

    for (const ChTileVertex& vertex : tile.vertices) {
        const MorphedVertex v(vertex, morph);
        const ChVector3d p = tile.center + v.position;
        const util::LonLat ll = util::lonLatOf(p.x(), p.y(), p.z());
        // In the east-north-up axes at the vertex, which are the site frame's everywhere on its flat map
        const ChVector3d normal = ChVector3d(v.slope_east, v.slope_north, 1.0).GetNormalized();
        if (m_shape == Shape::SPHERE) {
            const util::EnuFrame enu = util::enuAt(ll.lon, ll.lat);
            vertices.push_back(ToOriginAxes(p - m_origin));
            normals.push_back(ToOriginAxes(enu.east * normal.x() + enu.north * normal.y() + enu.up * normal.z()));
        } else {
            vertices.push_back(m_site.ToLocal(ll.lon, ll.lat, p.Length() - m_site.GetRadius()));
            normals.push_back(normal);
        }
        uvs.push_back(ChVector2d(vertex.uv[0], vertex.uv[1]));
    }

    if (m_shape == Shape::SITE && SpansSiteMap(tile, vertices))
        return chrono_types::make_shared<ChTriangleMeshConnected>();

    const auto& indices = ChTileMesh::GetIndices(tile.level);
    auto& faces = mesh->GetIndicesVertices();
    faces.reserve(indices.size() / 3);
    for (size_t i = 0; i < indices.size(); i += 3)
        faces.push_back(ChVector3i(static_cast<int>(indices[i]), static_cast<int>(indices[i + 1]), static_cast<int>(indices[i + 2])));
    mesh->GetIndicesNormals() = faces;
    mesh->GetIndicesUV() = faces;
    return mesh;
}

// The triangles of such a tile would run across the whole map, through the site and at the far ground's height.
bool ChTilePlacement::SpansSiteMap(const ChTileMesh& tile, const std::vector<ChVector3d>& vertices) const {
    if (vertices.empty() || tile.width >= 180)
        return false;
    const auto x = std::minmax_element(vertices.begin(), vertices.end(), [](const ChVector3d& a, const ChVector3d& b) { return a.x() < b.x(); });
    const double nearest_lat = std::min(std::abs(tile.south), std::abs(tile.south + tile.height));
    const double map_half_width = CH_PI * m_site.GetRadius() * std::cos(util::deg2rad(nearest_lat));
    return x.second->x() - x.first->x() > 0.5 * map_half_width;
}

}  // namespace planet
}  // namespace chrono
