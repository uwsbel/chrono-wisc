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

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeConvexHull.h"
#include "chrono/core/ChDataPath.h"

#include "chrono_planet/ChRockBodies.h"

namespace chrono {
namespace planet {

ChRockBodies::ChRockBodies(ChSystem* sys,
                           std::shared_ptr<const ChPlanetSurface> surface,
                           const ChSiteFrame& site,
                           std::shared_ptr<ChContactMaterial> material,
                           double min_radius,
                           std::shared_ptr<const ChRockField> rocks)
    : m_sys(sys),
      m_surface(std::move(surface)),
      m_site(site),
      m_rocks(rocks ? std::move(rocks) : m_surface->FindFilter<ChRockField>()),
      m_material(std::move(material)),
      m_visual_material(chrono_types::make_shared<ChVisualMaterial>()),
      m_min_radius(min_radius) {
    m_visual_material->SetDiffuseColor(ChColor(0.70f, 0.68f, 0.64f));
    m_visual_material->SetRoughness(1.0f);
    m_visual_material->SetNormalMapTexture(GetChronoDataFile("planet/rocks/rock_normal.png"));
    m_visual_material->SetAmbientOcclusionTexture(GetChronoDataFile("planet/rocks/rock_occlusion.png"));
}

int ChRockBodies::Update(const ChVector3d& center, double radius, ChVisualSystem* vis) {
    if (!m_rocks)
        return 0;
    double lon, lat;
    m_site.ToLonLat(center.x(), center.y(), lon, lat);
    auto reach = [&](double rock_radius) { return radius * std::clamp(rock_radius / m_min_radius, 1.0, 10.0); };

    // One size class after the other, each twice as large as the last and out to twice as far
    const size_t before = m_ids.size();
    for (double smallest = m_min_radius; smallest <= m_rocks->GetMaxRadius(); smallest *= 2) {
        const double dlat = reach(2 * smallest) / m_surface->GetBody().GetMetersPerDegree();
        const double dlon = dlat / std::max(std::cos(lat * CH_DEG_TO_RAD), 0.05);
        for (const ChRockInstance& rock : m_rocks->Query(lon - dlon, lat - dlat, lon + dlon, lat + dlat, smallest)) {
            const ChVector3d p = m_site.ToLocal(rock.lon, rock.lat, 0);
            if (std::hypot(p.x() - center.x(), p.y() - center.y()) > reach(rock.radius) || !m_ids.insert(rock.id).second)
                continue;
            const ChRockShape& shape = ChRockShape::Get(rock.shape_index);
            const double elevation = GetOriginElevation(*m_surface, rock, shape);
            auto body = CreateBody(rock, shape, ChFrame<>(m_site.ToLocal(rock.lon, rock.lat, elevation), rock.GetOrientation()));
            m_sys->AddBody(body);
            if (vis)
                vis->BindItem(body);
        }
    }
    return static_cast<int>(m_ids.size() - before);
}

double ChRockBodies::GetOriginElevation(const ChPlanetSurface& surface, const ChRockInstance& rock, const ChRockShape& shape) {
    // Under its middle and half way out to four sides
    const double dlat = 0.5 * rock.radius / surface.GetBody().GetMetersPerDegree(), dlon = dlat / std::max(std::cos(rock.lat * CH_DEG_TO_RAD), 0.05);
    double ground = surface.GetElevation(rock.lon, rock.lat);
    for (int side = 0; side < 4; ++side)
        ground = std::min(ground, surface.GetElevation(rock.lon + (side == 0) * dlon - (side == 1) * dlon, rock.lat + (side == 2) * dlat - (side == 3) * dlat));
    double below, height;
    shape.GetVerticalExtents(rock.GetOrientation(), below, height);
    return ground + rock.GetCenterRise(below * rock.radius, height * rock.radius);
}

std::shared_ptr<ChBody> ChRockBodies::CreateBody(const ChRockInstance& rock, const ChRockShape& shape, const ChFrame<>& frame) const {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetName("rock_" + std::to_string(rock.id));
    body->SetPos(frame.GetPos());
    body->SetRot(frame.GetRot());
    body->SetFixed(true);

    auto visual = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    visual->SetMesh(shape.GetMesh(), false);
    visual->SetScale(ChVector3d(rock.radius));
    visual->SetMutable(false);
    visual->AddMaterial(m_visual_material);
    body->AddVisualShape(visual);

    std::vector<ChVector3d> hull = shape.GetHullPoints();
    for (ChVector3d& point : hull)
        point *= rock.radius;
    body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeConvexHull>(m_material, hull));
    body->EnableCollision(true);
    body->GetCollisionModel()->SetFamily(kRockFamily);
    body->GetCollisionModel()->DisallowCollisionsWith(kRockFamily);  // fixed rocks never touch each other
    body->GetCollisionModel()->DisallowCollisionsWith(kTerrainFamily);
    return body;
}

}  // namespace planet
}  // namespace chrono
