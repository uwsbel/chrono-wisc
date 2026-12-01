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
// Demo helper: boulders from the surface's procedural rock layer, placed
// as fixed rigid bodies in a site frame. Each rock is a pure function of its
// longitude and latitude, so the bodies created here are the same on every run
// and sit on the plinth the ChPlanetSurface already carries. Rocks are added as a tracked position moves; since the
// bodies are fixed, nothing is ever removed.
//
// =============================================================================

#ifndef DEMO_PLANET_BOULDER_FIELD_H
#define DEMO_PLANET_BOULDER_FIELD_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <unordered_set>
#include <vector>

#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/collision/ChCollisionShapeConvexHull.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterial.h"
#include "chrono/physics/ChSystem.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/procedural/ChRockField.h"
#include "chrono_planet/geometry/ChRockShape.h"

/// Procedural boulders as fixed collision bodies around a moving position.
class PlanetBoulderField {
  public:
    /// Construct over a surface in a site frame. Rocks smaller than min_radius (m) are skipped.
    PlanetBoulderField(chrono::ChSystem* sys,
                       std::shared_ptr<const chrono::planet::ChPlanetSurface> surface,
                       const chrono::planet::ChSiteFrame& site,
                       std::shared_ptr<chrono::ChContactMaterial> material,
                       double min_radius)
        : m_sys(sys),
          m_surface(std::move(surface)),
          m_site(site),
          m_rocks(m_surface->FindFilter<chrono::planet::ChRockField>()),
          m_shapes(chrono::planet::ChRockShapeLibrary::GetDefault()),
          m_material(std::move(material)),
          m_min_radius(min_radius) {
        m_color = chrono::ChColor(0.36f, 0.34f, 0.32f);
    }

    /// Set what places the rocks (default: the first ChRockField among the surface's filters), for a field that is
    /// not one of the surface's filters.
    void SetRockField(std::shared_ptr<chrono::planet::ChRockField> rocks) { m_rocks = std::move(rocks); }

    /// Set the shapes of rocks created after this call (default: ChRockShapeLibrary::GetDefault()).
    void SetShapes(std::shared_ptr<const chrono::planet::ChRockShapeLibrary> shapes) { m_shapes = std::move(shapes); }

    /// Set the color of rocks created after this call (default: a dark regolith grey).
    void SetColor(const chrono::ChColor& color) { m_color = color; }

    /// Set a visual material for rocks created after this call, in place of the color (for example a Hapke
    /// material for Chrono::Sensor cameras). Null goes back to the color.
    void SetVisualMaterial(std::shared_ptr<chrono::ChVisualMaterial> material) { m_visual_material = std::move(material); }

    /// Set the collision family of the rocks and the family they ignore (defaults: kRockFamily, kTerrainFamily).
    /// Applies to rocks created after this call. The caller assigns terrain_family to the ground body.
    void SetCollisionFamilies(int rock_family, int terrain_family) {
        m_family = rock_family;
        m_ignore_family = terrain_family;
    }

    static constexpr int kRockFamily = 2;     ///< default collision family of the rocks
    static constexpr int kTerrainFamily = 1;  ///< default family the rocks do not collide with

    /// Add every rock within radius meters of center (site x/y) that is not already in the system.
    /// New bodies are bound to vis if given, so they appear in an already-initialized visual system.
    /// Returns the number of rocks added.
    int Update(const chrono::ChVector3d& center, double radius, chrono::ChVisualSystem* vis = nullptr) {
        double lon, lat;
        m_site.ToLonLat(center.x(), center.y(), lon, lat);

        // Bounding lon/lat rectangle of the disc, padded by the largest rock so nothing on the rim is missed.
        if (!m_rocks)
            return 0;  // the surface has no rock field
        const double reach = radius + m_rocks->GetMaxRadius();
        const double dlat = reach / m_surface->GetBody().GetMetersPerDegree();
        const double dlon = dlat / std::max(std::cos(lat * chrono::CH_PI / 180.0), 0.05);
        const auto rocks = m_rocks->Query(lon - dlon, lat - dlat, lon + dlon, lat + dlat, m_min_radius);

        int added = 0;
        for (const auto& rock : rocks) {
            if (m_ids.count(rock.id))
                continue;
            const chrono::ChVector3d p = m_site.ToLocal(rock.lonDeg, rock.latDeg, 0.0);
            if ((chrono::ChVector2d(p.x(), p.y()) - chrono::ChVector2d(center.x(), center.y())).Length() > radius)
                continue;
            auto body = MakeBoulder(rock);
            m_sys->AddBody(body);
            if (vis)
                vis->BindItem(body);
            m_ids.insert(rock.id);
            m_bodies.push_back(body);
            m_largest = std::max(m_largest, static_cast<double>(rock.radiusM));
            ++added;
        }
        return added;
    }

    size_t GetNumRocks() const { return m_bodies.size(); }  ///< rocks in the system
    double GetLargestRadius() const { return m_largest; }   ///< largest rock so far (m)
    const std::vector<std::shared_ptr<chrono::ChBody>>& GetBodies() const { return m_bodies; }  ///< rock bodies

  private:
    /// A fixed body carrying the rock's shape, scaled to its size: the mesh for drawing and a convex hull for contact.
    std::shared_ptr<chrono::ChBody> MakeBoulder(const chrono::planet::ChRockInstance& rock) const {
        const chrono::planet::ChRockShape& rock_shape = m_shapes->GetShape(rock.meshId);
        const double r = rock.radiusM;

        // Orientation in the local ENU frame, which is the site frame
        const chrono::ChQuaterniond rot = rock.GetOrientation();

        // Rest the rock on the surface (which includes its plinth) and bury it by its bury fraction.
        double below, height;
        rock_shape.GetVerticalExtents(rot, below, height);
        const double ground = m_surface->GetElevation(rock.lonDeg, rock.latDeg) - m_site.GetOriginElevation();
        const double rise = m_rocks->GetCenterRise(rock, below * r, height * r);
        chrono::ChVector3d pos = m_site.ToLocal(rock.lonDeg, rock.latDeg, 0.0);
        pos.z() = ground + rise;

        auto body = chrono_types::make_shared<chrono::ChBody>();
        body->SetName("boulder_" + std::to_string(rock.id));
        body->SetPos(pos);
        body->SetRot(rot);
        body->SetFixed(true);

        // Visual: the shape's mesh, shared by all rocks of this shape
        auto shape = chrono_types::make_shared<chrono::ChVisualShapeTriangleMesh>();
        shape->SetMesh(rock_shape.GetMesh(), false);
        shape->SetScale(chrono::ChVector3d(r));
        shape->SetMutable(false);
        if (m_visual_material)
            shape->AddMaterial(m_visual_material);
        else
            shape->SetColor(m_color);
        body->AddVisualShape(shape);

        // Collision: a convex hull, plenty for a boulder
        std::vector<chrono::ChVector3d> hull = rock_shape.GetHullPoints();
        for (auto& point : hull)
            point *= r;
        auto coll = chrono_types::make_shared<chrono::ChCollisionShapeConvexHull>(m_material, hull);
        body->AddCollisionShape(coll);
        body->EnableCollision(true);
        body->GetCollisionModel()->SetFamily(m_family);
        body->GetCollisionModel()->DisallowCollisionsWith(m_family);  // fixed rocks never touch each other
        body->GetCollisionModel()->DisallowCollisionsWith(m_ignore_family);

        return body;
    }

    chrono::ChSystem* m_sys;
    std::shared_ptr<const chrono::planet::ChPlanetSurface> m_surface;
    chrono::planet::ChSiteFrame m_site;
    std::shared_ptr<chrono::planet::ChRockField> m_rocks;  ///< what places the rocks: the surface's rock field, if any
    std::shared_ptr<const chrono::planet::ChRockShapeLibrary> m_shapes;  ///< the shapes they take
    std::shared_ptr<chrono::ChContactMaterial> m_material;
    double m_min_radius;
    chrono::ChColor m_color;
    std::shared_ptr<chrono::ChVisualMaterial> m_visual_material;
    int m_family = kRockFamily;
    int m_ignore_family = kTerrainFamily;

    std::unordered_set<std::uint64_t> m_ids;
    std::vector<std::shared_ptr<chrono::ChBody>> m_bodies;
    double m_largest = 0.0;
};

#endif
