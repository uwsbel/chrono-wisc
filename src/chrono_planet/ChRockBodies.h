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

#ifndef CH_ROCK_BODIES_H
#define CH_ROCK_BODIES_H

#include <cstdint>
#include <memory>
#include <unordered_set>
#include <vector>

#include "chrono/assets/ChColor.h"
#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/core/ChFrame.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterial.h"
#include "chrono/physics/ChSystem.h"

#include "chrono_planet/ChApiPlanet.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/procedural/ChRockField.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The rocks of a ChRockField as bodies of a system, to see and to run into, around a place that moves, such as a rover.
/// Rocks are added as it comes near and stay from then on. A rock field is a pure function of longitude and latitude, so
/// the same rocks are there on every run. They sit in the ground of the surface, by each rock's share of burial.
///
/// By default a rock is a fixed body with the convex hull of its shape for contact. Derive from this class and override
/// CreateBody for another kind, such as one that a wheel can push.
class CH_PLANET_API ChRockBodies {
  public:
    static constexpr int kRockFamily = 2;     ///< default collision family of the rocks
    static constexpr int kTerrainFamily = 1;  ///< default family the rocks do not collide with

    /// Rocks of at least a radius (m), over a surface in a site frame. They are those of the first ChRockField among the
    /// surface's filters (none if it has none), in the shapes of ChRockShapeLibrary::GetDefault.
    ChRockBodies(ChSystem* sys,
                 std::shared_ptr<const ChPlanetSurface> surface,
                 const ChSiteFrame& site,
                 std::shared_ptr<ChContactMaterial> material,
                 double min_radius);
    virtual ~ChRockBodies();

    /// Set what places the rocks, for a field that is not one of the surface's filters.
    void SetRockField(std::shared_ptr<const ChRockField> rocks) { m_rocks = std::move(rocks); }

    /// Set the shapes of rocks created after this call.
    void SetShapes(std::shared_ptr<const ChRockShapeLibrary> shapes) { m_shapes = std::move(shapes); }

    /// Set the color of rocks created after this call (default: a grey a little darker than the ground of
    /// ChPlanetVisualizationVSG), with the cracks, pits and grain of the rock maps in data/planet/rocks.
    void SetColor(const ChColor& color);

    /// Set a visual material for rocks created after this call, in place of the one SetColor makes (for example a Hapke
    /// material for Chrono::Sensor cameras).
    void SetVisualMaterial(std::shared_ptr<ChVisualMaterial> material) { m_visual_material = std::move(material); }

    /// Set the collision family of rocks created after this call, and the family they ignore: give that one to the body of
    /// the ground.
    void SetCollisionFamilies(int rock_family, int terrain_family) {
        m_family = rock_family;
        m_ignored_family = terrain_family;
    }

    /// Add every rock within `radius` (m) of `center` (site x/y) that is not already in the system, and larger ones from
    /// farther away, in proportion to their size up to 10 times the radius, so a rock is small on screen when it appears.
    /// New bodies are bound to `vis` if given, so they appear in an already initialized visual system.
    /// Returns the number of rocks added.
    int Update(const ChVector3d& center, double radius, ChVisualSystem* vis = nullptr);

    size_t GetNumRocks() const { return m_bodies.size(); }                        ///< rocks in the system
    double GetLargestRadius() const { return m_largest; }                         ///< largest rock so far (m)
    const std::vector<std::shared_ptr<ChBody>>& GetBodies() const { return m_bodies; }  ///< rock bodies

  protected:
    /// Make the body of a rock, which is then added to the system. `shape` is at unit size, to be scaled by the rock's
    /// radius, and `frame` is where it lies in the site frame.
    virtual std::shared_ptr<ChBody> CreateBody(const ChRockInstance& rock, const ChRockShape& shape, const ChFrame<>& frame) const;

  private:
    /// Where a rock lies: on the ground, buried by its share.
    ChFrame<> Place(const ChRockInstance& rock, const ChRockShape& shape) const;

    ChSystem* m_sys;
    std::shared_ptr<const ChPlanetSurface> m_surface;
    ChSiteFrame m_site;
    std::shared_ptr<const ChRockField> m_rocks;
    std::shared_ptr<const ChRockShapeLibrary> m_shapes;
    std::shared_ptr<ChContactMaterial> m_material;
    std::shared_ptr<ChVisualMaterial> m_visual_material;
    double m_min_radius;
    int m_family = kRockFamily;
    int m_ignored_family = kTerrainFamily;

    std::unordered_set<std::uint64_t> m_ids;  ///< of the rocks in the system
    std::vector<std::shared_ptr<ChBody>> m_bodies;
    double m_largest = 0;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
