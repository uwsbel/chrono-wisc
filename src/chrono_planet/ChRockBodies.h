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
// The rocks of a rock field as bodies of a system.
//
// =============================================================================

#ifndef CH_ROCK_BODIES_H
#define CH_ROCK_BODIES_H

#include <memory>
#include <unordered_set>

#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/core/ChFrame.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterial.h"
#include "chrono/physics/ChSystem.h"

#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/procedural/ChRockField.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The rocks of a ChRockField as bodies of a system, to see and to run into, around a place that moves, such as a rover.
/// Rocks are added as it comes near and stay from then on. They are fixed bodies with the convex hull of their shape for
/// contact; override CreateBody for another kind, such as one that a wheel can push.
class CH_PLANET_API ChRockBodies {
  public:
    static constexpr int kRockFamily = 2;     ///< collision family of the rocks
    static constexpr int kTerrainFamily = 1;  ///< family the rocks do not collide with: give it to the body of the ground

    /// Rocks of at least a radius (m), over a surface in a site frame: those of the first ChRockField among the surface's
    /// filters, or of `rocks` if given.
    ChRockBodies(ChSystem* sys,
                 std::shared_ptr<const ChPlanetSurface> surface,
                 const ChSiteFrame& site,
                 std::shared_ptr<ChContactMaterial> material,
                 double min_radius,
                 std::shared_ptr<const ChRockField> rocks = nullptr);
    virtual ~ChRockBodies() {}

    /// Set the visual material of rocks created after this call (default: a grey with the cracks, pits and grain of the maps
    /// in data/planet/rocks).
    void SetVisualMaterial(std::shared_ptr<ChVisualMaterial> material) { m_visual_material = std::move(material); }
    std::shared_ptr<ChVisualMaterial> GetVisualMaterial() const { return m_visual_material; }

    /// Add the rocks within `radius` (m) of `center` (site x/y) that are not yet in the system, and larger ones from farther
    /// away, up to 10 times the radius, so that a rock is small on screen when it appears. New bodies are bound to `vis` if
    /// given, for a visual system that is already initialized. Returns the number of rocks added.
    int Update(const ChVector3d& center, double radius, ChVisualSystem* vis = nullptr);

    size_t GetNumRocks() const { return m_ids.size(); }

    /// Elevation (m) of the origin of a rock of a shape as it sits in a surface: on the lowest ground under it, so that it
    /// does not hang over a slope, and as deep in it as the rock says.
    static double GetOriginElevation(const ChPlanetSurface& surface, const ChRockInstance& rock, const ChRockShape& shape);

  protected:
    /// Make the body of a rock, which is then added to the system. `shape` is to be scaled by the rock's radius, and `frame`
    /// is where it lies in the site frame.
    virtual std::shared_ptr<ChBody> CreateBody(const ChRockInstance& rock, const ChRockShape& shape, const ChFrame<>& frame) const;

  private:
    ChSystem* m_sys;
    std::shared_ptr<const ChPlanetSurface> m_surface;
    ChSiteFrame m_site;
    std::shared_ptr<const ChRockField> m_rocks;
    std::shared_ptr<ChContactMaterial> m_material;
    std::shared_ptr<ChVisualMaterial> m_visual_material;
    double m_min_radius;
    std::unordered_set<std::uint64_t> m_ids;  ///< of the rocks in the system
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
