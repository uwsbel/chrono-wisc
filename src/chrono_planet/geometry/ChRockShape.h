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
// Shapes of rocks.
//
// =============================================================================

#ifndef CH_ROCK_SHAPE_H
#define CH_ROCK_SHAPE_H

#include <memory>
#include <vector>

#include "chrono/core/ChQuaternion.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The shape of a rock about its origin. Its farthest point is at distance 1, so a rock of radius r is the shape scaled by r.
class CH_PLANET_API ChRockShape {
  public:
    static constexpr int kNumShapes = 12;

    /// One of the module's rounded boulders, angular blocks and slabs. Ids wrap around.
    static const ChRockShape& Get(int id);

    /// Whether a shape is a slab, a plate of layered rock a fifth as thick as it is long, and not a block or a boulder.
    static bool IsSlab(int id);

    /// The mesh to draw, with texture coordinates. All rocks of this shape share it: do not modify it.
    std::shared_ptr<ChTriangleMeshConnected> GetMesh() const { return m_mesh; }

    /// Points of the surface, whose convex hull stands for the rock in contact.
    const std::vector<ChVector3d>& GetHullPoints() const { return m_hull; }

    /// The mean of its length and width seen from above as it lies. That is the diameter of a rock counted in a picture, so a
    /// rock of that diameter D is the shape scaled by D / GetWidth().
    double GetWidth() const { return m_width; }

    /// How far the shape reaches below its origin, and its height from bottom to top, once rotated by `rot`.
    void GetVerticalExtents(const ChQuaterniond& rot, double& below, double& height) const;

  private:
    explicit ChRockShape(int id);

    std::vector<ChVector3d> m_hull;
    std::shared_ptr<ChTriangleMeshConnected> m_mesh;
    double m_width;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
