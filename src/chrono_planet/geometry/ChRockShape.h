#ifndef CH_ROCK_SHAPE_H
#define CH_ROCK_SHAPE_H

#include <memory>
#include <vector>

#include "chrono/core/ChQuaternion.h"
#include "chrono/core/ChVector3.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One of a fixed library of rock shapes: rounded boulders, angular blocks and slabs. Every shape is centered on its
/// origin and scaled so its farthest point is at distance 1, so a rock of radius r is the shape scaled by r.
/// ChRockInstance::meshId names the shape of each rock a ChRockLayer places.
class CH_PLANET_API ChRockShape {
  public:
    static constexpr int kCount = 12;  ///< number of shapes in the library

    /// The shape for an id. Ids wrap modulo kCount. The library is built on first use and is the same on every run.
    static const ChRockShape& Get(int id);

    /// Triangle mesh for drawing, with normals that keep fracture faces sharp. All rocks of this shape share it, so
    /// do not modify it: set the rock's size as the scale of its visual shape.
    std::shared_ptr<ChTriangleMeshConnected> GetMesh() const { return m_mesh; }

    /// A few dozen points of the surface, whose convex hull stands for the rock in contact.
    const std::vector<ChVector3d>& GetHullPoints() const { return m_hull; }

    /// How far the shape reaches below its origin, and its height from bottom to top, once rotated by `rot`.
    void GetVerticalExtents(const ChQuaterniond& rot, double& below, double& height) const;

  private:
    explicit ChRockShape(int seed);

    std::shared_ptr<ChTriangleMeshConnected> m_mesh;
    std::vector<ChVector3d> m_hull;
    std::vector<ChVector3d> m_extent_points;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
