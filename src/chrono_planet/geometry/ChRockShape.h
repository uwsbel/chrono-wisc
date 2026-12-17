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

/// The shape of a rock: a mesh to draw, and the points whose convex hull stands for it in contact. A shape is centered
/// on its origin and scaled so its farthest point is at distance 1, so a rock of radius r is the shape scaled by r.
class CH_PLANET_API ChRockShape {
  public:
    /// A shape from a mesh of unit radius about the origin and the points of its hull. `extent_points` are the points
    /// its vertical extents are measured on; empty, the default: the hull's.
    ChRockShape(std::shared_ptr<ChTriangleMeshConnected> mesh, std::vector<ChVector3d> hull_points, std::vector<ChVector3d> extent_points = {});

    /// Triangle mesh for drawing, with texture coordinates. All rocks of this shape share it, so do not modify it: set
    /// the rock's size as the scale of its visual shape.
    std::shared_ptr<ChTriangleMeshConnected> GetMesh() const { return m_mesh; }

    /// Points of the surface, whose convex hull stands for the rock in contact.
    const std::vector<ChVector3d>& GetHullPoints() const { return m_hull; }

    /// How far the shape reaches below its origin, and its height from bottom to top, once rotated by `rot`.
    void GetVerticalExtents(const ChQuaterniond& rot, double& below, double& height) const;

  private:
    std::shared_ptr<ChTriangleMeshConnected> m_mesh;
    std::vector<ChVector3d> m_hull;
    std::vector<ChVector3d> m_extent_points;
};

/// The shapes rocks are drawn from: ChRockInstance::shape_index picks one. Start from the default library, from an empty
/// one, or from a copy of either, and add shapes of your own.
class CH_PLANET_API ChRockShapeLibrary {
  public:
    /// An empty library.
    ChRockShapeLibrary() = default;

    /// Add a shape, after those already there.
    void AddShape(std::shared_ptr<const ChRockShape> shape);
    size_t GetNumShapes() const { return m_shapes.size(); }

    /// The shape for an id. Ids wrap modulo the number of shapes. Throws std::out_of_range on an empty library.
    const ChRockShape& GetShape(int id) const;

    /// The module's own shapes: twelve rounded boulders, angular blocks and slabs, generated on first use and the
    /// same on every run.
    static std::shared_ptr<const ChRockShapeLibrary> GetDefault();

  private:
    std::vector<std::shared_ptr<const ChRockShape>> m_shapes;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
