#ifndef CH_PLANET_PROJECTION_H
#define CH_PLANET_PROJECTION_H

// Internal: includes GDAL headers.

#include <memory>
#include <mutex>
#include <vector>

#include <ogr_spatialref.h>

namespace chrono {
namespace planet {

// A transformation from one coordinate system to another, for any number of threads at once. GDAL's own serves one at a
// time, so each caller gets a copy, kept for the next.
class Projection {
  public:
    // Throws std::runtime_error if there is no transformation between the two.
    Projection(const OGRSpatialReference& from, const OGRSpatialReference& to);

    // Transforms points in place. False if any is outside the domain; those become NaN.
    bool Transform(int count, double* x, double* y) const;

  private:
    using Copy = std::unique_ptr<OGRCoordinateTransformation, void (*)(OGRCoordinateTransformation*)>;
    mutable std::mutex m_mutex;
    mutable std::vector<Copy> m_idle;
    Copy m_original;  // only copied
};

}  // namespace planet
}  // namespace chrono

#endif
