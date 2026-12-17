#include "chrono_planet/dem/Projection.h"

#include <stdexcept>
#include <utility>

#include <cpl_error.h>

namespace chrono {
namespace planet {

namespace {

// GDAL's errors kept off the console while in scope: a point outside a projection's domain is expected.
struct QuietErrors {
    QuietErrors() { CPLPushErrorHandler(CPLQuietErrorHandler); }
    ~QuietErrors() { CPLPopErrorHandler(); }
    QuietErrors(const QuietErrors&) = delete;
    QuietErrors& operator=(const QuietErrors&) = delete;
};

void destroy(OGRCoordinateTransformation* transformation) {
    OGRCoordinateTransformation::DestroyCT(transformation);
}

}  // namespace

Projection::Projection(const OGRSpatialReference& from, const OGRSpatialReference& to) : original_(OGRCreateCoordinateTransformation(&from, &to), destroy) {
    if (!original_)
        throw std::runtime_error("no transformation between the coordinate systems");
}

bool Projection::transform(int count, double* x, double* y, int* transformed) const {
    const QuietErrors quiet;
    Copy copy = take();
    const bool all = copy->Transform(count, x, y, nullptr, transformed);
    std::lock_guard<std::mutex> lock(mutex_);
    idle_.push_back(std::move(copy));
    return all;
}

Projection::Copy Projection::take() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (idle_.empty())
        return Copy(original_->Clone(), destroy);
    Copy copy = std::move(idle_.back());
    idle_.pop_back();
    return copy;
}

}  // namespace planet
}  // namespace chrono
