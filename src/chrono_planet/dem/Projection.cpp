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

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <cpl_error.h>

#include "chrono_planet/dem/Projection.h"

namespace chrono {
namespace planet {

Projection::Projection(const OGRSpatialReference& from, const OGRSpatialReference& to)
    : m_original(OGRCreateCoordinateTransformation(&from, &to), OGRCoordinateTransformation::DestroyCT) {
    if (!m_original)
        throw std::runtime_error("ChGeoTiffStack: no transformation between the coordinate systems of a raster and the body");
}

bool Projection::Transform(int count, double* x, double* y) const {
    Copy copy(nullptr, OGRCoordinateTransformation::DestroyCT);
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_idle.empty()) {
            copy.reset(m_original->Clone());
        } else {
            copy = std::move(m_idle.back());
            m_idle.pop_back();
        }
    }
    std::vector<int> transformed(count);
    CPLPushErrorHandler(CPLQuietErrorHandler);  // a point outside the domain is expected
    copy->Transform(count, x, y, nullptr, transformed.data());
    CPLPopErrorHandler();
    bool all = true;
    for (int k = 0; k < count; ++k)
        if (!transformed[k] || !std::isfinite(x[k]) || !std::isfinite(y[k])) {
            x[k] = y[k] = std::numeric_limits<double>::quiet_NaN();
            all = false;
        }
    std::lock_guard<std::mutex> lock(m_mutex);
    m_idle.push_back(std::move(copy));
    return all;
}

}  // namespace planet
}  // namespace chrono
