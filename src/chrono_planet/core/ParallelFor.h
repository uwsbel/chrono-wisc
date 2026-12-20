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
// A parallel loop whose body may throw.
//
// =============================================================================

#ifndef CH_PLANET_PARALLEL_FOR_H
#define CH_PLANET_PARALLEL_FOR_H

#include <exception>

namespace chrono {
namespace planet {

// Calls body(k) for every k from 0 to count - 1, on the threads of OpenMP unless `parallel` is false. Samplers, filters and painters may throw, and
// no exception may leave an OpenMP loop: the first is thrown again after it.
template <class Body>
void ParallelFor(int count, Body&& body, bool parallel = true) {
    std::exception_ptr error;
#pragma omp parallel for schedule(dynamic) if (parallel && count > 1)
    for (int k = 0; k < count; ++k) {
        try {
            body(k);
        } catch (...) {
#pragma omp critical(ChPlanet_ParallelFor)
            if (!error)
                error = std::current_exception();
        }
    }
    if (error)
        std::rethrow_exception(error);
}

}  // namespace planet
}  // namespace chrono

#endif
