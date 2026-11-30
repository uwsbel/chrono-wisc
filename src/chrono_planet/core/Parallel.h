#ifndef CH_PLANET_PARALLEL_H
#define CH_PLANET_PARALLEL_H

#include "chrono_planet/ChApiPlanet.h"

// OpenMP helpers for the tile build's grid passes. No-ops without OpenMP.

#include <algorithm>
#include <cstddef>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace chrono {
namespace planet {

namespace util {

// Grids below this run on the calling thread.
constexpr size_t kParallelMinSamples = 128 * 128;

// True when a grid of samples is large enough to be worth a team.
inline bool parallelGrid(size_t samples) { return samples >= kParallelMinSamples; }

// Team size: OpenMP's own, so OMP_NUM_THREADS and omp_set_num_threads apply.
inline int parallelThreads() {
#ifdef _OPENMP
    return std::max(1, omp_get_max_threads());
#else
    return 1;
#endif
}

}  // namespace util

}  // namespace planet
}  // namespace chrono

#endif   // CH_PLANET_PARALLEL_H
