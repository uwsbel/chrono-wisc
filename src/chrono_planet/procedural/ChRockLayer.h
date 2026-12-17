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
// Procedural boulders.
//
// =============================================================================

#ifndef CH_ROCK_LAYER_H
#define CH_ROCK_LAYER_H

#include <vector>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"
#include "chrono_planet/procedural/ChRockField.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Boulders scattered over the body, in the numbers of Golombek and Rapp (1997): rocks of diameter D or larger cover
/// F(D) = k exp(-q(k) D) of the ground, with q(k) = qa + qb / k. As a filter it adds the mound of regolith each
/// rock sits in; the rocks themselves come from Query, and ChRockBodies makes bodies of them.
///
/// The default parameters describe no rocks (k = 0).
class CH_PLANET_API ChRockLayer : public ChSurfaceFilter, public ChRockField {
  public:
    struct Params {
        double coverage = 0;  ///< k, the share of the ground covered by rocks (e.g. 0.02), under 0.5
        double qa = 1.79;     ///< q(k) = qa + qb / k, per meter of diameter
        double qb = 0.152;
        /// Edges (m) of the size classes' diameters, strictly increasing.
        std::vector<double> bin_edges_m = {0.0625, 0.125, 0.25, 0.5, 1.0, 2.0, 4.0};
        /// Patchiness: k varies from coverage / coverage_spread to coverage * coverage_spread, in patches some
        /// patch_size (m) wide. 1: the same everywhere.
        double coverage_spread = 1;
        double patch_size = 200;
        int seed = 0;  ///< varies the realization
    };

    /// Throws std::invalid_argument on inconsistent parameters.
    ChRockLayer(const ChPlanetBody& body, const Params& params);
    ~ChRockLayer();

    virtual std::vector<ChRockInstance> Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const override;
    virtual double GetMaxRadius() const override;

    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

  private:
    struct SizeClass;
    size_t GetCoverageLevel(const ChVector3d& direction) const;
    bool MakeRock(int size_class, int face, int column, int row, ChRockInstance& rock) const;

    Params m_params;
    double m_radius;  // of the body
    std::vector<SizeClass> m_classes;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
