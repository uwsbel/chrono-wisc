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
// Procedural impact craters.
//
// =============================================================================

#ifndef CH_CRATER_LAYER_H
#define CH_CRATER_LAYER_H

#include <memory>
#include <vector>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Impact craters scattered over the body. They come in size classes, each with a grid of cells 2.5 class diameters
/// wide that hold one crater at most. A crater's diameter varies within its class, and its age from fresh (deep, sharp
/// rim, ejecta rays) to subdued. Depth and rim height follow power laws in diameter, with a simple-to-complex transition
/// above which floors flatten and central peaks appear (the form of Pike, 1977).
///
/// The default parameters describe no craters. ChMoon::CraterParams is a calibrated set to start from; the transition
/// diameter scales roughly with 1/gravity.
class CH_PLANET_API ChCraterLayer : public ChSurfaceFilter {
  public:
    struct Params {
        std::vector<double> diameters_km;  ///< largest diameter of each class, strictly decreasing
        std::vector<double> densities;     ///< for each class, the probability that a cell holds a crater

        double complex_diameter_km = 0;   ///< simple-to-complex transition diameter
        double simple_depth_ratio = 0;    ///< depth / diameter of a simple crater
        double simple_rim_ratio = 0;      ///< rim height / diameter of a simple crater
        double complex_depth_coef = 0;    ///< depth of a complex crater = coef * D^exp (km)
        double complex_depth_exp = 0;
        double complex_rim_coef = 0;      ///< rim height of a complex crater = coef * D^exp (km)
        double complex_rim_exp = 0;
        double floor_flattening_km = 30;  ///< diameters over the transition within which floors flatten fully

        int seed = 0;  ///< varies the realization
    };

    /// `data` is the elevation source the craters go over. It shows the ground's own large craters, so one of at least
    /// four times ChElevationSampler::GetResolution across is left out, and one of two to four times is there in part.
    /// Null: every crater is laid down. Throws std::invalid_argument on inconsistent parameters.
    ChCraterLayer(const ChPlanetBody& body, const Params& params, std::shared_ptr<const ChElevationSampler> data = nullptr);
    ~ChCraterLayer();

    virtual void ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

  private:
    struct SizeClass;
    struct Crater;
    bool MakeCrater(int size_class, int face, int column, int row, Crater& crater) const;

    Params m_params;
    std::shared_ptr<const ChElevationSampler> m_data;
    double m_km_per_degree;
    std::vector<SizeClass> m_classes;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
