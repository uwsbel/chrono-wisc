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
// Procedural impact craters with a configurable size-frequency distribution
// and depth/rim morphometry.
//
// =============================================================================

#ifndef CH_CRATER_LAYER_H
#define CH_CRATER_LAYER_H

#include <memory>
#include <vector>

#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/procedural/ChReliefLayer.h"
#include "chrono_planet/procedural/ChSizeFrequency.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// One crater of the procedural field, deterministic from its grid cell.
struct CH_PLANET_API ChCraterInstance {
    double lon = 0, lat = 0;            ///< center (degrees)
    double diameter = 0;                ///< nominal rim-to-rim diameter (m)
    double depth = 0;                   ///< floor depth below the surrounding surface (m)
    double rim_height = 0;              ///< rim height above the surrounding surface (m)
    bool is_complex = false;            ///< past the simple-to-complex transition
    double freshness = 1.0;             ///< how far it keeps its depth and rim: 1 newly made, 0.15 worn down
};

/// Impact craters scattered over the body, a pure function of longitude and latitude.
/// Craters come in size classes. Each class has a jittered grid whose cells are 2.5 class diameters
/// wide, and a cell holds a crater with the class's density (probability). A crater's diameter
/// varies within its class and its age varies from fresh (sharp rim, ejecta rays) to subdued.
/// Depth and rim height follow power laws in diameter, with a simple-to-complex transition above
/// which floors flatten and central peaks appear (the form of Pike, 1977).
///
/// The default parameters describe no craters. See planets/moon for a calibrated lunar set, and use
/// it as a template for other bodies: the transition diameter scales roughly with 1/gravity.
class CH_PLANET_API ChCraterLayer : public ChReliefLayer {
  public:
    struct Params {
        /// Class diameters (km), strictly decreasing.
        std::vector<double> diameters_km;
        /// Per-class probability, in [0, 1], that a jitter cell holds a crater. Same length as diameters_km, or
        /// empty with `distribution`.
        std::vector<double> densities;
        /// How many craters of each size the ground holds, in place of `densities`: each class then takes the
        /// craters from its own diameter down to the next class's (half its own, for the last), in the number the
        /// distribution gives for that range, so the counts of the craters laid down follow it. A class's cells are
        /// 2.5 of its diameters across and hold one crater at most, which caps a class near the lunar equilibrium:
        /// a distribution asking for more is held to that.
        std::shared_ptr<const ChSizeFrequency> distribution;

        double complex_diameter_km = 0;  ///< simple-to-complex transition diameter (km)
        double simple_depth_ratio = 0;   ///< simple crater depth / diameter
        double simple_rim_ratio = 0;     ///< simple crater rim height / diameter
        double complex_depth_coef = 0;   ///< complex crater depth = coef * D^exp (km)
        double complex_depth_exp = 0;    ///< exponent of the complex depth law
        double complex_rim_coef = 0;     ///< complex crater rim height = coef * D^exp (km)
        double complex_rim_exp = 0;      ///< exponent of the complex rim law
        double floor_flattening_km = 30; ///< diameter range above the transition over which floors flatten fully (km)
        double peak_diameter_ratio = 0.22;  ///< central peak diameter / crater diameter, complex craters (after Pike)
        double peak_height_ratio = 0.22;    ///< central peak height / crater depth, complex craters

        /// Small craters, made in loose regolith, are shallower when fresh than the larger simple ones. Under
        /// `shallow_below_km` the depth/diameter of a fresh crater falls, linearly in the logarithm of its diameter,
        /// from simple_depth_ratio to `shallow_depth_ratio` at `shallow_at_km`, and keeps that under it. Its rim's
        /// height falls in the same proportion. 0, the default: none are shallower.
        /// On the Moon: 0.196 at 400 m, about 0.15 from 100 to 200 m and 0.12 from 30 to 100 m (Stopar et al.,
        /// "Relative depths of simple craters and the nature of the lunar regolith", Icarus 298, 2017).
        double shallow_below_km = 0;
        double shallow_at_km = 0;
        double shallow_depth_ratio = 0;

        int seed = 0;  ///< varies the realization; 0 reproduces the reference field
    };

    /// Construct the layer for a body. Throws std::invalid_argument on inconsistent parameters.
    /// `data` is the elevation source the layer goes over: a crater large enough for the source to show at its center
    /// (four samples of ChElevationSampler::GetResolution across) is left out, since the source has the ground's own
    /// craters of that size; one under two samples across is whole, and between the two its depth and rim are in
    /// part. Null, the default: every crater is laid down.
    ChCraterLayer(const ChPlanetBody& body, const Params& params, std::shared_ptr<const ChElevationSampler> data = nullptr);
    ~ChCraterLayer();

    const Params& GetParams() const;

    /// Number of size classes, and the probability that a jitter cell of a class holds a crater: the density
    /// given, or the one derived from the distribution.
    int GetNumClasses() const;
    double GetClassDensity(int size_class) const;

    /// Craters of diameter >= min_diameter (m) whose centers lie in a longitude/latitude rectangle (degrees),
    /// half-open on the max edges. Diameters, depths and rims are the full-resolution values; a query spacing
    /// coarser than a crater fades its relief out of the height, not out of this list.
    std::vector<ChCraterInstance> Query(double min_lon,
                                        double min_lat,
                                        double max_lon,
                                        double max_lat,
                                        double min_diameter) const;

    virtual double GetHeight(double lon_deg, double lat_deg, double spacing_deg) const override;
    virtual void AddToGrid(const ChGeoGrid& grid, std::vector<double>& heights) const override;

    struct Model;

  private:
    std::unique_ptr<const Model> m_model;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
