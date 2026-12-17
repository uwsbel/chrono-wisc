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
// The terrain of a planet, as one height function at any level of detail.
//
// =============================================================================

#ifndef CH_PLANET_SURFACE_H
#define CH_PLANET_SURFACE_H

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/ChPlanetBody.h"
#include "chrono_planet/ChSiteFrame.h"
#include "chrono_planet/filters/ChSurfaceFilter.h"
#include "chrono_planet/samplers/ChElevationSampler.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// The terrain of a planetary body, shared by physics and rendering: the heights of an elevation sampler, changed by
/// filters in the order they were added. ChMoon, ChMars and ChEarth make ready surfaces; for another body:
/// \code
/// ChPlanetBody body("Ceres", 469700.0, 0.284);
/// auto data = chrono_types::make_shared<ChGeoTiffStack>(body, std::vector<ChGeoTiffSource>{{"ceres_global.tif"}});
/// auto surface = chrono_types::make_shared<ChPlanetSurface>(body, data);
/// surface->AddFilter(chrono_types::make_shared<ChCraterLayer>(body, params, data));
/// \endcode
///
/// Everything depends only on longitude, latitude and sampling spacing. A level of detail is a spacing: the one a
/// ChPlanetQuadtree gives the mesh of a tile at that zoom, GetSampleSpacingAtZoom. Physics samples at the surface's own
/// zoom, so wheels and pixels ride one ground.
///
/// Add the filters before sharing the surface: queries are thread-safe, AddFilter is not.
class CH_PLANET_API ChPlanetSurface {
  public:
    static constexpr double kRootTileSize = 15;   ///< side of a tile at zoom 0 (degrees); each zoom halves it
    static constexpr int kMaxTileDivisions = 64;  ///< cells along the side of a tile, from zoom 5

    /// A surface on a body with the heights of `data` (null: level ground), which physics samples at the given zoom.
    explicit ChPlanetSurface(const ChPlanetBody& body, std::shared_ptr<ChElevationSampler> data = nullptr, int zoom = 15);

    const ChPlanetBody& GetBody() const { return m_body; }
    std::shared_ptr<ChElevationSampler> GetSampler() const { return m_sampler; }

    /// Set the height (m) of the ground where the sampler has no data (default: 0).
    void SetNoDataElevation(double height) { m_no_data_elevation = height; }

    /// Append a filter.
    void AddFilter(std::shared_ptr<ChSurfaceFilter> filter) { m_filters.push_back(std::move(filter)); }
    const std::vector<std::shared_ptr<ChSurfaceFilter>>& GetFilters() const { return m_filters; }

    /// The first filter that is a T, or null.
    template <class T>
    std::shared_ptr<T> FindFilter() const {
        for (const auto& filter : m_filters)
            if (auto found = std::dynamic_pointer_cast<T>(filter))
                return found;
        return nullptr;
    }

    /// This surface as it is now, with one more filter: what to draw that physics should not feel, typically the ruts of
    /// a soil model that samples this surface (ChDeformationFilter).
    std::shared_ptr<ChPlanetSurface> CreateView(std::shared_ptr<ChSurfaceFilter> extra) const;

    /// Cells along the side of a tile at a zoom.
    static int GetTileDivisions(int zoom);
    /// Spacing (degrees) at a zoom: that of the vertices of a tile's mesh.
    static double GetSampleSpacingAtZoom(int zoom);

    /// The zoom that physics samples at, and its spacing (degrees).
    int GetZoom() const { return m_zoom; }
    double GetSampleSpacing() const { return GetSampleSpacingAtZoom(m_zoom); }

    /// Height (m above the reference sphere) at a longitude and latitude (degrees), sampled at `spacing_deg` (0: that of
    /// physics).
    double GetElevation(double lon_deg, double lat_deg, double spacing_deg = 0) const;

    /// Heights over a grid, which may cross the dateline. Large grids are evaluated in parallel.
    void GetElevationGrid(const ChGeoGrid& grid, std::vector<double>& heights) const;

    /// The same in two stages: everything before the first ChDynamicFilter, which a caller may cache, and the rest.
    void GetStaticElevationGrid(const ChGeoGrid& grid, std::vector<double>& heights) const;
    void ApplyDynamicFilters(const ChGeoGrid& grid, std::vector<double>& heights) const;

    /// The sampler's own height at a point, or NaN where it has no data.
    double GetDataElevation(double lon_deg, double lat_deg, double spacing_deg = 0) const;

    /// What dynamic filters changed after the version `since`: grows `region` to include it, and returns the version of
    /// the latest change (0 if there was none).
    std::uint64_t GetChanges(std::uint64_t since, ChGeoRegion& region) const;

    /// A site frame with its origin on the surface at a point.
    ChSiteFrame MakeSiteFrame(double lon_deg, double lat_deg) const;

  private:
    using Evaluation = std::function<void(const ChGeoGrid& block, std::vector<double>& heights)>;
    void EvaluateInBlocks(const ChGeoGrid& grid, std::vector<double>& heights, const Evaluation& evaluate) const;
    void SampleData(const ChGeoGrid& grid, std::vector<double>& heights) const;
    size_t FindFirstDynamicFilter() const;

    ChPlanetBody m_body;
    std::shared_ptr<ChElevationSampler> m_sampler;
    std::vector<std::shared_ptr<ChSurfaceFilter>> m_filters;
    double m_no_data_elevation = 0;
    int m_zoom;
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
