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

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/dem/Raster.h"
#include "chrono_planet/dem/RasterDownload.h"

namespace chrono {
namespace planet {

bool ChGeoTiffSource::IsAvailable() const {
    return std::filesystem::exists(path);
}

ChGeoTiffStack::ChGeoTiffStack(const ChPlanetBody& body, const std::vector<ChGeoTiffSource>& sources) {
    for (const ChGeoTiffSource& source : sources) {
        if (!source.IsAvailable() && !source.url.empty())
            DownloadRaster(source.url, source.url_options, source.path);
        m_rasters.push_back(std::make_unique<Raster>(source, body));
    }
}

ChGeoTiffStack::~ChGeoTiffStack() = default;

std::vector<const Raster*> ChGeoTiffStack::SelectRasters(double min_lon, double max_lon, double min_lat, double max_lat, double spacing) const {
    const Raster* base = nullptr;
    std::vector<const Raster*> selected(1);
    for (const auto& raster : m_rasters) {
        if (!raster->Meets(min_lon, max_lon, min_lat, max_lat))
            continue;
        if (raster->IsOverlay()) {
            selected.push_back(raster.get());
            continue;
        }
        const double pixel = raster->GetPixelSize();
        const bool fine = pixel <= spacing, base_fine = base && base->GetPixelSize() <= spacing;
        if (!base || (fine ? !base_fine || pixel > base->GetPixelSize() : !base_fine && pixel < base->GetPixelSize()))
            base = raster.get();
    }
    selected[0] = base;
    if (!base)
        selected.erase(selected.begin());
    return selected;
}

void ChGeoTiffStack::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    // From the top down, until nothing shows through
    std::vector<double> values(heights.size()), weights(heights.size()), uncovered(heights.size(), 1.0);
    std::fill(heights.begin(), heights.end(), 0.0);
    const auto rasters = SelectRasters(grid.lon0, grid.GetLon(grid.nx - 1), grid.lat0, grid.GetLat(grid.ny - 1), grid.spacing);
    for (auto raster = rasters.rbegin(); raster != rasters.rend(); ++raster) {
        (*raster)->Sample(grid, values, weights);
        for (size_t k = 0; k < heights.size(); ++k) {
            heights[k] += uncovered[k] * weights[k] * values[k];
            uncovered[k] *= 1.0 - weights[k];
        }
        if (*std::max_element(uncovered.begin(), uncovered.end()) == 0.0)
            return;
    }
    for (size_t k = 0; k < heights.size(); ++k)
        heights[k] = uncovered[k] < 1.0 ? heights[k] / (1.0 - uncovered[k]) : kNoData;
}

double ChGeoTiffStack::GetResolution(double lon, double lat) const {
    double resolution = std::numeric_limits<double>::infinity();
    for (const Raster* raster : SelectRasters(lon, lon, lat, lat, 0.0)) {
        const double weight = raster->GetWeight(lon, lat), pixel = raster->GetPixelSize();
        if (weight > 0.0)
            resolution = std::isinf(resolution) ? pixel : resolution * std::pow(pixel / resolution, weight);
    }
    return resolution;
}

}  // namespace planet
}  // namespace chrono
