#ifndef CH_PLANET_FIELDGRID_H
#define CH_PLANET_FIELDGRID_H

// Laying round features down on a sampling grid, internal to the procedural layers.

#include <algorithm>
#include <cmath>
#include <vector>

#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {
namespace field {

// The cosine of every row's latitude.
inline std::vector<double> rowCosines(const ChGeoGrid& grid) {
    std::vector<double> cosines(grid.ny);
    for (int j = 0; j < grid.ny; ++j)
        cosines[j] = util::cosLatClamped(grid.GetLat(j));
    return cosines;
}

// Calls addSpan(j, i0, i1, north, unitsPerDegLon) for the samples i0..i1 of every row j that lie within `reach` of a
// center: `north` is the row's distance north of it. Distances are in any unit, `unitsPerDeg` of them to a degree of latitude.
template <class AddSpan>
void scatterDisc(const ChGeoGrid& grid, const std::vector<double>& rowCosines, double lonDeg, double latDeg, double reach, double unitsPerDeg, AddSpan&& addSpan) {
    const double reachDeg = reach / unitsPerDeg;
    const int j0 = static_cast<int>(std::ceil(std::max(0.0, (latDeg - reachDeg - grid.lat0) / grid.step_lat)));
    const int j1 = static_cast<int>(std::floor(std::min(grid.ny - 1.0, (latDeg + reachDeg - grid.lat0) / grid.step_lat)));
    for (int j = j0; j <= j1; ++j) {
        const double north = (grid.GetLat(j) - latDeg) * unitsPerDeg, half2 = reach * reach - north * north;
        if (half2 <= 0.0)
            continue;
        const double unitsPerDegLon = unitsPerDeg * rowCosines[j], halfDeg = std::sqrt(half2) / unitsPerDegLon;
        const int i0 = static_cast<int>(std::ceil(std::max(0.0, (lonDeg - halfDeg - grid.lon0) / grid.step_lon)));
        const int i1 = static_cast<int>(std::floor(std::min(grid.nx - 1.0, (lonDeg + halfDeg - grid.lon0) / grid.step_lon)));
        if (i0 <= i1)
            addSpan(j, i0, i1, north, unitsPerDegLon);
    }
}

}  // namespace field
}  // namespace planet
}  // namespace chrono

#endif
