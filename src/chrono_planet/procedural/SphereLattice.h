#ifndef CH_PLANET_SPHERE_LATTICE_H
#define CH_PLANET_SPHERE_LATTICE_H

// Cells of nearly equal size over the whole sphere, for scattering features (craters, rocks) evenly: each face of a
// cube around the body is cut into N x N cells, evenly in angle across the face. A lattice in longitude and latitude
// would crowd its cells, and so its features, toward the poles; here cells differ in area by a factor of 1.41 at
// most, which relativeArea gives so that a layer can keep its features equally dense everywhere. Internal to the
// library.

#include <algorithm>
#include <cmath>

#include "chrono/core/ChVector3.h"
#include "chrono/utils/ChConstants.h"

#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/core/PlanetMath.h"

namespace chrono {
namespace planet {
namespace field {

// The outward normal of cube face f (0 to 5) and the two axes across it.
struct CubeFace {
    ChVector3d n, a, b;
};

inline const CubeFace& cubeFace(int f) {
    static const CubeFace faces[6] = {
        {ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1)},  {ChVector3d(-1, 0, 0), ChVector3d(0, -1, 0), ChVector3d(0, 0, 1)},
        {ChVector3d(0, 1, 0), ChVector3d(-1, 0, 0), ChVector3d(0, 0, 1)}, {ChVector3d(0, -1, 0), ChVector3d(1, 0, 0), ChVector3d(0, 0, 1)},
        {ChVector3d(0, 0, 1), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0)},  {ChVector3d(0, 0, -1), ChVector3d(1, 0, 0), ChVector3d(0, -1, 0)},
    };
    return faces[f];
}

class SphereLattice {
  public:
    // A lattice whose cells are `cellAngle` (radians) across at the middle of a face, or a little more: a face
    // holds a whole number of them. Elsewhere they are narrower, down to 0.707 of that.
    explicit SphereLattice(double cellAngle) : m_n(static_cast<int>(std::clamp(std::floor(CH_PI_2 / cellAngle), 1.0, 6.0e7))) {}

    // One number for a cell's face and column, for hashing with its row: columns stay under 2^26.
    static int column(int f, int i) { return i + (f << 26); }

    // The unit vector of point (u, v) of face f, in cells from the face's corner: cell (i, j) spans i..i+1 and j..j+1.
    ChVector3d direction(int f, double u, double v) const {
        const CubeFace& face = cubeFace(f);
        const double a = std::tan(CH_PI_4 * (2.0 * u / m_n - 1.0)), b = std::tan(CH_PI_4 * (2.0 * v / m_n - 1.0));
        const ChVector3d d = face.n + face.a * a + face.b * b;
        return d * (1.0 / d.Length());
    }

    // The area of a cell around point (u, v) of a face, as a share of that of a cell at the middle: 1 there, 0.707
    // at the middle of a face's edge.
    double relativeArea(double u, double v) const {
        const double a = std::tan(CH_PI_4 * (2.0 * u / m_n - 1.0)), b = std::tan(CH_PI_4 * (2.0 * v / m_n - 1.0));
        const double r2 = 1.0 + a * a + b * b;
        return (1.0 + a * a) * (1.0 + b * b) / (r2 * std::sqrt(r2));
    }

    // Calls visit(f, i, j) for every cell that holds a point within `radius` (radians) of the unit vector `center`,
    // and for some that do not: those of the box, in each face's own coordinates, around the cap.
    template <class Visit>
    void forEachCellInCap(const ChVector3d& center, double radius, Visit&& visit) const {
        // A face reaches 54.74 degrees from its normal, at its corners
        const double cosReach = std::cos(std::min(CH_PI, radius + 0.9553166181245093));
        const double sinRadius = radius < CH_PI_2 ? std::sin(radius) : 1.0;
        for (int f = 0; f < 6; ++f) {
            const CubeFace& face = cubeFace(f);
            const double along = Vdot(center, face.n);
            if (along < cosReach)
                continue;
            int i0, i1, j0, j1;
            if (!span(Vdot(center, face.a), along, radius, sinRadius, i0, i1) || !span(Vdot(center, face.b), along, radius, sinRadius, j0, j1))
                continue;
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i)
                    visit(f, i, j);
        }
    }

  private:
    // The cells, along one axis of a face, that the cap spans: its extent in angle about the face's other axis, as
    // the extent in longitude of a cap about a pole. False if it misses the face.
    bool span(double across, double along, double radius, double sinRadius, int& first, int& last) const {
        double lo = -CH_PI_4, hi = CH_PI_4;
        const double norm = std::sqrt(across * across + along * along);
        if (radius < CH_PI_2 && norm > sinRadius) {
            const double mid = std::atan2(across, along), half = std::asin(sinRadius / norm);
            lo = std::max(lo, mid - half);
            hi = std::min(hi, mid + half);
            if (lo > hi)
                return false;
        }
        first = std::clamp(static_cast<int>(std::floor((lo / CH_PI_4 + 1.0) * 0.5 * m_n)), 0, m_n - 1);
        last = std::clamp(static_cast<int>(std::floor((hi / CH_PI_4 + 1.0) * 0.5 * m_n)), 0, m_n - 1);
        return true;
    }

    int m_n;
};

// The longitude and latitude (degrees) of a unit vector, +z north and +x at longitude 0. Unlike util::lonLatOf it takes
// the vector as already of unit length: dividing by a length a bit off 1 would move every crater and rock by a bit.
inline void lonLatOfDirection(const ChVector3d& d, double& lonDeg, double& latDeg) {
    lonDeg = util::rad2deg(std::atan2(d.y(), d.x()));
    latDeg = util::rad2deg(std::asin(std::clamp(d.z(), -1.0, 1.0)));
}

// `lonDeg`, whole turns away if need be, as near to another longitude as it comes.
inline double nearestTurn(double lonDeg, double toLonDeg) {
    return lonDeg + 360.0 * std::round((toLonDeg - lonDeg) / 360.0);
}

// A cap that holds a box of longitudes and latitudes: the unit vector of its middle, its radius (radians) and the
// longitude of the middle.
struct Cap {
    ChVector3d center;
    double radius, lon;
};
inline Cap capOfBox(double lon0, double lat0, double lon1, double lat1) {
    auto dir = [](double lonDeg, double latDeg) { return util::dirFromLonLat(lonDeg, std::clamp(latDeg, -90.0, 90.0)); };
    const double lonM = 0.5 * (lon0 + lon1), latM = 0.5 * (lat0 + lat1);
    const ChVector3d center = dir(lonM, latM);
    // By the chord to its corners and the middles of its sides, which keeps its precision for a box a hair across
    double farthest = 0.0;
    for (double lon : {lon0, lonM, lon1})
        for (double lat : {lat0, latM, lat1})
            farthest = std::max(farthest, (center - dir(lon, lat)).Length());
    // The box bulges past the chords between these nine points: a tenth more covers it
    return {center, std::min(CH_PI, 1.1 * 2.0 * std::asin(std::min(1.0, 0.5 * farthest)) + 1e-15), lonM};
}
inline Cap capOfGrid(const ChGeoGrid& grid) {
    return capOfBox(grid.lon0, grid.lat0, grid.GetLon(grid.nx - 1), grid.GetLat(grid.ny - 1));
}

}  // namespace field
}  // namespace planet
}  // namespace chrono

#endif
