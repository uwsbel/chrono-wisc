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
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/lod/ChTileSunlight.h"

namespace chrono {
namespace planet {

namespace {

// Half the angle (rad) the Sun's disk spans, at the Earth and the Moon.
constexpr double kSunRadius = 0.00465;
// Terrain this much higher (m) than the ground in question is looked for, however far away it must be.
constexpr double kHighestRelief = 12000.0;
// Steps along the line to the Sun are the distance covered over this, or a step of the grid if that is longer.
constexpr double kStepsPerDistance = 24.0;
// Steps between which the longitude and latitude under the line are interpolated, where they change by less than this.
constexpr int kStepsPerSegment = 4;
constexpr double kStraightDeg = 10.0;
// Samples per side of the grids around the first one, each covering twice as much as the one before.
constexpr int kAroundSamples = 65;
// Cells per side of the lattice that the shadows of far terrain are found on. Terrain is far from this many cells on.
constexpr int kFarCells = 16, kFarDistanceCells = 4;

// Heights over a rectangle of longitude and latitude. Longitudes are counted from its middle.
class Heights {
  public:
    Heights(const ChGeoGrid& grid, std::vector<double> values) : m_grid(grid), m_values(std::move(values)) {
        m_highest = *std::max_element(m_values.begin(), m_values.end());
    }

    double GetHighest() const { return m_highest; }

    // Interpolate the height at a point, unless it is outside.
    bool Get(const util::LonLat& point, double& height) const {
        const double column = 0.5 * (m_grid.n - 1) + point.lon / m_grid.step_lon, row = (point.lat - m_grid.lat0) / m_grid.step_lat;
        if (!(column >= 0 && row >= 0 && column <= m_grid.n - 1 && row <= m_grid.n - 1))
            return false;
        const int i = std::min(static_cast<int>(column), m_grid.n - 2), j = std::min(static_cast<int>(row), m_grid.n - 2);
        const double* corner = &m_values[static_cast<std::size_t>(j) * m_grid.n + i];
        const double south = util::lerp(corner[0], corner[1], column - i), north = util::lerp(corner[m_grid.n], corner[m_grid.n + 1], column - i);
        height = util::lerp(south, north, row - j);
        return true;
    }

  private:
    ChGeoGrid m_grid;
    std::vector<double> m_values;
    double m_highest;
};

// A grid about the center of another that reaches `scale` times as far north and south, and at least as far on the ground
// to the east and west: all the way round if it reaches a pole.
ChGeoGrid GridAround(const ChGeoGrid& grid, double scale) {
    const double half = 0.5 * (grid.n - 1);
    const double lon = grid.lon0 + half * grid.step_lon, lat = grid.lat0 + half * grid.step_lat;
    const double half_height = scale * half * grid.step_lat;
    const double south = std::max(lat - half_height, -90.0), north = std::min(lat + half_height, 90.0);
    const double cos_lat = util::cosLatClamped(std::max(std::abs(south), std::abs(north)));
    const double half_width = std::min(std::max(scale * half * grid.step_lon, half_height / cos_lat), 180.0);
    const double step_lon = 2.0 * half_width / (kAroundSamples - 1), step_lat = (north - south) / (kAroundSamples - 1);
    return {lon - half_width, south, step_lon, step_lat, kAroundSamples, step_lat};
}

// The distance along a line that rises from the ground at an angle of the given sine, at which it is `height` above a
// sphere. A line that falls first passes below the sphere.
double DistanceToHeight(double height, double sin_elevation, double radius) {
    return radius * (std::sqrt(sin_elevation * sin_elevation + 2.0 * height / radius) - sin_elevation);
}

// The line from a point to the center of the Sun.
struct SunLine {
    ChVector3d up;         // at the point
    double from_center;    // of the body, to the point
    double sin_elevation;  // of the Sun
};

// A step along such a line.
struct Step {
    double distance;  // from the point
    double line;      // from the center of the body to the line
    double rise;      // along the line from its lowest point
    double blur;      // height over which the Sun's disk and the spacing of the grid blur a shadow
};

// The terrain between a tile and where the lines to the Sun are above all of it.
class Surroundings {
  public:
    // `step` is the spacing of the tile's samples (m).
    Surroundings(const ChVector3d& sun, double radius, double step) : m_sun(sun), m_radius(radius), m_step(step) {}

    void Add(Heights heights) {
        m_highest = std::max(m_highest, heights.GetHighest());
        m_levels.push_back(std::move(heights));
    }

    // Follow a line from one distance to another, or to the end of the terrain. `above_all`, given a step, tells whether
    // nothing from there on matters; `pass` is given a step and the terrain's height there.
    template <class AboveAll, class Pass>
    void Follow(const SunLine& line, double from, double to, AboveAll&& above_all, Pass&& pass) const {
        auto ground_under = [&](double distance) {
            const ChVector3d point = line.from_center * line.up + distance * m_sun;
            return util::lonLatOf(point.x(), point.y(), point.z());
        };
        const double nearest_squared = line.from_center * line.from_center * (1.0 - line.sin_elevation * line.sin_elevation);
        std::size_t level = 0;
        double segment_end = from;
        util::LonLat end = ground_under(segment_end);
        while (segment_end < to) {
            const double segment_start = segment_end, stride = std::max(m_step, segment_start / kStepsPerDistance);
            const util::LonLat start = end;
            segment_end += kStepsPerSegment * stride;
            end = ground_under(segment_end);
            const bool straight = std::abs(end.lon - start.lon) < kStraightDeg;
            for (int i = 0; i < kStepsPerSegment; ++i) {
                Step step;
                step.distance = segment_start + i * stride;
                step.rise = line.from_center * line.sin_elevation + step.distance;
                step.line = std::sqrt(nearest_squared + step.rise * step.rise);
                step.blur = step.distance * kSunRadius + 0.7 * m_step * std::max(line.sin_elevation, kSunRadius);
                if (above_all(step))
                    return;
                const double share = static_cast<double>(i) / kStepsPerSegment;
                const util::LonLat under = straight ? util::LonLat{util::lerp(start.lon, end.lon, share), util::lerp(start.lat, end.lat, share)} : ground_under(step.distance);
                double terrain;
                while (!m_levels[level].Get(under, terrain))
                    if (++level == m_levels.size())
                        return;
                pass(step, terrain);
            }
        }
    }

    // The least height by which a line clears the terrain up to a distance, over the blur there, from -1 for none of the Sun
    // in sight to 1 for all of it. `clearance` is what is known of it.
    double GetClearance(const SunLine& line, double to, double clearance) const {
        Follow(
            line, m_step, to,
            [&](const Step& step) { return clearance <= -1.0 || (step.rise > 0 && step.line - m_radius - m_highest > clearance * step.blur); },
            [&](const Step& step, double terrain) { clearance = std::min(clearance, (step.line - m_radius - terrain) / step.blur); });
        return std::max(clearance, -1.0);
    }

    // How much higher (m) than the start of a line a point there must be for the clearance over the terrain past a distance
    // to be -1, 0 and 1.
    std::array<double, 3> GetNeededRises(const SunLine& line, double from) const {
        constexpr double none = -1e9;
        std::array<double, 3> needed{none, none, none};
        auto needed_over = [&](const Step& step, double terrain, int k) {
            const double line_rise = (line.from_center + step.distance * line.sin_elevation) / step.line;  // for a rise of its start
            return (m_radius + terrain + (k - 1) * step.blur - step.line) / line_rise;
        };
        Follow(
            line, from, std::numeric_limits<double>::infinity(),
            [&](const Step& step) {
                return step.rise > 0 && needed_over(step, m_highest, 0) <= needed[0] && needed_over(step, m_highest, 1) <= needed[1] &&
                       needed_over(step, m_highest, 2) <= needed[2];
            },
            [&](const Step& step, double terrain) {
                for (int k = 0; k < 3; ++k)
                    needed[k] = std::max(needed[k], needed_over(step, terrain, k));
            });
        return needed;
    }

  private:
    ChVector3d m_sun;
    double m_radius, m_step;
    std::vector<Heights> m_levels;  // from the tile outward
    double m_highest = -std::numeric_limits<double>::infinity();
};

}  // namespace

std::vector<float> ChTileSunlight::GetShares(const ChGeoGrid& grid, const std::vector<double>& heights, const ChVector3d& to_sun) const {
    const double radius = m_surface->GetBody().GetRadius();
    const int size = grid.n - 2;
    std::vector<float> shares(static_cast<std::size_t>(size) * size, 0.0f);

    // Axes turned so that longitudes count from the middle of the grid
    const double middle_lon = grid.lon0 + 0.5 * (grid.n - 1) * grid.step_lon;
    const util::EnuFrame middle = util::enuAt(middle_lon, 0.0);
    const ChVector3d sun(Vdot(to_sun, middle.up), Vdot(to_sun, middle.east), to_sun.z());
    auto line_from = [&](double column, double row, double height) {
        const double lat = std::clamp(grid.lat0 + row * grid.step_lat, -90.0, 90.0);
        const ChVector3d up = util::dirFromLonLat(grid.lon0 + column * grid.step_lon - middle_lon, lat);
        return SunLine{up, radius + height, Vdot(up, sun)};
    };

    // The lowest Sun over ground that a mountain top could see it from
    const double darkest = -std::sqrt(2.0 * kHighestRelief / radius);
    std::vector<SunLine> lines;
    lines.reserve(shares.size());
    double lowest_sun = 2.0;
    for (int row = 1; row <= size; ++row) {
        for (int column = 1; column <= size; ++column) {
            lines.push_back(line_from(column, row, heights[static_cast<std::size_t>(row) * grid.n + column]));
            if (lines.back().sin_elevation > darkest)
                lowest_sun = std::min(lowest_sun, lines.back().sin_elevation);
        }
    }
    if (lowest_sun > 1.0)
        return shares;

    const double step = util::deg2rad(grid.step_lat) * radius;
    Surroundings surroundings(sun, radius, step);
    surroundings.Add(Heights(grid, heights));
    const double half_height = 0.5 * size * step;
    const double reach = std::min(DistanceToHeight(kHighestRelief, lowest_sun, radius), radius);
    for (double scale = 2.0; (scale / 2.0 - 1.0) * half_height < reach; scale *= 2.0) {
        const ChGeoGrid wider = GridAround(grid, scale);
        std::vector<double> values;
        m_surface->GetStaticElevationGrid(wider, values);
        surroundings.Add(Heights(wider, std::move(values)));
    }

    // Far terrain shades neighboring samples alike: how high the ground must be to see the Sun over it is found at a few
    // points, and interpolated
    const double cell = static_cast<double>(size) / kFarCells, far = kFarDistanceCells * cell * step;
    const double middle_height = heights[heights.size() / 2];
    std::vector<std::array<double, 3>> needed_rises;
    needed_rises.reserve((kFarCells + 1) * (kFarCells + 1));
    for (int row = 0; row <= kFarCells; ++row)
        for (int column = 0; column <= kFarCells; ++column)
            needed_rises.push_back(surroundings.GetNeededRises(line_from(0.5 + column * cell, 0.5 + row * cell, middle_height), far));
    auto far_clearance = [&](int column, int row, double height) {
        const double x = (column + 0.5) / cell, y = (row + 0.5) / cell;
        const int i = static_cast<int>(x), j = static_cast<int>(y);
        const std::array<double, 3>* corner = &needed_rises[static_cast<std::size_t>(j) * (kFarCells + 1) + i];
        std::array<double, 3> needed;
        for (int k = 0; k < 3; ++k)
            needed[k] = util::lerp(util::lerp(corner[0][k], corner[1][k], x - i), util::lerp(corner[kFarCells + 1][k], corner[kFarCells + 2][k], x - i), y - j);
        const double rise = height - middle_height;
        if (rise >= needed[2])
            return 1.0;
        if (rise >= needed[1])
            return (rise - needed[1]) / (needed[2] - needed[1]);
        return std::max((rise - needed[1]) / (needed[1] - needed[0]), -1.0);
    };

    for (int row = 0; row < size; ++row) {
        for (int column = 0; column < size; ++column) {
            const std::size_t k = static_cast<std::size_t>(row) * size + column;
            const SunLine& line = lines[k];
            if (line.sin_elevation > darkest)
                shares[k] = static_cast<float>(0.5 * (surroundings.GetClearance(line, far, far_clearance(column, row, line.from_center - radius)) + 1.0));
        }
    }
    return shares;
}

}  // namespace planet
}  // namespace chrono
