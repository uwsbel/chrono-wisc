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
#include <map>
#include <mutex>
#include <tuple>
#include <utility>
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
// The lines from a block of samples have their ground interpolated from the block's corners, where the longitudes under
// all of them span less than this.
constexpr double kBlockDeg = 1.0;
// Samples per side of the grids around the first one, each covering twice as much as the one before.
constexpr int kAroundSamples = 65;
// The same for grids that several tiles share, which reach a quarter further: as far apart as the others.
constexpr int kSharedSamples = 81;
// Cells per side of the lattice that the shadows of far terrain are found on. Terrain is far from this many cells on.
constexpr int kFarCells = 16, kFarDistanceCells = 4;
// Samples per side of the blocks that share a bound on the terrain near them.
constexpr int kBlockSamples = 8;
// Grids of far heights that are kept: at least so many of those used last, and up to twice that, at 52 kB each.
constexpr std::size_t kKeptGrids = 512;
// The top of a shadow is told no farther than this above or below the ground (m).
constexpr double kTallestShadow = 1000.0;

// A rectangle of longitude and latitude (degrees).
struct Box {
    double west = 1e300, east = -1e300, south = 1e300, north = -1e300;

    void Include(const util::LonLat& point) {
        west = std::min(west, point.lon), east = std::max(east, point.lon);
        south = std::min(south, point.lat), north = std::max(north, point.lat);
    }
};

// Heights over a rectangle of longitude and latitude. Longitudes are counted from its middle.
struct Heights {
    ChGeoGrid grid;
    std::vector<double> values;
    double highest;
    double columns_per_deg, rows_per_deg;

    Heights(const ChGeoGrid& grid_, std::vector<double> values_)
        : grid(grid_), values(std::move(values_)), highest(*std::max_element(values.begin(), values.end())), columns_per_deg(1.0 / grid.step_lon), rows_per_deg(1.0 / grid.step_lat) {}

    double GetMiddleLon() const { return grid.lon0 + 0.5 * (grid.nx - 1) * grid.step_lon; }

    // Interpolate the height at a point, unless it is outside.
    bool Get(const util::LonLat& point, double& height) const {
        const double column = 0.5 * (grid.nx - 1) + point.lon * columns_per_deg, row = (point.lat - grid.lat0) * rows_per_deg;
        if (!(column >= 0 && row >= 0 && column <= grid.nx - 1 && row <= grid.ny - 1))
            return false;
        const int i = std::min(static_cast<int>(column), grid.nx - 2), j = std::min(static_cast<int>(row), grid.ny - 2);
        const double* corner = &values[static_cast<std::size_t>(j) * grid.nx + i];
        const double south = util::lerp(corner[0], corner[1], column - i), north = util::lerp(corner[grid.nx], corner[grid.nx + 1], column - i);
        height = util::lerp(south, north, row - j);
        return true;
    }

    // Raise `bound` to the highest sample that a height in a box is interpolated from. Returns whether the grid holds all of it.
    bool RaiseToHighest(const Box& box, double& bound) const {
        const double west = 0.5 * (grid.nx - 1) + box.west / grid.step_lon, east = 0.5 * (grid.nx - 1) + box.east / grid.step_lon;
        const double south = (box.south - grid.lat0) / grid.step_lat, north = (box.north - grid.lat0) / grid.step_lat;
        auto column = [this](double x) { return static_cast<int>(std::clamp(x, 0.0, grid.nx - 1.0)); };
        auto row = [this](double y) { return static_cast<int>(std::clamp(y, 0.0, grid.ny - 1.0)); };
        const int i0 = column(std::floor(west)), i1 = column(std::ceil(east)), j1 = row(std::ceil(north));
        for (int j = row(std::floor(south)); j <= j1; ++j)
            for (int i = i0; i <= i1; ++i)
                bound = std::max(bound, values[static_cast<std::size_t>(j) * grid.nx + i]);
        return west >= 0 && east <= grid.nx - 1 && south >= 0 && north <= grid.ny - 1;
    }
};

// A grid about the center of another that reaches `scale` times as far north and south, and at least as far on the ground
// to the east and west: all the way round if it reaches a pole. It has so many samples per side.
ChGeoGrid GridAround(const ChGeoGrid& grid, double scale, int samples) {
    const double half_columns = 0.5 * (grid.nx - 1), half_rows = 0.5 * (grid.ny - 1);
    const double lon = grid.lon0 + half_columns * grid.step_lon, lat = grid.lat0 + half_rows * grid.step_lat;
    const double half_height = scale * half_rows * grid.step_lat;
    const double south = std::max(lat - half_height, -90.0), north = std::min(lat + half_height, 90.0);
    const double cos_lat = util::cosLatClamped(std::max(std::abs(south), std::abs(north)));
    const double half_width = std::min(std::max(scale * half_columns * grid.step_lon, half_height / cos_lat), 180.0);
    const double step_lon = 2.0 * half_width / (samples - 1), step_lat = (north - south) / (samples - 1);
    return {lon - half_width, south, step_lon, step_lat, samples, samples, step_lat};
}

// The same for far heights, but moved and widened to serve all grids nearby: about the middle of a square that holds the
// grid's middle, of a lattice with squares `scale` / 4 times as large as the grid, and reaching half a square further.
ChGeoGrid SharedGridAround(const ChGeoGrid& grid, double scale) {
    const double width = 0.25 * scale * (grid.nx - 2) * grid.step_lon, height = 0.25 * scale * (grid.ny - 2) * grid.step_lat;
    const double lon = grid.lon0 + 0.5 * (grid.nx - 1) * grid.step_lon, lat = grid.lat0 + 0.5 * (grid.ny - 1) * grid.step_lat;
    const ChGeoGrid square{std::floor((lon + 180.0) / width) * width - 180.0, std::floor((lat + 90.0) / height) * height - 90.0, width, height, 2, 2, height};
    return GridAround(square, 5.0, kSharedSamples);
}

// The distance along a line that rises from the ground at an angle of the given sine, at which it is `height` above a
// sphere. A line that falls first passes below the sphere.
double DistanceToHeight(double height, double sin_elevation, double radius) {
    return radius * (std::sqrt(sin_elevation * sin_elevation + 2.0 * height / radius) - sin_elevation);
}

// The line from a point to the center of the Sun.
struct SunLine {
    util::LonLat ground;   // under the point
    ChVector3d up;         // at the point
    double from_center;    // of the body, to the point
    double sin_elevation;  // of the Sun
};

// The ground under a line as far as a distance: where it is halfway there and at the end, from the line's start (degrees),
// and a curve through the three for the distances between.
struct Track {
    util::LonLat halfway, end;
    double length, per_length;

    util::LonLat GetGroundUnder(const SunLine& line, double distance) const {
        const double share = distance * per_length;
        auto curve = [share](double halfway, double end) { return share * (4.0 * halfway - end + share * (2.0 * end - 4.0 * halfway)); };
        return {line.ground.lon + curve(halfway.lon, end.lon), line.ground.lat + curve(halfway.lat, end.lat)};
    }
};

// The tracks of the lines from the corners of a block of samples: south-west, south-east, north-west, north-east.
using CornerTracks = std::array<Track, 4>;

// The track of a line from within a block, a share of the way east and north across it.
Track Interpolate(const CornerTracks& corners, double east, double north) {
    auto between = [&](const util::LonLat& sw, const util::LonLat& se, const util::LonLat& nw, const util::LonLat& ne) {
        return util::LonLat{util::lerp(util::lerp(sw.lon, se.lon, east), util::lerp(nw.lon, ne.lon, east), north),
                            util::lerp(util::lerp(sw.lat, se.lat, east), util::lerp(nw.lat, ne.lat, east), north)};
    };
    return {between(corners[0].halfway, corners[1].halfway, corners[2].halfway, corners[3].halfway), between(corners[0].end, corners[1].end, corners[2].end, corners[3].end),
            corners[0].length, corners[0].per_length};
}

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

    // Add heights that reach further than those before. `east` is their middle's longitude from the tile's.
    void Add(std::shared_ptr<const Heights> heights, double east) {
        m_highest = std::max(m_highest, heights->highest);
        m_levels.push_back({std::move(heights), east});
    }

    // The point under a line at a distance.
    util::LonLat GetGroundUnder(const SunLine& line, double distance) const {
        const ChVector3d point = line.from_center * line.up + distance * m_sun;
        return util::lonLatOf(point.x(), point.y(), point.z());
    }

    // The track of a line as far as it is followed to a distance.
    Track GetTrack(const SunLine& line, double to) const {
        const double length = to + kStepsPerSegment * GetStride(to);  // a line is followed to the end of a segment
        const util::LonLat halfway = GetGroundUnder(line, 0.5 * length), end = GetGroundUnder(line, length);
        return {{halfway.lon - line.ground.lon, halfway.lat - line.ground.lat}, {end.lon - line.ground.lon, end.lat - line.ground.lat}, length, 1.0 / length};
    }

    // The ground under the lines from a block of samples, given by those from its corners and their tracks.
    static Box GetGroundUnder(const std::array<const SunLine*, 4>& corners, const CornerTracks& tracks) {
        Box box;
        for (std::size_t k = 0; k < corners.size(); ++k)
            for (double distance : {0.0, 0.5 * tracks[k].length, tracks[k].length})
                box.Include(tracks[k].GetGroundUnder(*corners[k], distance));
        return box;
    }

    // No less than the highest terrain over a box of ground that lines pass. It tells much sooner than the highest
    // terrain of all that a line is clear.
    double GetHighestUnder(Box box) const {
        if (box.east - box.west > kStraightDeg)
            return m_highest;
        // A sample more on every side, for the lines bend
        const ChGeoGrid& grid = m_levels.front().heights->grid;
        box = {box.west - grid.step_lon, box.east + grid.step_lon, box.south - grid.step_lat, box.north + grid.step_lat};
        double highest = -std::numeric_limits<double>::infinity();
        for (const Level& level : m_levels) {
            const Box from_middle{box.west - level.east, box.east - level.east, box.south, box.north};
            if (level.heights->RaiseToHighest(from_middle, highest))
                return highest;
        }
        return m_highest;
    }

    // Follow a line from one distance to another, or to the end of the terrain. `above_all`, given a step, tells whether
    // nothing from there on matters; `pass` is given a step and the terrain's height there. The ground under the line is
    // that of its `track`, as far as that goes. Without one it is found at the ends of segments of a few steps.
    template <class AboveAll, class Pass>
    void Follow(const SunLine& line, double from, double to, const Track* track, AboveAll&& above_all, Pass&& pass) const {
        const double nearest_squared = line.from_center * line.from_center * (1.0 - line.sin_elevation * line.sin_elevation);
        std::size_t level = 0;
        double segment_end = from;
        util::LonLat start, end;
        bool straight = false;
        while (segment_end < to) {
            const double segment_start = segment_end, stride = GetStride(segment_start);
            segment_end += kStepsPerSegment * stride;
            for (int i = 0; i < kStepsPerSegment; ++i) {
                Step step;
                step.distance = segment_start + i * stride;
                step.rise = line.from_center * line.sin_elevation + step.distance;
                step.line = std::sqrt(nearest_squared + step.rise * step.rise);
                step.blur = step.distance * kSunRadius + 0.7 * m_step * std::max(line.sin_elevation, kSunRadius);
                if (above_all(step))
                    return;
                if (i == 0 && !track) {  // the ends of the segment, now that it is followed
                    start = segment_start == from ? GetGroundUnder(line, from) : end;
                    end = GetGroundUnder(line, segment_end);
                    straight = std::abs(end.lon - start.lon) < kStraightDeg;
                }
                const double share = static_cast<double>(i) / kStepsPerSegment;
                const util::LonLat under = track      ? track->GetGroundUnder(line, step.distance)
                                           : straight ? util::LonLat{util::lerp(start.lon, end.lon, share), util::lerp(start.lat, end.lat, share)}
                                                      : GetGroundUnder(line, step.distance);
                double terrain;
                while (!m_levels[level].Get(under, terrain))
                    if (++level == m_levels.size())
                        return;
                pass(step, terrain);
            }
        }
    }

    // The least height by which a line clears the terrain up to a distance, over the blur there, from -1 for none of the Sun
    // in sight to 1 for all of it. `clearance` is what is known of it, and `highest` no less than any terrain on the way.
    double GetClearance(const SunLine& line, double to, const Track* track, double clearance, double highest) const {
        Follow(
            line, m_step, to, track,
            [&](const Step& step) { return clearance <= -1.0 || (step.rise > 0 && step.line - m_radius - highest > clearance * step.blur); },
            [&](const Step& step, double terrain) {
                const double over = step.line - m_radius - terrain;
                if (over < clearance * step.blur)
                    clearance = over / step.blur;
            });
        return std::max(clearance, -1.0);
    }

    // The spacing of the tile's samples (m): where a line is first over other ground than its own.
    double GetStep() const { return m_step; }

    // The highest terrain of all.
    double GetHighest() const { return m_highest; }

    // How much higher (m) than the start of a line a point there must be for the clearance over the terrain between two
    // distances to be -1, 0 and 1. `highest` is no less than any terrain on the way, and `track` as for Follow.
    std::array<double, 3> GetNeededRises(const SunLine& line, double from, double to, const Track* track, double highest) const {
        constexpr double none = -1e9;
        std::array<double, 3> needed{none, none, none};
        // The rises of the start that put the line at a step as high as terrain there, and higher by the blur
        struct Needed {
            double level, blur;
        };
        auto needed_over = [&](const Step& step, double terrain) {
            const double start_rise = step.line / (line.from_center + step.distance * line.sin_elevation);  // for a rise of the line there
            return Needed{(m_radius + terrain - step.line) * start_rise, step.blur * start_rise};
        };
        Follow(
            line, from, to, track,
            [&](const Step& step) {
                const Needed over_all = needed_over(step, highest);
                return step.rise > 0 && over_all.level - over_all.blur <= needed[0] && over_all.level <= needed[1] && over_all.level + over_all.blur <= needed[2];
            },
            [&](const Step& step, double terrain) {
                const Needed over = needed_over(step, terrain);
                needed = {std::max(needed[0], over.level - over.blur), std::max(needed[1], over.level), std::max(needed[2], over.level + over.blur)};
            });
        return needed;
    }

  private:
    struct Level {
        std::shared_ptr<const Heights> heights;
        double east;  // longitude of their middle, from the tile's

        bool Get(const util::LonLat& point, double& height) const {
            double lon = point.lon - east;
            lon = lon > 180.0 ? lon - 360.0 : lon < -180.0 ? lon + 360.0 : lon;
            return heights->Get({lon, point.lat}, height);
        }
    };

    // The length of the steps from a distance on.
    double GetStride(double distance) const { return std::max(m_step, distance / kStepsPerDistance); }

    ChVector3d m_sun;
    double m_radius, m_step;
    std::vector<Level> m_levels;  // from the tile outward
    double m_highest = -std::numeric_limits<double>::infinity();
};

// What decides how much of the Sun a sample sees.
struct SampleView {
    const Surroundings& surroundings;
    const SunLine& line;
    const Track* track;                // of the line over the terrain nearby, if it is interpolated
    double nearby;                     // the distance up to which terrain is nearby (m)
    double highest;                    // no less than any of that terrain under the line
    std::array<double, 3> far_needed;  // the rises of the sample for a clearance of -1, 0 and 1 over the terrain past it
};

// The clearance of a point over terrain, given how much higher it must be for one of -1, 0 and 1.
double ToClearance(const std::array<double, 3>& needed) {
    if (needed[2] <= 0)
        return 1.0;
    if (needed[1] <= 0)
        return -needed[1] / (needed[2] - needed[1]);
    return std::max(-needed[1] / (needed[1] - needed[0]), -1.0);
}

// Samples of heights past those whose share of the Sun is wanted, on each side: one, for the terrain between it and the
// outermost of them, and toward the Sun as many as that terrain is wanted as fine for.
struct Margins {
    int west = 1, east = 1, south = 1, north = 1;
};

Margins GetMargins(const ChGeoGrid& samples, const ChVector3d& to_sun) {
    const double lat = std::clamp(samples.lat0 + 0.5 * (samples.ny - 1) * samples.step_lat, -90.0, 90.0);
    const util::EnuFrame middle = util::enuAt(samples.lon0 + 0.5 * (samples.nx - 1) * samples.step_lon, lat);
    const double east = Vdot(to_sun, middle.east), north = Vdot(to_sun, middle.north), along = std::max(std::hypot(east, north), 1e-9);
    Margins margins;
    (east > 0 ? margins.east : margins.west) += static_cast<int>(std::ceil(ChTileSunlight::kSunwardSamples * std::abs(east) / along));
    (north > 0 ? margins.north : margins.south) += static_cast<int>(std::ceil(ChTileSunlight::kSunwardSamples * std::abs(north) / along));
    return margins;
}

// A grid with so many samples more on each side.
ChGeoGrid Widen(const ChGeoGrid& grid, const Margins& margins) {
    const int columns = grid.nx + margins.west + margins.east, rows = grid.ny + margins.south + margins.north;
    return {grid.GetLon(-margins.west), grid.GetLat(-margins.south), grid.step_lon, grid.step_lat, columns, rows, grid.spacing};
}

}  // namespace

// Far heights by their grid. Keeps those used last.
class ChTileSunlight::SharedHeights {
  public:
    std::shared_ptr<const Heights> Get(const ChPlanetSurface& surface, const ChGeoGrid& grid) {
        const Key key{grid.lon0, grid.lat0, grid.step_lon, grid.step_lat};
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (auto known = Find(key))
                return known;
        }
        // Sampled outside the lock: now and then two threads sample the same
        std::vector<double> values;
        surface.GetStaticElevationGrid(grid, values);
        auto heights = std::make_shared<const Heights>(grid, std::move(values));
        std::lock_guard<std::mutex> lock(m_mutex);
        Keep(key, heights);
        return heights;
    }

  private:
    using Key = std::tuple<double, double, double, double>;

    std::shared_ptr<const Heights> Find(const Key& key) {
        const auto recent = m_recent.find(key);
        if (recent != m_recent.end())
            return recent->second;
        const auto older = m_older.find(key);
        if (older == m_older.end())
            return nullptr;
        const auto heights = older->second;
        Keep(key, heights);
        return heights;
    }

    void Keep(const Key& key, std::shared_ptr<const Heights> heights) {
        if (m_recent.size() >= kKeptGrids)
            m_older = std::exchange(m_recent, {});  // and those not used since the last time go
        m_recent[key] = std::move(heights);
    }

    std::mutex m_mutex;
    std::map<Key, std::shared_ptr<const Heights>> m_recent, m_older;
};

ChTileSunlight::ChTileSunlight(std::shared_ptr<const ChPlanetSurface> surface) : m_surface(std::move(surface)), m_shared(std::make_unique<SharedHeights>()) {}

ChTileSunlight::~ChTileSunlight() = default;

ChGeoGrid ChTileSunlight::GetHeightGrid(const ChGeoGrid& samples, const ChVector3d& to_sun) {
    return Widen(samples, GetMargins(samples, to_sun));
}

std::vector<float> ChTileSunlight::GetShares(const ChGeoGrid& samples, const std::vector<double>& heights, const ChVector3d& to_sun) const {
    std::vector<float> shares(static_cast<std::size_t>(samples.nx) * samples.nx, 0.0f);
    VisitSamples(samples, heights, to_sun, [&shares](std::size_t index, const SampleView& view) {
        const double clearance = view.surroundings.GetClearance(view.line, view.nearby, view.track, ToClearance(view.far_needed), view.highest);
        shares[index] = static_cast<float>(0.5 * (clearance + 1.0));
    });
    return shares;
}

std::vector<ChTileSunlight::ShadowTop> ChTileSunlight::GetShadowTops(const ChGeoGrid& samples, const std::vector<double>& heights, const ChVector3d& to_sun) const {
    const ShadowTop night{static_cast<float>(kTallestShadow), 1.0f};
    std::vector<ShadowTop> tops(static_cast<std::size_t>(samples.nx) * samples.nx, night);
    VisitSamples(samples, heights, to_sun, [&tops](std::size_t index, const SampleView& view) {
        // Unlike a share, a top is wanted however far it is from the ground: the terrain nearby is followed all the way
        const std::array<double, 3> near_needed = view.surroundings.GetNeededRises(view.line, view.surroundings.GetStep(), view.nearby, view.track, view.highest);
        const double half = std::max(near_needed[1], view.far_needed[1]), all = std::max(near_needed[2], view.far_needed[2]);
        const double height = std::clamp(half, -kTallestShadow, kTallestShadow);
        tops[index] = {static_cast<float>(height), static_cast<float>(std::max(std::min(all, kTallestShadow) - height, 0.0))};
    });
    return tops;
}

template <class Visit>
void ChTileSunlight::VisitSamples(const ChGeoGrid& samples, const std::vector<double>& heights, const ChVector3d& to_sun, Visit&& visit) const {
    const double radius = m_surface->GetBody().GetRadius();
    const int size = samples.nx;
    const Margins margins = GetMargins(samples, to_sun);
    const ChGeoGrid grid = Widen(samples, margins);

    // Axes turned so that longitudes count from the middle of the heights. Columns and rows are theirs
    const double middle_lon = grid.lon0 + 0.5 * (grid.nx - 1) * grid.step_lon;
    const util::EnuFrame middle = util::enuAt(middle_lon, 0.0);
    const ChVector3d sun(Vdot(to_sun, middle.up), Vdot(to_sun, middle.east), to_sun.z());
    auto line_from = [&](double column, double row, double height) {
        const double lat = std::clamp(grid.lat0 + row * grid.step_lat, -90.0, 90.0);
        const double lon = grid.lon0 + column * grid.step_lon - middle_lon;
        const ChVector3d up = util::dirFromLonLat(lon, lat);
        return SunLine{{lon, lat}, up, radius + height, Vdot(up, sun)};
    };

    // The lowest Sun over ground that a mountain top could see it from
    const double darkest = -std::sqrt(2.0 * kHighestRelief / radius);
    std::vector<SunLine> lines;
    lines.reserve(static_cast<std::size_t>(size) * size);
    double lowest_sun = 2.0;
    for (int row = margins.south; row < margins.south + size; ++row) {
        for (int column = margins.west; column < margins.west + size; ++column) {
            lines.push_back(line_from(column, row, heights[static_cast<std::size_t>(row) * grid.nx + column]));
            if (lines.back().sin_elevation > darkest)
                lowest_sun = std::min(lowest_sun, lines.back().sin_elevation);
        }
    }
    if (lowest_sun > 1.0)
        return;

    const double step = util::deg2rad(grid.step_lat) * radius;
    Surroundings surroundings(sun, radius, step);
    surroundings.Add(std::make_shared<const Heights>(grid, heights), 0.0);
    // The heights further out are about the samples, the same whichever way the Sun is
    const ChGeoGrid ringed = Widen(samples, Margins());
    const double half_height = 0.5 * size * step;
    const double reach = std::min(DistanceToHeight(kHighestRelief, lowest_sun, radius), radius);
    for (double scale = 2.0; (scale / 2.0 - 1.0) * half_height < reach; scale *= 2.0) {
        std::shared_ptr<const Heights> around;
        if (scale == 2.0) {
            const ChGeoGrid wider = GridAround(ringed, scale, kAroundSamples);
            std::vector<double> values;
            m_surface->GetStaticElevationGrid(wider, values);
            around = std::make_shared<const Heights>(wider, std::move(values));
        } else {  // the same for many tiles
            around = m_shared->Get(*m_surface, SharedGridAround(ringed, scale));
        }
        surroundings.Add(around, around->GetMiddleLon() - middle_lon);
    }

    // Far terrain shades neighboring samples alike: how high the ground must be to see the Sun over it is found at a few
    // points, at one height, and interpolated
    const double cell = static_cast<double>(size) / kFarCells, far = kFarDistanceCells * cell * step;
    const double middle_height = heights[heights.size() / 2];
    std::vector<std::array<double, 3>> needed_rises;
    needed_rises.reserve((kFarCells + 1) * (kFarCells + 1));
    for (int row = 0; row <= kFarCells; ++row) {
        for (int column = 0; column <= kFarCells; ++column) {
            const SunLine line = line_from(margins.west - 0.5 + column * cell, margins.south - 0.5 + row * cell, middle_height);
            needed_rises.push_back(surroundings.GetNeededRises(line, far, std::numeric_limits<double>::infinity(), nullptr, surroundings.GetHighest()));
        }
    }
    // The same for a sample, from its own height
    auto far_needed = [&](int column, int row, double height) {
        const double x = (column + 0.5) / cell, y = (row + 0.5) / cell;
        const int i = static_cast<int>(x), j = static_cast<int>(y);
        const std::array<double, 3>* corner = &needed_rises[static_cast<std::size_t>(j) * (kFarCells + 1) + i];
        std::array<double, 3> needed;
        for (int k = 0; k < 3; ++k) {
            const double from_middle = util::lerp(util::lerp(corner[0][k], corner[1][k], x - i), util::lerp(corner[kFarCells + 1][k], corner[kFarCells + 2][k], x - i), y - j);
            needed[k] = from_middle - (height - middle_height);
        }
        return needed;
    };

    for (int south = 0; south < size; south += kBlockSamples) {
        for (int west = 0; west < size; west += kBlockSamples) {
            const int north = std::min(south + kBlockSamples, size) - 1, east = std::min(west + kBlockSamples, size) - 1;
            auto line_at = [&](int column, int row) { return &lines[static_cast<std::size_t>(row) * size + column]; };
            const std::array<const SunLine*, 4> corners{line_at(west, south), line_at(east, south), line_at(west, north), line_at(east, north)};
            CornerTracks tracks;
            std::transform(corners.begin(), corners.end(), tracks.begin(), [&](const SunLine* line) { return surroundings.GetTrack(*line, far); });
            const Box ground = Surroundings::GetGroundUnder(corners, tracks);
            const double highest = surroundings.GetHighestUnder(ground);
            const bool interpolated = ground.east - ground.west < kBlockDeg;
            for (int row = south; row <= north; ++row) {
                for (int column = west; column <= east; ++column) {
                    const SunLine& line = *line_at(column, row);
                    if (line.sin_elevation <= darkest)
                        continue;
                    const Track track = Interpolate(tracks, static_cast<double>(column - west) / std::max(east - west, 1), static_cast<double>(row - south) / std::max(north - south, 1));
                    visit(static_cast<std::size_t>(row) * size + column,
                          SampleView{surroundings, line, interpolated ? &track : nullptr, far, highest, far_needed(column, row, line.from_center - radius)});
                }
            }
        }
    }
}

}  // namespace planet
}  // namespace chrono
