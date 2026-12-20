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
#include <stdexcept>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/FieldGrid.h"
#include "chrono_planet/procedural/GradientNoise.h"
#include "chrono_planet/procedural/SphereLattice.h"

namespace chrono {
namespace planet {

namespace {

constexpr double kCellDiameters = 3.0;  // size of the cells rocks are scattered in, in diameters of the class
constexpr int kLevels = 9;              // values k takes where it varies, evenly spaced in log k
constexpr double kMaxCoverage = 0.5;    // k past which the model's rocks would overlap
constexpr double kPatchContrast = 1.86; // stretches the noise that k follows, so that its extremes are reached
constexpr double kMaxTilt = 0.6;        // rad
// The mound a rock sits in: its radius and height, in rock radii, and its greatest height (m)
constexpr double kMoundRadius = 1.45, kMoundRise = 0.12, kMaxMoundRise = 0.30;

// Rocks per square meter with diameters from d0 to d1 (m): the integral, by Simpson's rule, of the model's cover over a rock's area.
double CountPerSquareMeter(double k, double q, double d0, double d1) {
    auto density = [&](double d) { return 4.0 * k * q / CH_PI * std::exp(-q * d) / (d * d); };
    constexpr int kSteps = 64;
    const double step = (d1 - d0) / kSteps;
    double sum = density(d0) + density(d1);
    for (int i = 1; i < kSteps; ++i)
        sum += density(d0 + i * step) * (i % 2 ? 4.0 : 2.0);
    return sum * step / 3.0;
}

// The same for a power law N(D) = C D^exponent, where rocks from `smallest` to `largest` (m) cover a share k of the ground.
double PowerLawCountPerSquareMeter(double k, double exponent, double smallest, double largest, double d0, double d1) {
    const double e = exponent + 2.0;  // of the area under the rocks larger than D
    const double area = std::abs(e) < 1e-6 ? std::log(largest / smallest) : (std::pow(largest, e) - std::pow(smallest, e)) / e;
    const double c = 4.0 * k / (CH_PI * -exponent * area);
    return c * (std::pow(d0, exponent) - std::pow(d1, exponent));
}

}  // namespace

struct ChRockLayer::SizeClass {
    field::SphereLattice lattice;   // the cells
    double min_diameter, max_diameter;
    std::vector<double> densities;  // probability that a cell holds a rock, for each level of k
};

ChRockLayer::ChRockLayer(const ChPlanetBody& body, const Params& params) : m_params(params), m_radius(body.GetRadius()), m_longest(0.5), m_slabs(0) {
    if (!(params.coverage >= 0 && params.coverage < kMaxCoverage) || !(params.coverage_spread >= 1) || !(params.patch_size > 0))
        throw std::invalid_argument("ChRockLayer: coverage must lie in [0, 0.5), coverage_spread be at least 1 and patch_size positive");
    if (!(params.exponent <= 0) || !(params.slab_share <= 1) || !(params.min_bury >= 0 && params.min_bury <= params.max_bury && params.max_bury <= 0.5))
        throw std::invalid_argument("ChRockLayer: exponent must not be positive, slab_share be at most 1, and 0 <= min_bury <= max_bury <= 0.5");
    for (int slabs = 1; slabs >= 0; --slabs)
        for (int id = 0; id < ChRockShape::kNumShapes; ++id) {
            if (ChRockShape::IsSlab(id) == (slabs == 1))
                m_shapes.push_back(id);
            if (params.diameter_is_width)
                m_longest = std::max(m_longest, 1.0 / ChRockShape::Get(id).GetWidth());
            m_slabs += slabs == 1 && ChRockShape::IsSlab(id);
        }
    const auto& edges = params.bin_edges_m;
    for (size_t i = 0; i + 1 < edges.size() && params.coverage > 0; ++i) {
        if (!(edges[i] > 0 && edges[i] < edges[i + 1]))
            throw std::invalid_argument("ChRockLayer: bin_edges_m must be positive and strictly increasing");
        const double cell = edges[i + 1] * kCellDiameters;
        SizeClass info{field::SphereLattice(cell / m_radius), edges[i], edges[i + 1], {}};
        const int levels = params.coverage_spread > 1 ? kLevels : 1;
        for (int level = 0; level < levels; ++level) {
            const double factor = levels == 1 ? 1.0 : std::pow(params.coverage_spread, 2.0 * level / (levels - 1) - 1.0);
            const double k = std::min(kMaxCoverage, params.coverage * factor);
            const double count = params.exponent < 0 ? PowerLawCountPerSquareMeter(k, params.exponent, edges.front(), edges.back(), edges[i], edges[i + 1])
                                                     : CountPerSquareMeter(k, params.qa + params.qb / k, edges[i], edges[i + 1]);
            info.densities.push_back(std::min(1.0, count * cell * cell));
        }
        m_classes.push_back(std::move(info));
    }
}

ChRockLayer::~ChRockLayer() = default;

double ChRockLayer::GetMaxRadius() const {
    return m_classes.empty() ? 0.0 : m_longest * m_classes.back().max_diameter;
}

// The level of k in a direction, from noise on the sphere.
size_t ChRockLayer::GetCoverageLevel(const ChVector3d& direction) const {
    const ChVector3d p = direction * (m_radius / m_params.patch_size);
    double noise = 0.0;
    for (int axis = 0; axis < 3; ++axis)
        field::addGradientNoiseRow(p[axis], 0.0, p[(axis + 1) % 3], {1.0, 0.0}, field::seeded(axis, m_params.seed), 1.0, false, 1, &noise);
    return static_cast<size_t>(std::clamp(0.5 * (kPatchContrast * noise + 1.0) * kLevels, 0.0, kLevels - 1.0));
}

// The rock of a cell, or false if it has none.
bool ChRockLayer::MakeRock(int size_class, int face, int column, int row, ChRockInstance& rock) const {
    const SizeClass& info = m_classes[size_class];
    const int gx = field::SphereLattice::column(face, column);
    auto random = [&](int k) -> double { return field::hash01(gx, row, field::seeded(size_class * 29 + k, m_params.seed)); };
    // Cells are smaller toward a face's edges, so fewer of them hold a rock
    const double draw = random(101) / info.lattice.relativeArea(column + 0.5, row + 0.5);
    if (draw > info.densities.back() ||
        (info.densities.size() > 1 && draw > info.densities[GetCoverageLevel(info.lattice.direction(face, column + 0.5, row + 0.5))]))
        return false;
    rock.id = (static_cast<std::uint64_t>(size_class) << 60) ^ (static_cast<std::uint64_t>(static_cast<std::uint32_t>(gx)) << 30) ^ static_cast<std::uint32_t>(row);
    field::lonLatOfDirection(info.lattice.direction(face, column + random(102), row + random(103)), rock.lon, rock.lat);
    rock.shape_index = static_cast<std::uint16_t>(static_cast<float>(random(114)) * 65535.f);
    if (m_params.slab_share >= 0) {
        const bool slab = m_slabs > 0 && random(115) < m_params.slab_share;
        const int first = slab ? 0 : m_slabs, count = slab ? m_slabs : static_cast<int>(m_shapes.size()) - m_slabs;
        rock.shape_index = static_cast<std::uint16_t>(m_shapes[first + std::min(count - 1, static_cast<int>(random(114) * count))]);
    }
    // The number of rocks larger than D falls off as the power law within a class, or else as 1 / D, which makes their
    // diameters continuous from one class to the next
    const double e = m_params.exponent < 0 ? m_params.exponent : -1.0;
    const double diameter = std::pow(util::lerp(std::pow(info.min_diameter, e), std::pow(info.max_diameter, e), random(104)), 1.0 / e);
    rock.radius = static_cast<float>(diameter * (m_params.diameter_is_width ? 1.0 / ChRockShape::Get(rock.shape_index).GetWidth() : 0.5));
    rock.yaw = static_cast<float>(CH_2PI * random(110));
    rock.tilt = static_cast<float>(kMaxTilt * random(111) * random(111));  // most stand upright
    rock.tilt_azimuth = static_cast<float>(CH_2PI * random(112));
    rock.bury_fraction = static_cast<float>(util::lerp(m_params.min_bury, m_params.max_bury, random(113)));
    return true;
}

std::vector<ChRockInstance> ChRockLayer::Query(double min_lon, double min_lat, double max_lon, double max_lat, double min_radius) const {
    const field::Cap cap = field::capOfBox(min_lon, min_lat, max_lon, max_lat);
    std::vector<ChRockInstance> rocks;
    for (int c = 0; c < static_cast<int>(m_classes.size()); ++c) {
        if (m_longest * m_classes[c].max_diameter < min_radius)
            continue;
        m_classes[c].lattice.forEachCellInCap(cap.center, cap.radius, [&](int face, int column, int row) {
            ChRockInstance rock;
            if (!MakeRock(c, face, column, row, rock) || rock.radius < min_radius)
                return;
            rock.lon = field::nearestTurn(rock.lon, cap.lon);
            if (rock.lon >= min_lon && rock.lon < max_lon && rock.lat >= min_lat && rock.lat < max_lat)
                rocks.push_back(rock);
        });
    }
    return rocks;
}

void ChRockLayer::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const double m_per_deg = util::metersPerDegree(m_radius);
    const auto cosines = field::rowCosines(grid);
    const field::Cap cap = field::capOfGrid(grid);
    for (int c = 0; c < static_cast<int>(m_classes.size()); ++c) {
        const SizeClass& info = m_classes[c];
        const double fade = field::resolutionFade(2.4 * m_longest * info.max_diameter / m_per_deg / grid.spacing);
        if (fade <= 0.0)
            continue;  // larger ones may still show
        info.lattice.forEachCellInCap(cap.center, cap.radius + 1.001 * m_longest * kMoundRadius * info.max_diameter / m_radius, [&](int face, int column, int row) {
            ChRockInstance rock;
            if (!MakeRock(c, face, column, row, rock))
                return;
            const double reach = kMoundRadius * rock.radius, rise = fade * std::min(kMaxMoundRise, kMoundRise * rock.radius);
            const double lon = field::nearestTurn(rock.lon, cap.lon);
            field::scatterDisc(grid, cosines, lon, rock.lat, reach, m_per_deg, [&](int j, int i0, int i1, double north, double m_per_deg_lon) {
                for (int i = i0; i <= i1; ++i) {
                    const double east = (grid.GetLon(i) - lon) * m_per_deg_lon;
                    const double u = 1.0 - (east * east + north * north) / (reach * reach);
                    heights[static_cast<size_t>(j) * grid.nx + i] += rise * u * u;
                }
            });
        });
    }
}

}  // namespace planet
}  // namespace chrono
