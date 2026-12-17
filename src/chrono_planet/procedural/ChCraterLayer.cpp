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
#include "chrono_planet/procedural/ChCraterLayer.h"
#include "chrono_planet/procedural/FieldGrid.h"
#include "chrono_planet/procedural/SphereLattice.h"

namespace chrono {
namespace planet {

namespace {

constexpr double kCellDiameters = 2.5;  // size of the cells craters are scattered in, in diameters of the class
constexpr double kEjectaRadii = 2.0;    // where the ejecta end, in crater radii
constexpr double kRimWidth = 2.2;       // extent of the rim either side of its crest, in half widths
constexpr double kMaxRimHalfWidth = 0.3;
constexpr double kPeakDiameterRatio = 0.22, kPeakHeightRatio = 0.22;  // central peak, to the crater's diameter and depth
constexpr double kSmallest = 0.55;  // diameter of the smallest craters of a class, to that of the largest

// The cosine and sine of an angle. Their product is that of the sum, which gives multiples of an angle without trigonometry.
struct Angle {
    double cosine, sine;
    Angle operator*(const Angle& b) const { return {cosine * b.cosine - sine * b.sine, sine * b.cosine + cosine * b.sine}; }
};

}  // namespace

struct ChCraterLayer::SizeClass {
    field::SphereLattice lattice;  // the cells
    double reach_rad;              // of the largest crater, from its center
    double diameter_km, density;
};

struct ChCraterLayer::Crater {
    double lon, lat;              // center (degrees)
    double radius_km, depth_km, rim_km;
    double reach_km;              // the relief is zero from here
    double age;                   // 0 fresh to 1 subdued
    double flatness;              // of the floor, 0 to 1
    double peak_km, inv_peak_radius;
    double rim_half_width;        // in radii, as the two below
    double outline, streaks;      // strength of the outline's lumps and of the ejecta's rays
    Angle waves[6];               // of the outline (2, 3 and 5 around), then of the rays (5, 7 and 8 around)

    // Relief (km) at an offset from the center. Free of branches, so that a row of samples vectorizes.
    double GetRelief(double east_km, double north_km, double spacing_km) const {
        const double distance = std::sqrt(east_km * east_km + north_km * north_km), inv_distance = 1.0 / std::max(distance, 1e-9);
        const Angle a1{east_km * inv_distance, north_km * inv_distance}, a2 = a1 * a1, a3 = a2 * a1, a5 = a2 * a3, a7 = a2 * a5, a8 = a3 * a5;
        auto wave = [this](int k, const Angle& a) { return waves[k].cosine * a.cosine + waves[k].sine * a.sine; };
        const double inv_radius = 1.0 / (radius_km * (1.0 + outline * (wave(0, a2) + wave(1, a3) + wave(2, a5))));
        const double r = distance * inv_radius;  // from 0 at the center to 1 at the rim

        // The bowl, -1 at its deepest: a parabola, flat-floored in complex craters, and smoothed by age
        constexpr double kWallStart = 0.55;
        const double wall = (r - kWallStart) / (1.0 - kWallStart);
        const double flat_floored = r < kWallStart ? -1.0 : -(1.0 - wall * wall);
        const double fresh = util::lerp(-(1.0 - r * r), flat_floored, flatness);
        const double bowl = r < 1.0 ? util::lerp(fresh * std::abs(fresh), -field::bump(r), age) : 0.0;

        // The rim, wide enough to show at the spacing, and outside it the ejecta with their rays
        const double half_width = std::min(kMaxRimHalfWidth, std::max(rim_half_width, 0.8 * spacing_km * inv_radius));
        const double to_end = kEjectaRadii - r;
        const double ejecta = r > 1.0 ? to_end * to_end * (1.0 - 0.6 * age * (1.0 - to_end)) : 1.0;
        const double rays = 1.0 + streaks * (wave(3, a5) + wave(4, a7) + wave(5, a8)) * std::min(1.0, std::max(0.0, (r - 1.0) * 4.0));
        const double rim = field::bump((r - 1.0) / (kRimWidth * half_width)) * ejecta * rays;

        return depth_km * bowl + rim_km * rim + peak_km * field::bump(r * inv_peak_radius);
    }

    // Over samples i0..i1 of a row. Taken by value: through references they could alias the row, and it would not vectorize.
    static void AddSpan(const Crater crater, const ChGeoGrid grid, int i0, int i1, double north_km, double km_per_deg_lon, double scale, double* row) {
        const double spacing_km = grid.spacing * km_per_deg_lon;
        for (int i = i0; i <= i1; ++i)
            row[i] += scale * crater.GetRelief((grid.GetLon(i) - crater.lon) * km_per_deg_lon, north_km, spacing_km);
    }
};

ChCraterLayer::ChCraterLayer(const ChPlanetBody& body, const Params& params, std::shared_ptr<const ChElevationSampler> data)
    : m_params(params), m_data(std::move(data)), m_km_per_degree(body.GetMetersPerDegree() / 1000.0) {
    const auto& diameters = params.diameters_km;
    if (diameters.size() != params.densities.size())
        throw std::invalid_argument("ChCraterLayer: every diameter needs a density");
    for (size_t i = 0; i < diameters.size(); ++i) {
        if (!(diameters[i] > 0) || (i > 0 && !(diameters[i] < diameters[i - 1])))
            throw std::invalid_argument("ChCraterLayer: diameters_km must be positive and strictly decreasing");
        const double diameter_rad = util::deg2rad(diameters[i] / m_km_per_degree);
        m_classes.push_back({field::SphereLattice(diameter_rad * kCellDiameters), 1.001 * 0.5 * kEjectaRadii * diameter_rad, diameters[i], params.densities[i]});
    }
}

ChCraterLayer::~ChCraterLayer() = default;

// The crater of a cell, or false if it has none.
bool ChCraterLayer::MakeCrater(int size_class, int face, int column, int row, Crater& crater) const {
    const SizeClass& info = m_classes[size_class];
    const int gx = field::SphereLattice::column(face, column);
    auto random = [&](int k) -> double { return field::hash01(gx, row, field::seeded(size_class * 13 + k, m_params.seed)); };
    // Cells are smaller toward a face's edges, so fewer of them hold a crater
    if (random(1) > info.density * info.lattice.relativeArea(column + 0.5, row + 0.5))
        return false;
    // Anywhere in the cell, or the lattice shows as rows of dimples
    field::lonLatOfDirection(info.lattice.direction(face, column + random(2), row + random(3)), crater.lon, crater.lat);
    const double diameter = info.diameter_km * (kSmallest + (1.0 - kSmallest) * random(4));
    crater.radius_km = 0.5 * diameter;
    const double youth = 1.0 - random(5);
    crater.age = 1.0 - youth * youth;  // most are old
    const double freshness = 1.0 - 0.85 * crater.age;

    const Params& p = m_params;
    const bool complex = diameter >= p.complex_diameter_km;
    crater.depth_km = freshness * (complex ? p.complex_depth_coef * std::pow(diameter, p.complex_depth_exp) : p.simple_depth_ratio * diameter);
    crater.rim_km = freshness * (complex ? p.complex_rim_coef * std::pow(diameter, p.complex_rim_exp) : p.simple_rim_ratio * diameter);
    crater.flatness = complex ? std::min(1.0, (diameter - p.complex_diameter_km) / p.floor_flattening_km) : 0.0;
    crater.peak_km = crater.depth_km * kPeakHeightRatio * freshness * crater.flatness;
    crater.inv_peak_radius = 1.0 / (1.3 * kPeakDiameterRatio * (1.0 + 0.3 * (random(12) - 0.5)));
    crater.rim_half_width = 0.08 + 0.17 * crater.age;
    crater.outline = 0.04 + 0.08 * crater.age;
    crater.streaks = crater.age < 0.8 ? 0.45 * (1.0 - crater.age) : 0.0;
    double widest = 1.0;
    for (int k = 0; k < 3; ++k) {
        constexpr double kWeights[3] = {0.50, 0.32, 0.18};
        const double weight = 1.4 * kWeights[k];
        crater.waves[k] = {weight * (random(6 + 2 * k) - 0.5), weight * (random(7 + 2 * k) - 0.5)};
        crater.waves[3 + k] = {weight * (random(14 + 2 * k) - 0.5), weight * (random(15 + 2 * k) - 0.5)};
        widest += crater.outline * std::hypot(crater.waves[k].cosine, crater.waves[k].sine);
    }
    crater.reach_km = crater.radius_km * std::min(kEjectaRadii, (1.0 + kRimWidth * kMaxRimHalfWidth) * widest);
    return true;
}

void ChCraterLayer::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const auto cosines = field::rowCosines(grid);
    const field::Cap cap = field::capOfGrid(grid);
    for (int c = 0; c < static_cast<int>(m_classes.size()); ++c) {
        const SizeClass& info = m_classes[c];
        const double fade = field::resolutionFade(info.diameter_km / m_km_per_degree / grid.spacing);
        if (fade <= 0.0)
            break;  // smaller ones are gone too
        info.lattice.forEachCellInCap(cap.center, cap.radius + info.reach_rad, [&](int face, int column, int row) {
            Crater crater;
            if (!MakeCrater(c, face, column, row, crater))
                return;
            double scale = -1.0;  // of the relief, found when the grid turns out to meet the crater
            const double lon = crater.lon;
            crater.lon = field::nearestTurn(lon, cap.lon);
            field::scatterDisc(grid, cosines, crater.lon, crater.lat, crater.reach_km, m_km_per_degree, [&](int j, int i0, int i1, double north_km, double km_per_deg_lon) {
                // Judged at the crater's center, so that the data's edge cuts through none
                if (scale < 0.0)
                    scale = 1000.0 * fade * (m_data ? 1.0 - field::resolutionFade(2.0 * crater.radius_km / m_km_per_degree / m_data->GetResolution(lon, crater.lat)) : 1.0);
                if (scale > 0.0)
                    Crater::AddSpan(crater, grid, i0, i1, north_km, km_per_deg_lon, scale, &heights[static_cast<size_t>(j) * grid.nx]);
            });
        });
    }
}

}  // namespace planet
}  // namespace chrono
