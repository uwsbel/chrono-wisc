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

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/procedural/ChRoughnessLayer.h"
#include "chrono_planet/procedural/FieldGrid.h"
#include "chrono_planet/procedural/GradientNoise.h"

namespace chrono {
namespace planet {

namespace {

// Amplitude of unit slope and wavelength, measured: of shaped noise, of plain noise and of clods.
constexpr double kShapedAmplitude = 3.99, kPlainAmplitude = 1.593, kClodAmplitude = 1.154;

// The noise is drawn on flat lattices, and none fits a sphere whole. So it is drawn in bands of latitude, each with its
// degrees of longitude shortened to about their true length there, and joined to its neighbors, and to itself across the
// dateline, over a narrow overlap.

// Length of a degree of longitude in a band, to that in the band before.
constexpr double kBandRatio = 0.8;
// Half the overlap: of two bands, as a share of a band, and at the dateline, in wavelengths of the first octave.
constexpr double kBandOverlap = 0.1, kDatelineOverlap = 4.0;

// How many bands from the equator a latitude is. Band b goes from b - 0.5 to b + 0.5.
double BandsFromEquator(double lat) {
    return std::log(util::cosLatClamped(lat)) / std::log(kBandRatio);
}

// The weight of one of two neighbors, at a distance from its middle: from 1 to 0 over the overlap at its edge. The two
// are unrelated noises, so the squares of their weights sum to 1, which keeps the slopes.
double OverlapWeight(double distance, double edge, double overlap) {
    return std::cos(CH_PI_2 * util::smoothstep01(std::clamp((distance - edge + overlap) / (2.0 * overlap), 0.0, 1.0)));
}

// Adds clods and pits, one at most to a lattice cell. Distances are in degrees of the flat grid.
void AddClods(const ChGeoGrid& grid, double wavelength, const field::Rotation& rotation, int salt, double amplitude, std::vector<double>& heights) {
    // The cells that the grid meets: around its corners, as rotated
    double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
    for (double lon : {grid.lon0, grid.GetLon(grid.nx - 1)})
        for (double lat : {grid.lat0, grid.GetLat(grid.ny - 1)}) {
            const double x = (rotation.cosine * lon - rotation.sine * lat) / wavelength, y = (rotation.sine * lon + rotation.cosine * lat) / wavelength;
            x0 = std::min(x0, x), x1 = std::max(x1, x);
            y0 = std::min(y0, y), y1 = std::max(y1, y);
        }
    const std::vector<double> flat(grid.ny, 1.0);
    for (int cy = field::fastFloor(y0) - 1; cy <= field::fastFloor(y1) + 1; ++cy)
        for (int cx = field::fastFloor(x0) - 1; cx <= field::fastFloor(x1) + 1; ++cx) {
            const unsigned place = field::hash32(cx, cy, salt), shape = field::hash32(cx, cy, salt + 7919);
            auto byte = [](unsigned hash, int k) { return ((hash >> (8 * k)) & 255u) / 256.0; };
            if (byte(place, 3) < 0.3)
                continue;  // an empty cell
            const double x = (cx + byte(place, 0)) * wavelength, y = (cy + byte(place, 1)) * wavelength;
            const double lon = rotation.cosine * x + rotation.sine * y, lat = rotation.cosine * y - rotation.sine * x;
            const double radius = (0.25 + 0.35 * byte(place, 2)) * wavelength, inv_radius2 = 1.0 / (radius * radius);
            const double height = (byte(shape, 1) < 0.3 ? -amplitude : amplitude) * (0.4 + 0.6 * byte(shape, 0));
            field::scatterDisc(grid, flat, lon, lat, radius, 1.0, [&, lon0 = grid.lon0, step = grid.step_lon](int j, int i0, int i1, double north, double) {
                double* samples = &heights[static_cast<size_t>(j) * grid.nx];
                for (int i = i0; i <= i1; ++i) {
                    const double east = lon0 + i * step - lon, u = 1.0 - (east * east + north * north) * inv_radius2;
                    samples[i] += height * u * u;
                }
            });
        }
}

}  // namespace

ChRoughnessLayer::ChRoughnessLayer(const ChPlanetBody& body, const Params& params) : m_seed(params.seed) {
    for (int i = 0; i < params.octaves && params.slope_rms > 0; ++i) {
        const double wavelength = std::ldexp(params.coarsest_wavelength, -i);
        const double rise = params.slope_rms * std::pow(params.fine_boost, i) * wavelength;
        Octave octave{wavelength / body.GetMetersPerDegree(), rise * kShapedAmplitude, 0.0, wavelength < params.clod_below};
        if (octave.clods) {
            octave.noise_amplitude = rise * kPlainAmplitude * std::sqrt(1.0 - params.clod_variance_share);
            octave.clod_amplitude = rise * kClodAmplitude * std::sqrt(params.clod_variance_share);
        }
        m_octaves.push_back(octave);
    }
}

// Adds the noise of a band over a grid in flat degrees, those of longitude as long as those of latitude.
void ChRoughnessLayer::AddBand(int band, const ChGeoGrid& grid, std::vector<double>& heights) const {
    for (int i = 0; i < static_cast<int>(m_octaves.size()); ++i) {
        const Octave& octave = m_octaves[i];
        const double fade = field::resolutionFade(octave.wavelength / grid.spacing, 1.25, 2.5);
        if (fade <= 0.0)
            break;  // finer ones are gone too
        constexpr double kGoldenAngle = 2.39996322972865332;  // between the lattices of successive octaves, so that they never line up
        const field::Rotation rotation{std::cos(i * kGoldenAngle), std::sin(i * kGoldenAngle)};
        const int salt = field::seeded(i * 977 + 31 + band * 15013, m_seed);
        if (octave.clods)
            AddClods(grid, octave.wavelength, rotation, salt, fade * octave.clod_amplitude, heights);
        for (int j = 0; j < grid.ny; ++j)
            field::addGradientNoiseRow(grid.lon0 / octave.wavelength, grid.step_lon / octave.wavelength, grid.GetLat(j) / octave.wavelength, rotation,
                                       octave.clods ? salt + 5003 : salt, fade * octave.noise_amplitude, !octave.clods, grid.nx, &heights[static_cast<size_t>(j) * grid.nx]);
    }
}

void ChRoughnessLayer::ApplyGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    if (m_octaves.empty() || field::resolutionFade(m_octaves[0].wavelength / grid.spacing, 1.25, 2.5) <= 0.0)
        return;
    const double bands0 = BandsFromEquator(grid.lat0), bands1 = BandsFromEquator(grid.GetLat(grid.ny - 1));
    const double nearest = grid.lat0 * grid.GetLat(grid.ny - 1) < 0.0 ? 0.0 : std::min(bands0, bands1);
    const int first = static_cast<int>(std::floor(nearest + 0.5 - kBandOverlap)), last = static_cast<int>(std::floor(std::max(bands0, bands1) + 0.5 + kBandOverlap));
    std::vector<double> weights_lat(grid.ny), weights_lon(grid.nx), band_heights;
    for (int band = first; band <= last; ++band) {
        const double shortening = std::pow(kBandRatio, band), overlap = std::min(90.0, kDatelineOverlap * m_octaves[0].wavelength / shortening);
        for (int j = 0; j < grid.ny; ++j)
            weights_lat[j] = OverlapWeight(std::abs(BandsFromEquator(grid.GetLat(j)) - band), 0.5, kBandOverlap);
        for (double turn : {-360.0, 0.0, 360.0}) {  // longitudes as counted from either side of the dateline
            for (int i = 0; i < grid.nx; ++i)
                weights_lon[i] = OverlapWeight(std::abs(grid.GetLon(i) - turn), 180.0, overlap);
            if (*std::max_element(weights_lon.begin(), weights_lon.end()) < 1e-12)
                continue;
            ChGeoGrid flat = grid;
            flat.lon0 = (grid.lon0 - turn) * shortening;
            flat.step_lon = grid.step_lon * shortening;
            band_heights.assign(heights.size(), 0.0);
            AddBand(band, flat, band_heights);
            for (int j = 0; j < grid.ny; ++j)
                for (int i = 0; i < grid.nx; ++i)
                    heights[static_cast<size_t>(j) * grid.nx + i] += weights_lat[j] * weights_lon[i] * band_heights[static_cast<size_t>(j) * grid.nx + i];
        }
    }
}

}  // namespace planet
}  // namespace chrono
