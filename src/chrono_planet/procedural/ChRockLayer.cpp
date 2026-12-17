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
#include <optional>
#include <stdexcept>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/core/Perlin.h"
#include "chrono_planet/procedural/ChRockLayer.h"
#include "chrono_planet/procedural/FieldGrid.h"
#include "chrono_planet/procedural/SphereLattice.h"

namespace chrono {
namespace planet {

using field::hash01;
using field::seeded;

namespace {

// Jitter-grid cell size in diameters of the class's largest rock.
constexpr double kCellDiams = 3.0;
// A bed's farthest reach in cells: Params::bed_radius may be at most 2 kCellDiams times this.
constexpr double kReachCells = 0.25;
// Bed footprint in rock diameters, for the octave fade.
constexpr double kFadeDiams = 1.2;

// Patchy cover takes one of kLevels values of k, evenly spaced in log k. One level when the cover is even.
constexpr int kLevels = 9;
// Ceiling on a patch's k: past it the model's rocks would overlap.
constexpr double kMaxCoverage = 0.5;

struct Octave {
    field::SphereLattice lattice{1.0};   // the cells the class's rocks are scattered in, one at most to a cell
    double reachRad;                     // as far as a rock's bed reaches from its center, as an angle
    double minDiameterM, maxDiameterM;
    double diameterDeg, cellSizeDeg;
    double density;                            // probability this cell holds a rock, the most of any level
    std::array<double, kLevels> levelDensity;  // the same, for each level of k
    double invMinDiameterM, invMaxDiameterM;   // 1/D at the bin edges, for the within-bin draw
};

// Expected rocks per square meter with diameters in [minDiameterM, maxDiameterM], Simpson's rule over the diameter density.
double binDensityPerM2(double coverage, double qa, double qb, double minDiameterM, double maxDiameterM) {
    const double exponentialDecay = qa + qb / coverage;
    const auto densityAtDiameter = [&](double diameterM) {
        return (4.0 * coverage * exponentialDecay / CH_PI) *
               std::exp(-exponentialDecay * diameterM) / (diameterM * diameterM);
    };
    constexpr int kSteps = 64;   // even
    const double diameterStepM = (maxDiameterM - minDiameterM) / kSteps;
    double sum = densityAtDiameter(minDiameterM) + densityAtDiameter(maxDiameterM);
    for (int i = 1; i < kSteps; ++i) {
        sum += densityAtDiameter(minDiameterM + i * diameterStepM) * ((i & 1) ? 4.0 : 2.0);
    }
    return sum * diameterStepM / 3.0;
}

// A rock's plinth, squared reach and rise, hoisted out of the per-sample evaluation.
struct Bedding {
    double radiusSquaredM2, riseM;
    Bedding(const ChRockLayer::Params& params, double radiusM) {
        const double radiusMWithBedding = params.bed_radius * radiusM;
        radiusSquaredM2 = radiusMWithBedding * radiusMWithBedding;
        riseM = std::min(params.bed_max_rise, params.bed_rise * radiusM);
    }
    // Relief in meters at a squared distance in square meters from the center. Straight-line so a footprint row vectorizes.
    double reliefMAtDistanceSquared(double distanceSquaredM2) const {
        const double u = 1.0 - distanceSquaredM2 / radiusSquaredM2;
        return (distanceSquaredM2 < radiusSquaredM2) ? riseM * u * u : 0.0;   // C1, zero slope at the rim
    }
};

}  // namespace

// Parameters with their derived per-class tables.
struct ChRockLayer::Model {
    Params params;
    double kmPerDeg;
    std::vector<Octave> octaves;
    int levels = 1;           // 1 with even cover, else kLevels
    float patchScale = 0.f;   // noise lattice cells per unit of the sphere's radius

    // What a level multiplies the cover by: 1 / spread at level 0, spread at the last.
    double levelFactor(int level) const {
        return std::pow(params.coverage_spread, 2.0 * level / (levels - 1) - 1.0);
    }
    // k of a level.
    double levelCoverage(int level) const {
        return levels == 1 ? params.coverage : std::min(kMaxCoverage, params.coverage * levelFactor(level));
    }
    // Rocks per square meter with diameters in a class, at a level.
    double classDensityPerM2(const Octave& o, int level) const {
        if (!params.distribution)
            return binDensityPerM2(levelCoverage(level), params.qa, params.qb, o.minDiameterM, o.maxDiameterM);
        const double perM2 = params.distribution->GetCumulative(o.minDiameterM) - params.distribution->GetCumulative(o.maxDiameterM);
        return std::max(0.0, perM2) * (levels == 1 ? 1.0 : levelFactor(level));
    }
    // The level of k at a point, from smooth noise on the sphere.
    int levelAt(double lonDeg, double latDeg) const {
        if (levels == 1) {
            return 0;
        }
        // The mean of three noises seldom passes 0.4 either way; stretched so the extremes are reached.
        const double n = std::clamp(2.5 * Perlin::onSphere(util::dirFromLonLat(lonDeg, latDeg), patchScale), -1.0, 1.0);
        return std::clamp(static_cast<int>(0.5 * (n + 1.0) * levels), 0, levels - 1);
    }
    int count() const { return static_cast<int>(octaves.size()); }
    float hash(int gx, int gy, int salt) const { return hash01(gx, gy, seeded(salt, params.seed)); }

    // Bedding octave fade, gated on the plinth's footprint.
    double beddingFade(int octaveIndex, double invSpacingDeg) const {
        return field::resolutionFade(octaves[octaveIndex].diameterDeg * kFadeDiams * invSpacingDeg, field::kFadeZeroSamples, field::kFadeFullSamples);
    }

    // One rock's placement, a pure function of its class and cell. Returns nullopt if the cell holds no rock.
    std::optional<ChRockInstance> makeInstance(int face, int column, int row, int octaveIndex) const {
        ChRockInstance rock;
        const Octave& octaveInfo = octaves[octaveIndex];
        const int gx = field::SphereLattice::column(face, column), gy = row;
        // Cells are smaller toward a face's edges: fewer of them hold a rock, so the ground holds as many to the
        // square meter everywhere.
        const double share = octaveInfo.lattice.relativeArea(column + 0.5, row + 0.5);
        const float keep = hash(gx, gy, octaveIndex * 29 + 101);
        if (keep > octaveInfo.density * share) {
            return std::nullopt;
        }
        // Patchy cover: the cell's own k decides. Looked up only for the cells the richest k would fill.
        if (levels > 1) {
            double cellLonDeg, cellLatDeg;
            field::lonLatOfDirection(octaveInfo.lattice.direction(face, column + 0.5, row + 0.5), cellLonDeg, cellLatDeg);
            if (keep > octaveInfo.levelDensity[levelAt(cellLonDeg, cellLatDeg)] * share) {
                return std::nullopt;
            }
        }
        rock.id = (static_cast<std::uint64_t>(octaveIndex) << 60) ^
                  (static_cast<std::uint64_t>(static_cast<std::uint32_t>(gx)) << 30) ^
                  static_cast<std::uint64_t>(static_cast<std::uint32_t>(gy));
        field::lonLatOfDirection(octaveInfo.lattice.direction(face, column + hash(gx, gy, octaveIndex * 29 + 102), row + hash(gx, gy, octaveIndex * 29 + 103)), rock.lon,
                                 rock.lat);
        // Diameter within the bin from the D^-2 law, continuous across bin edges.
        const double u = hash(gx, gy, octaveIndex * 29 + 104);
        const double diameterM = 1.0 / (octaveInfo.invMinDiameterM + u * (octaveInfo.invMaxDiameterM - octaveInfo.invMinDiameterM));
        rock.radius = static_cast<float>(0.5 * diameterM);
        rock.size_class = static_cast<std::uint8_t>(octaveIndex);

        rock.yaw = static_cast<float>(CH_2PI * hash(gx, gy, octaveIndex * 29 + 110));
        const double tiltSample = hash(gx, gy, octaveIndex * 29 + 111);
        rock.tilt = static_cast<float>(params.max_tilt * tiltSample * tiltSample);   // squared, to skew toward upright
        rock.tilt_azimuth = static_cast<float>(CH_2PI * hash(gx, gy, octaveIndex * 29 + 112));
        rock.bury_fraction = static_cast<float>(0.15 + 0.25 * hash(gx, gy, octaveIndex * 29 + 113));
        // Resolved modulo the number of shapes by the consumer.
        rock.shape_index = static_cast<std::uint16_t>(hash(gx, gy, octaveIndex * 29 + 114) * 65535.f);
        return rock;
    }
};

// -----------------------------------------------------------------------------

ChRockLayer::ChRockLayer(const ChPlanetBody& body, const Params& params) {
    const auto& edges = params.bin_edges_m;
    for (size_t i = 0; i < edges.size(); ++i) {
        if (!(edges[i] > 0) || (i > 0 && !(edges[i] > edges[i - 1])))
            throw std::invalid_argument("ChRockLayer: bin_edges_m must be positive and strictly increasing");
    }
    if (params.coverage < 0 || params.coverage >= 1)
        throw std::invalid_argument("ChRockLayer: coverage must lie in [0, 1)");
    if (params.distribution && params.coverage > 0)
        throw std::invalid_argument("ChRockLayer: give either a coverage or a distribution");
    if (!(params.coverage_spread >= 1) || !(params.patch_size > 0))
        throw std::invalid_argument("ChRockLayer: coverage_spread must be at least 1 and patch_size positive");

    if (!(params.bed_rise >= 0) || !(params.bed_max_rise >= 0) || !(params.bed_radius >= 1 && params.bed_radius <= 2 * kCellDiams * kReachCells))
        throw std::invalid_argument("ChRockLayer: bed_rise and bed_max_rise must not be negative, and bed_radius lie in [1, 1.5]");
    if (!(params.min_bury >= 0) || !(params.max_tilt >= 0 && params.max_tilt <= CH_PI_2))
        throw std::invalid_argument("ChRockLayer: min_bury must not be negative, and max_tilt lie in [0, pi/2]");

    auto model = std::make_unique<Model>();
    model->params = params;
    model->kmPerDeg = body.GetMetersPerDegree() / 1000.0;
    model->levels = params.coverage_spread > 1 ? kLevels : 1;
    model->patchScale = static_cast<float>(body.GetRadius() / params.patch_size);
    // With no cover there are no rocks at all, so no classes to walk.
    if (params.coverage > 0 || params.distribution) {
        for (size_t i = 0; i + 1 < edges.size(); ++i) {
            Octave o;
            o.minDiameterM = edges[i];
            o.maxDiameterM = edges[i + 1];
            o.diameterDeg = (o.maxDiameterM / 1000.0) / model->kmPerDeg;
            o.cellSizeDeg = o.diameterDeg * kCellDiams;
            o.lattice = field::SphereLattice(util::deg2rad(o.cellSizeDeg));
            o.reachRad = 1.001 * util::deg2rad(0.5 * params.bed_radius * o.diameterDeg);
            // One candidate per cell, so the expected count must fit in it.
            const double cellM = o.maxDiameterM * kCellDiams;
            o.density = 0.0;
            o.levelDensity.fill(0.0);
            for (int level = 0; level < model->levels; ++level) {
                o.levelDensity[level] = std::min(1.0, model->classDensityPerM2(o, level) * cellM * cellM);
                o.density = std::max(o.density, o.levelDensity[level]);
            }
            o.invMinDiameterM = 1.0 / o.minDiameterM;
            o.invMaxDiameterM = 1.0 / o.maxDiameterM;
            model->octaves.push_back(o);
        }
    }
    m_model = std::move(model);
}

ChRockLayer::~ChRockLayer() = default;

const ChRockLayer::Params& ChRockLayer::GetParams() const {
    return m_model->params;
}

int ChRockLayer::GetNumClasses() const {
    return m_model->count();
}

double ChRockLayer::GetClassDiameter(int sizeClass) const {
    return (sizeClass >= 0 && sizeClass < m_model->count()) ? m_model->octaves[sizeClass].maxDiameterM : 0.0;
}

double ChRockLayer::GetCoverage(double lon_deg, double lat_deg) const {
    return m_model->levelCoverage(m_model->levelAt(lon_deg, lat_deg));
}

// Coarsest class, not class 0, since the bins run finest first.
double ChRockLayer::GetMaxRadius() const {
    return m_model->octaves.empty() ? 0.0 : 0.5 * m_model->octaves.back().maxDiameterM;
}

std::vector<ChRockInstance> ChRockLayer::Query(double minLonDeg, double minLatDeg, double maxLonDeg, double maxLatDeg,
                                               double minRadiusM) const {
    const Model& m = *m_model;
    std::vector<ChRockInstance> out;
    for (int octaveIndex = 0; octaveIndex < m.count(); ++octaveIndex) {
        const Octave& octaveInfo = m.octaves[octaveIndex];
        // Whole class too small to be asked for.
        if (0.5 * octaveInfo.maxDiameterM < minRadiusM) {
            continue;
        }
        ChVector3d middle;
        double radius;
        field::capOfBox(minLonDeg, minLatDeg, maxLonDeg, maxLatDeg, middle, radius);
        {
            octaveInfo.lattice.forEachCellInCap(middle, radius, [&](int face, int column, int row) {
                auto instance = m.makeInstance(face, column, row, octaveIndex);
                if (!instance) {
                    return;
                }
                // The rectangle's longitudes may run past 180: the rock's the same
                instance->lon += 360.0 * std::round((0.5 * (minLonDeg + maxLonDeg) - instance->lon) / 360.0);
                const ChRockInstance& rock = *instance;
                if (rock.radius < minRadiusM) {
                    return;
                }
                // Half-open on the max edges, so adjacent queries neither duplicate nor drop a rock.
                if (rock.lon < minLonDeg || rock.lon >= maxLonDeg) {
                    return;
                }
                if (rock.lat < minLatDeg || rock.lat >= maxLatDeg) {
                    return;
                }
                out.push_back(rock);
            });
        }
    }
    return out;
}

double ChRockLayer::GetCenterRise(const ChRockInstance& rock, double bottomExtentM, double totalHeightM) const {
    // Bury at least min_bury, and never past the equator.
    const double burialDepthM = std::min(0.5 * totalHeightM, std::max(m_model->params.min_bury, rock.bury_fraction * totalHeightM));
    return bottomExtentM - burialDepthM;
}

// One point: the rocks of the cells that hold a point as near as a bed of the class reaches.
double ChRockLayer::GetHeight(double lonDeg, double latDeg, double sampleSpacingDeg) const {
    const Model& m = *m_model;
    const double invSampleSpacingDeg = 1.0 / std::max(sampleSpacingDeg, 1e-9);
    const double cosLat = util::cosLatClamped(latDeg);
    const double mPerDeg = m.kmPerDeg * 1000.0;
    const ChVector3d here = util::dirFromLonLat(lonDeg, latDeg);
    double reliefM = 0.0;
    for (int octaveIndex = 0; octaveIndex < m.count(); ++octaveIndex) {
        const double fade = m.beddingFade(octaveIndex, invSampleSpacingDeg);
        if (fade <= 0.0) {
            break;
        }
        const Octave& octaveInfo = m.octaves[octaveIndex];
        octaveInfo.lattice.forEachCellInCap(here, octaveInfo.reachRad, [&](int face, int column, int row) {
            const auto instance = m.makeInstance(face, column, row, octaveIndex);
            if (!instance) {
                return;
            }
            const ChRockInstance& rock = *instance;
            double dLon = lonDeg - rock.lon;
            if (dLon > 180.0) {
                dLon -= 360.0;
            } else if (dLon < -180.0) {
                dLon += 360.0;
            }
            const double dx = dLon * cosLat * mPerDeg, dy = (latDeg - rock.lat) * mPerDeg;
            reliefM += Bedding(m.params, rock.radius).reliefMAtDistanceSquared(dx * dx + dy * dy) * fade;
        });
    }
    return reliefM;
}

namespace {

// Rows `rows` only. Walks every cell whose bed can reach the band, in the same order whatever the bands.
void addBeddingGridRows(const ChRockLayer::Model& m, const ChGeoGrid& grid, field::RowRange rows, std::vector<double>& heightsM) {
    if (rows.begin >= rows.end) {
        return;
    }
    const double invSampleSpacingDeg = 1.0 / std::max(grid.spacing, 1e-9);
    const double lon1 = grid.lon0 + (grid.n - 1) * grid.step_lon;
    const double latB0 = grid.lat0 + rows.begin * grid.step_lat, latB1 = grid.lat0 + (rows.end - 1) * grid.step_lat;
    const double mPerDeg = m.kmPerDeg * 1000.0;
    ChVector3d middle;
    double radius;
    field::capOfBox(grid.lon0, latB0, lon1, latB1, middle, radius);
    const double middleLonDeg = 0.5 * (grid.lon0 + lon1);
    std::vector<double> cosLat(grid.n);
    for (int j = rows.begin; j < rows.end; ++j) {
        cosLat[j] = util::cosLatClamped(grid.lat0 + j * grid.step_lat);
    }

    for (int octaveIndex = 0; octaveIndex < m.count(); ++octaveIndex) {
        const double fade = m.beddingFade(octaveIndex, invSampleSpacingDeg);
        if (fade <= 0.0) {
            break;
        }
        const Octave& octaveInfo = m.octaves[octaveIndex];
        // Cells whose bed can touch the band.
        {
            octaveInfo.lattice.forEachCellInCap(middle, radius + octaveInfo.reachRad, [&](int face, int column, int row) {
                auto instance = m.makeInstance(face, column, row, octaveIndex);
                if (!instance) {
                    return;
                }
                // The grid's longitudes run on from its first, past 180 if need be: the rock's the same
                instance->lon += 360.0 * std::round((middleLonDeg - instance->lon) / 360.0);
                const ChRockInstance& rock = *instance;
                const double reachM = m.params.bed_radius * rock.radius;
                const Bedding bed(m.params, rock.radius);
                field::scatterFootprint(grid, rows, rock.lon, rock.lat, reachM / mPerDeg,
                                        [&](int j) { return reachM / (mPerDeg * cosLat[j]); },
                                        [&](int j, int i0, int i1) {
                                            const double dy = (grid.lat0 + j * grid.step_lat - rock.lat) * mPerDeg;
                                            // Locals, since through `grid` they could alias the row and the loop stops vectorizing.
                                            const double rowCosLat = cosLat[j], lon0 = grid.lon0, stepLon = grid.step_lon, rockLon = rock.lon;
                                            double* row = &heightsM[static_cast<size_t>(j) * grid.n];
                                            for (int i = i0; i <= i1; ++i) {
                                                const double dx = (lon0 + i * stepLon - rockLon) * rowCosLat * mPerDeg;
                                                row[i] += bed.reliefMAtDistanceSquared(dx * dx + dy * dy) * fade;
                                            }
                                        });
            });
        }
    }
}

}  // namespace

void ChRockLayer::AddToGrid(const ChGeoGrid& grid, std::vector<double>& heights) const {
    const Model& m = *m_model;
    if (m.octaves.empty()) {
        return;
    }
    field::forEachRowBand(grid.n, [&](field::RowRange rows) { addBeddingGridRows(m, grid, rows, heights); });
}

}  // namespace planet
}  // namespace chrono
