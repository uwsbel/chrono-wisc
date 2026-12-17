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

#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/dem/GeoTIFFLoader.h"

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/dem/Projection.h"

namespace chrono {
namespace planet {

namespace {

// Bounds of the blend ramp in pixels: the B-spline support at least, one byte at most.
constexpr double kMinFeatherPx = 4.0, kMaxFeatherPx = 255.0;
// Chamfer distance transform steps in thirds of a pixel, and the value of a pixel it has not reached.
constexpr int kChamferAxial = 3, kChamferDiagonal = 4, kChamferUnreached = 100000;
// The B-spline footprint is 4x4, so a sample this far inside valid data is fully trusted.
constexpr double kFullSupportPx = 2.0;
// Geotransforms with a smaller determinant are degenerate.
constexpr double kMinGeoTransformDet = 1e-12;
// Raster axis skew below this counts as axis-aligned.
constexpr double kMaxAxisSkew = 1e-12;
// Accept cross-axis projection drift below one millionth of the sampled extent (dataset units).
constexpr double kProjectionRelativeTolerance = 1e-6;
// Cubic reconstruction samples floor(pixel) + {-1, 0, 1, 2} along each axis.
constexpr int kSplineTaps = 4;
// Points along each edge of a projected raster its footprint is taken from, and the most the longitude may turn from one
// to the next (degrees).
constexpr int kFootprintStepsPerEdge = 256;
constexpr double kMaxFootprintTurnDeg = 90.0;

struct RasterCoordinates {
    std::vector<double> columns;
    std::vector<double> rows;
};

// Prepared samples for one axis. Arrays stay separate for the interpolation loops.
struct AxisSamples {
    std::vector<std::array<int, kSplineTaps>> pixels;
    std::vector<std::array<double, kSplineTaps>> weights;
    std::vector<unsigned char> valid;
    int firstPixel = INT_MAX;
    int lastPixel = INT_MIN;

    bool hasCoverage() const { return firstPixel <= lastPixel; }
};

// Cubic B-spline weights of the four taps around a sample at fractional offset t in [0, 1).
std::array<double, kSplineTaps> bsplineWeights(double t) {
    const double t2 = t * t, t3 = t2 * t;
    return {(1.0 - 3.0 * t + 3.0 * t2 - t3) / 6.0, (4.0 - 6.0 * t2 + 3.0 * t3) / 6.0,
            (1.0 + 3.0 * t + 3.0 * t2 - 3.0 * t3) / 6.0, t3 / 6.0};
}


// Prepare both axes identically: locate the sample, calculate its four weights, and clamp its taps.
AxisSamples prepareAxisSamples(const std::vector<double>& coordinates, int rasterSize) {
    AxisSamples samples;
    samples.pixels.resize(coordinates.size());
    samples.weights.resize(coordinates.size());
    samples.valid.resize(coordinates.size(), 0);
    for (size_t i = 0; i < coordinates.size(); ++i) {
        const double pixel = coordinates[i];
        if (!(pixel >= 0.0) || pixel >= rasterSize - 1)
            continue;
        const int basePixel = static_cast<int>(std::floor(pixel));
        samples.valid[i] = 1;
        samples.weights[i] = bsplineWeights(pixel - basePixel);
        for (int tap = 0; tap < kSplineTaps; ++tap)
            samples.pixels[i][tap] = std::clamp(basePixel - 1 + tap, 0, rasterSize - 1);
        samples.firstPixel = std::min(samples.firstPixel, samples.pixels[i].front());
        samples.lastPixel = std::max(samples.lastPixel, samples.pixels[i].back());
    }
    return samples;
}

// Raster (col, row) of a dataset-space point.
struct GeoTransformInverse {
    std::array<double, 6> gt;
    double det;
    explicit GeoTransformInverse(const std::array<double, 6>& g) : gt(g), det(g[1] * g[5] - g[2] * g[4]) {}
    bool valid() const { return std::abs(det) >= kMinGeoTransformDet; }
    bool axisAligned() const { return std::abs(gt[2]) <= kMaxAxisSkew && std::abs(gt[4]) <= kMaxAxisSkew; }
    double col(double x, double y) const { return ((x - gt[0]) * gt[5] - (y - gt[3]) * gt[2]) / det; }
    double row(double x, double y) const { return (-(x - gt[0]) * gt[4] + (y - gt[3]) * gt[1]) / det; }
};

// Reports once a geographic source whose raster axes are not aligned with lon/lat. It is treated as not covering.
void warnNonseparableRaster() {
    static std::once_flag warned;
    std::call_once(warned, [] {
        std::cerr << "[ChGeoTiffStack] a geographic raster is rotated against lon/lat; it is not read\n";
    });
}

}   // namespace

struct ChGeoTiffStack::Impl {
    // Sets up the body's lon/lat SRS that projected sources are transformed to.
    // Throws std::runtime_error if the body's SRS string does not parse.
    explicit Impl(const ChPlanetBody& body);

    // Adds a loaded raster. Throws std::runtime_error on failure.
    void addSource(std::shared_ptr<GeoTIFFLoader> ldr, const ChGeoTiffSource& source);

    // Where an overlay's data can be trusted, as a per-pixel distance to nodata or the raster edge.
    struct ValidityMask {
        std::vector<unsigned char> distancePx;   // whole pixels, saturating at 255, empty for a complete source
        float featherPx = 0.f;                   // blend ramp width in pixels
        bool complete() const { return distancePx.empty(); }
    };

    // One registered raster with its footprint, pixel size and validity mask.
    struct Source {
        std::shared_ptr<GeoTIFFLoader> loader;
        bool overlay;
        double pixelDeg;   // ground size of a pixel, as an angle on the body
        double resolutionDeg;   // the spacing of samples that holds all the raster shows, the same way
        double minLon, maxLon, minLat, maxLat;   // degrees
        bool isGeographic;
        std::unique_ptr<const Projection> toDataset;   // lon/lat -> ds, projected sources only
        ValidityMask mask;        // complete for the base source
    };

    // Does a lon/lat rect meet a source's footprint, at any wrap of longitude.
    [[nodiscard]] static bool meets(const Source& source, double minLon, double maxLon, double minLat, double maxLat);
    // The turn to add to a longitude to bring it to a source's footprint, if the footprint is across the dateline from it.
    [[nodiscard]] static double longitudeShift(const Source& source, double lon);
    // The base raster under a lon/lat rect for a sampling at `spacing`, or null.
    [[nodiscard]] const Source* selectBase(double minLon, double maxLon, double minLat, double maxLat, double spacing) const;
    // The base the grid's spacing picks, then every overlay the rect meets, in the order added.
    void compositeGrid(const ChGeoGrid& grid, std::vector<double>& out) const;
    // The same at one point, NaN without data.
    [[nodiscard]] double compositePoint(double lon, double lat, double spacing) const;
    // The resolution of the ground compositePoint gives, infinite without data.
    [[nodiscard]] double resolutionAt(double lon, double lat) const;
    // The same over a grid.
    void resolutionGrid(const ChGeoGrid& grid, std::vector<double>& out) const;
    // The longitudes and latitudes (degrees) a raster lies within. The longitudes may run past 180. The transforms are
    // those of a projected raster, null for a geographic one.
    struct Footprint {
        double minLon, maxLon, minLat, maxLat;
    };
    [[nodiscard]] static Footprint footprintOf(const GeoTIFFLoader& raster, const Projection* toLonLat,
                                               const Projection* toDataset);
    // Validity mask of a raster, feathered over a fixed ground distance. edgesInvalid fades the
    // raster's own border too, which overlays need and a global base must not have.
    [[nodiscard]] static ValidityMask validityMaskOf(const GeoTIFFLoader& raster, double pixelMetres, double minValid, bool edgesInvalid,
                                                     double featherM);
    // Blend weight in [0, 1] from distance to an edge or nodata hole at a fractional pixel.
    [[nodiscard]] static double edgeBlendWeight(const Source& source, double pixelColumn, double pixelRow);
    // One sample of a raster. A zero weight means no usable data there; the elevation is then a placeholder and must
    // not contribute to blending.
    struct RasterSample {
        double elevation = 0.0;
        double blendWeight = 0.0;
    };
    // The raster at a fractional pixel.
    [[nodiscard]] static RasterSample sampleAt(const Source& source, double pixelColumn, double pixelRow);
    // The fractional pixel at a longitude and latitude, or nullopt where the raster's projection has none.
    struct Pixel {
        double column, row;
    };
    [[nodiscard]] std::optional<Pixel> pixelAt(const Source& source, double lon, double lat) const;
    // The raster at a longitude and latitude.
    [[nodiscard]] RasterSample samplePoint(const Source& source, double lon, double lat) const;
    // The blend weight samplePoint gives, without the height.
    [[nodiscard]] double weightAt(const Source& source, double lon, double lat) const;
    // An overlay's sample laid over the height under it, which is NaN where there is none.
    static void layOver(double& height, double elevation, double blendWeight) {
        if (blendWeight > 0.0)
            height = std::isnan(height) ? elevation : height * (1.0 - blendWeight) + elevation * blendWeight;
    }
    // The same for their resolutions, which go over by the ratio. Infinite where there is nothing under the overlay.
    static void layResolutionOver(double& resolution, double overlayResolution, double blendWeight) {
        if (blendWeight > 0.0)
            resolution = std::isinf(resolution) ? overlayResolution : resolution * std::pow(overlayResolution / resolution, blendWeight);
    }
    // The samples of a grid over a successfully mapped raster, as RasterSample each.
    struct RasterSamples {
        std::vector<double> elevations;
        std::vector<double> blendWeights;
    };
    // nullopt means the coordinate transform failed or cannot be sampled as separate axes.
    // A successful result can still have no coverage (all blend weights zero).
    std::optional<RasterSamples> reconstructGrid(const Source& source, const ChGeoGrid& grid) const;
    // A projected raster whose axes do not run along lon/lat over the grid (polar stereographic, say): every sample
    // transformed and interpolated on its own. The same spline and blend weights as the two-pass path.
    RasterSamples reconstructPointwise(const Source& source, const ChGeoGrid& grid) const;
    // The blend weights reconstructGrid gives, without the heights.
    [[nodiscard]] std::vector<double> weightGrid(const Source& source, const ChGeoGrid& grid) const;
    // The grid's samples in a raster's projection, NaN outside its domain. x and y are as many as the samples.
    void project(const Source& source, const ChGeoGrid& grid, std::vector<double>& x, std::vector<double>& y) const;
    // The same, each sample transformed.
    void projectEach(const Source& source, const ChGeoGrid& grid, std::vector<double>& x, std::vector<double>& y) const;
    // The same for a projection centered on a pole, where a parallel is a circle about it: the grid's first column,
    // turned about the pole. False, with x and y unspecified, if the projection is not such a one.
    bool projectAboutPole(const Source& source, const ChGeoGrid& grid, std::vector<double>& x, std::vector<double>& y) const;
    std::optional<RasterCoordinates> mapToRaster(const Source& source, const ChGeoGrid& grid) const;
    RasterSamples interpolateHeights(const Source& source, const RasterCoordinates& coordinates,
                                  const AxisSamples& columns, const AxisSamples& rows) const;

    std::vector<Source> sources_;
    double radiusM_;
    OGRSpatialReference bodyLonLat_;
};

ChGeoTiffStack::ChGeoTiffStack(const ChPlanetBody& body)
    : m_body(body), m_impl(std::make_unique<Impl>(body)) {}

ChGeoTiffStack::~ChGeoTiffStack() = default;

void ChGeoTiffStack::AddSource(const ChGeoTiffSource& source) {
    auto loader = std::make_shared<GeoTIFFLoader>();
    loader->load(source.path, source.band);  // throws with the reason
    m_impl->addSource(loader, source);
}

void ChGeoTiffStack::AddSource(const ChRasterData& raster, const ChGeoTiffSource& options) {
    auto loader = std::make_shared<GeoTIFFLoader>();
    loader->assign(raster.width, raster.height, raster.values, raster.geo_transform, raster.srs);
    if (raster.nodata)
        loader->setNodata(*raster.nodata);
    m_impl->addSource(loader, options);
}

int ChGeoTiffStack::GetNumSources() const {
    return static_cast<int>(m_impl->sources_.size());
}

bool ChGeoTiffStack::Impl::meets(const Source& source, double minLon, double maxLon, double minLat, double maxLat) {
    if (maxLat < source.minLat || minLat > source.maxLat) {
        return false;
    }
    return util::longitudesOverlap(minLon, maxLon, source.minLon, source.maxLon);
}

double ChGeoTiffStack::Impl::longitudeShift(const Source& source, double lon) {
    if (lon < source.minLon)
        return 360.0;
    if (lon > source.maxLon)
        return -360.0;
    return 0.0;
}

const ChGeoTiffStack::Impl::Source* ChGeoTiffStack::Impl::selectBase(double minLon, double maxLon, double minLat, double maxLat, double spacing) const {
    // Of the base rasters here, the coarsest whose pixels are no larger than the spacing asked, since it holds all a
    // sampling that coarse can show and is the cheapest to read; if none is that fine, the finest.
    const Source* base = nullptr;
    bool resolves = false;
    for (const auto& source : sources_) {
        if (source.overlay || !meets(source, minLon, maxLon, minLat, maxLat)) {
            continue;
        }
        if (spacing > 0.0 && source.pixelDeg <= spacing) {
            if (!resolves || source.pixelDeg > base->pixelDeg) {
                base = &source;
                resolves = true;
            }
        } else if (!resolves && (!base || source.pixelDeg < base->pixelDeg)) {
            base = &source;
        }
    }
    return base;
}

void ChGeoTiffStack::Impl::compositeGrid(const ChGeoGrid& grid, std::vector<double>& out) const {
    const auto [lon0, lat0, stepLon, stepLat, side, spacing] = grid;
    const size_t n = static_cast<size_t>(side) * side;
    const double lon1 = lon0 + (side - 1) * stepLon, lat1 = lat0 + (side - 1) * stepLat;
    const double minLon = std::min(lon0, lon1), maxLon = std::max(lon0, lon1), minLat = std::min(lat0, lat1), maxLat = std::max(lat0, lat1);

    if (const Source* base = selectBase(minLon, maxLon, minLat, maxLat, spacing)) {
        if (const auto under = reconstructGrid(*base, grid)) {
            for (size_t i = 0; i < n; ++i) {
                if (under->blendWeights[i] > 0.0) {
                    out[i] = under->elevations[i];
                }
            }
        }
    }
    // Each overlay over what is under it, by its own weight: 1 well inside it, 0 at its edges and holes.
    for (const auto& source : sources_) {
        if (!source.overlay || !meets(source, minLon, maxLon, minLat, maxLat)) {
            continue;
        }
        if (const auto over = reconstructGrid(source, grid)) {
            for (size_t i = 0; i < n; ++i) {
                layOver(out[i], over->elevations[i], over->blendWeights[i]);
            }
        }
    }
}

double ChGeoTiffStack::Impl::compositePoint(double lon, double lat, double spacing) const {
    double height = kNoData;
    if (const Source* base = selectBase(lon, lon, lat, lat, spacing)) {
        const RasterSample under = samplePoint(*base, lon, lat);
        if (under.blendWeight > 0.0) {
            height = under.elevation;
        }
    }
    for (const auto& source : sources_) {
        if (source.overlay && meets(source, lon, lon, lat, lat)) {
            const RasterSample over = samplePoint(source, lon, lat);
            layOver(height, over.elevation, over.blendWeight);
        }
    }
    return height;
}

double ChGeoTiffStack::Impl::resolutionAt(double lon, double lat) const {
    double resolution = std::numeric_limits<double>::infinity();
    const Source* base = selectBase(lon, lon, lat, lat, 0.0);
    if (base && weightAt(*base, lon, lat) > 0.0)
        resolution = base->resolutionDeg;
    for (const auto& source : sources_) {
        if (source.overlay && meets(source, lon, lon, lat, lat))
            layResolutionOver(resolution, source.resolutionDeg, weightAt(source, lon, lat));
    }
    return resolution;
}

void ChGeoTiffStack::Impl::resolutionGrid(const ChGeoGrid& grid, std::vector<double>& out) const {
    const double minLon = grid.lon0, maxLon = grid.lon0 + (grid.n - 1) * grid.step_lon;
    const double minLat = grid.lat0, maxLat = grid.lat0 + (grid.n - 1) * grid.step_lat;
    const auto layOverAll = [&](const Source& source) {
        const std::vector<double> weights = weightGrid(source, grid);
        for (size_t i = 0; i < out.size(); ++i)
            layResolutionOver(out[i], source.resolutionDeg, weights[i]);
    };
    if (const Source* base = selectBase(minLon, maxLon, minLat, maxLat, 0.0))
        layOverAll(*base);
    for (const auto& source : sources_)
        if (source.overlay && meets(source, minLon, maxLon, minLat, maxLat))
            layOverAll(source);
}

void ChGeoTiffStack::GetHeightGrid(const ChGeoGrid& grid, std::vector<double>& out) const {
    if (grid.n <= 0) {
        throw std::invalid_argument("ChGeoTiffStack::GetHeightGrid: n must be positive");
    }
    out.assign(static_cast<size_t>(grid.n) * grid.n, kNoData);
    m_impl->compositeGrid(grid, out);
}

double ChGeoTiffStack::GetHeight(double lon_deg, double lat_deg, double spacing_deg) const {
    return m_impl->compositePoint(lon_deg, lat_deg, spacing_deg);
}

double ChGeoTiffStack::GetResolution(double lon_deg, double lat_deg) const {
    return m_impl->resolutionAt(lon_deg, lat_deg);
}

void ChGeoTiffStack::GetResolutionGrid(const ChGeoGrid& grid, std::vector<double>& resolutions) const {
    resolutions.assign(static_cast<size_t>(grid.n) * grid.n, std::numeric_limits<double>::infinity());
    m_impl->resolutionGrid(grid, resolutions);
}

// GDAL resource setup and raster reconstruction.

ChGeoTiffStack::Impl::Impl(const ChPlanetBody& body) : radiusM_(body.GetRadius()) {
    if (body.GetGeographicSRS().empty()) {
        const std::string& name = body.GetName();
        bodyLonLat_.SetGeogCS(("GCS_" + name).c_str(), ("D_" + name).c_str(), (name + "_Sphere").c_str(), radiusM_, 0.0);
    } else {
        OGRSpatialReference user;
        if (user.SetFromUserInput(body.GetGeographicSRS().c_str()) != OGRERR_NONE) {
            throw std::runtime_error("cannot parse the geographic SRS of body '" + body.GetName() +
                                     "': " + body.GetGeographicSRS());
        }
        if (user.IsGeographic()) {
            bodyLonLat_ = user;
        } else {
            std::unique_ptr<OGRSpatialReference> geog(user.CloneGeogCS());
            if (!geog) {
                throw std::runtime_error("the SRS of body '" + body.GetName() + "' has no geographic base");
            }
            bodyLonLat_ = *geog;
        }
    }
    bodyLonLat_.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
}

void ChGeoTiffStack::Impl::addSource(std::shared_ptr<GeoTIFFLoader> ldr, const ChGeoTiffSource& opt) {
    const std::string file = opt.path.empty() ? std::string("a raster in memory") : opt.path;
    if (opt.nodata) {
        ldr->setNodata(*opt.nodata);
    }

    // Convert stored values to heights above the reference sphere. Nodata pixels keep their sentinel.
    const double bandScale = opt.use_band_scale_offset ? ldr->bandScale() : 1.0;
    const double bandOffset = opt.use_band_scale_offset ? ldr->bandOffset() : 0.0;
    const bool identity = bandScale == 1.0 && bandOffset == 0.0 && opt.scale == 1.0 && opt.offset == 0.0 && !opt.values_are_radii;
    if (!identity) {
        const bool hasNodata = ldr->hasNodata();
        const double nodata = ldr->nodata();
        const double radiusShift = opt.values_are_radii ? radiusM_ : 0.0;
        for (double& v : ldr->elevation()) {
            if (!std::isfinite(v) || (hasNodata && v == nodata)) {
                continue;
            }
            v = (v * bandScale + bandOffset) * opt.scale + opt.offset - radiusShift;
        }
    }

    const bool dsIsGeo = ldr->isGeographic();
    std::unique_ptr<const Projection> toDataset, toLonLat;
    if (!dsIsGeo) {
        const OGRSpatialReference& dsSRS = ldr->srs();
        try {
            toDataset = std::make_unique<Projection>(bodyLonLat_, dsSRS);
            toLonLat = std::make_unique<Projection>(dsSRS, bodyLonLat_);
        } catch (const std::runtime_error&) {
            throw std::runtime_error("cannot transform between the body's geographic SRS and the SRS of " + file);
        }
    }
    // A datum far from the body's radius almost always means data from another body, or heights in the wrong units.
    if (ldr->hasSrs()) {
        OGRErr err = OGRERR_NONE;
        const double semiMajor = ldr->srs().GetSemiMajor(&err);
        if (err == OGRERR_NONE && std::abs(semiMajor - radiusM_) > 0.01 * radiusM_) {
            std::cerr << "[ChGeoTiffStack] warning: " << file << " is on a datum of radius " << semiMajor
                      << " m, but the body radius is " << radiusM_ << " m\n";
        }
    }

    const auto& gt = ldr->geoTransform();
    const Footprint footprint = footprintOf(*ldr, toLonLat.get(), toDataset.get());
    const double metresPerDegree = util::metersPerDegree(radiusM_);
    const double pixelMetres = std::abs(gt[1]) * (dsIsGeo ? metresPerDegree : 1.0);
    Source src{ldr, opt.overlay, pixelMetres / metresPerDegree, (opt.resolution_m > 0 ? opt.resolution_m : pixelMetres) / metresPerDegree,
               footprint.minLon, footprint.maxLon, footprint.minLat, footprint.maxLat,
               dsIsGeo, std::move(toDataset)};
    // Overlays fade to what is under them at their edges and holes. A base source is used to its edges,
    // and gets a mask only if it has holes, so they read as no data instead of the nodata sentinel.
    if (opt.overlay) {
        src.mask = validityMaskOf(*ldr, pixelMetres, opt.min_valid, true, opt.feather_m);
    } else {
        const bool hasNodata = ldr->hasNodata();
        const double nodata = ldr->nodata();
        const auto& d = ldr->elevation();
        const bool holes = std::any_of(d.begin(), d.end(), [&](double v) {
            return !std::isfinite(v) || (hasNodata && v == nodata) || v < opt.min_valid;
        });
        if (holes) {
            src.mask = validityMaskOf(*ldr, pixelMetres, opt.min_valid, false, opt.feather_m);
        }
    }
    sources_.push_back(std::move(src));

    std::cout << "[ChGeoTiffStack] added source: " << file
              << (ldr->hasNodata() ? "  (nodata " + std::to_string(ldr->nodata()) + ")" : "") << '\n';
}

ChGeoTiffStack::Impl::Footprint ChGeoTiffStack::Impl::footprintOf(const GeoTIFFLoader& raster, const Projection* toLonLat,
                                                                  const Projection* toDataset) {
    const auto& gt = raster.geoTransform();
    const double lastColumn = raster.width() - 1, lastRow = raster.height() - 1;

    // Once around the raster's edge. A projection bends it, so its corners alone do not bound it.
    const int steps = toLonLat ? kFootprintStepsPerEdge : 1;
    const std::array<std::array<double, 2>, 5> corners{{{0, 0}, {lastColumn, 0}, {lastColumn, lastRow}, {0, lastRow}, {0, 0}}};
    std::vector<double> lon, lat;
    for (size_t edge = 0; edge + 1 < corners.size(); ++edge) {
        for (int step = 0; step < steps; ++step) {
            const double t = static_cast<double>(step) / steps;
            const double column = corners[edge][0] + t * (corners[edge + 1][0] - corners[edge][0]);
            const double row = corners[edge][1] + t * (corners[edge + 1][1] - corners[edge][1]);
            lon.push_back(gt[0] + column * gt[1] + row * gt[2]);
            lat.push_back(gt[3] + column * gt[4] + row * gt[5]);
        }
    }
    const Footprint wholeBody{-180.0, 180.0, -90.0, 90.0};
    if (toLonLat) {
        if (!toLonLat->transform(static_cast<int>(lon.size()), lon.data(), lat.data()))
            return wholeBody;   // part of the raster is off the body
        // Follow the edge over the dateline without a jump
        for (size_t i = 1; i < lon.size(); ++i) {
            const double turn = std::remainder(lon[i] - lon[i - 1], 360.0);
            if (std::abs(turn) > kMaxFootprintTurnDeg)
                return wholeBody;   // the edge all but meets a pole: no telling on which side it passes
            lon[i] = lon[i - 1] + turn;
        }
    }
    const auto [minLon, maxLon] = std::minmax_element(lon.begin(), lon.end());
    const auto [minLat, maxLat] = std::minmax_element(lat.begin(), lat.end());
    Footprint footprint{*minLon, *maxLon, *minLat, *maxLat};

    // A raster over a pole holds every longitude, up to the pole, which its edge does not show
    if (toDataset) {
        const GeoTransformInverse inverse(gt);
        for (double pole : {-90.0, 90.0}) {
            double x = 0.0, y = pole;
            if (!inverse.valid() || !toDataset->transform(1, &x, &y))
                continue;
            const double column = inverse.col(x, y), row = inverse.row(x, y);
            if (column >= 0 && column <= lastColumn && row >= 0 && row <= lastRow)
                footprint = {-180.0, 180.0, std::min(footprint.minLat, pole), std::max(footprint.maxLat, pole)};
        }
    }
    return footprint;
}

// Chamfer distance transform to the nearest invalid pixel or raster edge, in whole pixels.
ChGeoTiffStack::Impl::ValidityMask ChGeoTiffStack::Impl::validityMaskOf(const GeoTIFFLoader& raster, double pixelMetres,
                                                                      double minValid, bool edgesInvalid, double featherM) {
    const int width = raster.width(), height = raster.height();
    const auto& rasterHeights = raster.elevation();
    const bool hasNodata = raster.hasNodata();
    const double nodata = raster.nodata();
    ValidityMask mask;
    mask.featherPx = static_cast<float>(std::clamp(featherM / std::max(pixelMetres, 1e-3), kMinFeatherPx, kMaxFeatherPx));

    std::vector<int> distanceThirdPixels(static_cast<size_t>(width) * height);   // thirds of a pixel
    auto distanceAt = [&](int x, int y) -> int& { return distanceThirdPixels[static_cast<size_t>(y) * width + x]; };
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const double heightValue = rasterHeights[static_cast<size_t>(y) * width + x];
            const bool invalid = !std::isfinite(heightValue) || (hasNodata && heightValue == nodata) || heightValue < minValid;
            const bool edge = edgesInvalid && (x == 0 || y == 0 || x == width - 1 || y == height - 1);
            if (invalid)
                distanceAt(x, y) = 0;
            else if (edge)
                distanceAt(x, y) = kChamferAxial;
            else
                distanceAt(x, y) = kChamferUnreached;
        }
    }
    // Forward sweep propagates distances from the left and preceding row.
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int& distance = distanceAt(x, y);
            if (x > 0) {
                distance = std::min(distance, distanceAt(x - 1, y) + kChamferAxial);
            }
            if (y > 0) {
                distance = std::min(distance, distanceAt(x, y - 1) + kChamferAxial);
            }
            if (x > 0 && y > 0) {
                distance = std::min(distance, distanceAt(x - 1, y - 1) + kChamferDiagonal);
            }
            if (x + 1 < width && y > 0) {
                distance = std::min(distance, distanceAt(x + 1, y - 1) + kChamferDiagonal);
            }
        }
    }
    // Reverse sweep includes the right and following row, completing the distance estimate.
    for (int y = height - 1; y >= 0; --y) {
        for (int x = width - 1; x >= 0; --x) {
            int& distance = distanceAt(x, y);
            if (x + 1 < width) {
                distance = std::min(distance, distanceAt(x + 1, y) + kChamferAxial);
            }
            if (y + 1 < height) {
                distance = std::min(distance, distanceAt(x, y + 1) + kChamferAxial);
            }
            if (x + 1 < width && y + 1 < height) {
                distance = std::min(distance, distanceAt(x + 1, y + 1) + kChamferDiagonal);
            }
            if (x > 0 && y + 1 < height) {
                distance = std::min(distance, distanceAt(x - 1, y + 1) + kChamferDiagonal);
            }
        }
    }
    mask.distancePx.resize(distanceThirdPixels.size());
    size_t invalidCount = 0;
    for (size_t i = 0; i < distanceThirdPixels.size(); ++i) {
        mask.distancePx[i] = static_cast<unsigned char>(std::min(255, distanceThirdPixels[i] / kChamferAxial));
        if (distanceThirdPixels[i] == 0) {
            ++invalidCount;
        }
    }
    std::cout << "[ChGeoTiffStack]   validity mask: " << width << "x" << height << ", " << (100.0 * invalidCount / distanceThirdPixels.size())
              << "% nodata, feather " << mask.featherPx << " px\n";
    return mask;
}

double ChGeoTiffStack::Impl::edgeBlendWeight(const Source& source, double pixelColumn, double pixelRow) {
    const int width = source.loader->width(), height = source.loader->height();
    if (!(pixelColumn >= 0.0) || !(pixelRow >= 0.0) || pixelColumn >= width - 1 || pixelRow >= height - 1) {
        return 0.0;
    }
    if (source.mask.complete()) {
        return 1.0;
    }
    const int c0 = static_cast<int>(pixelColumn), r0 = static_cast<int>(pixelRow);
    const double tx = pixelColumn - c0, ty = pixelRow - r0;
    auto maskDistance = [&](int c, int r) { return static_cast<double>(source.mask.distancePx[static_cast<size_t>(r) * width + c]); };
    const double distancePixels = (1 - tx) * (1 - ty) * maskDistance(c0, r0) + tx * (1 - ty) * maskDistance(c0 + 1, r0) +
                                  (1 - tx) * ty * maskDistance(c0, r0 + 1) + tx * ty * maskDistance(c0 + 1, r0 + 1);
    // Exclude the two-pixel spline support near holes, then smoothly ramp to full trust.
    // smoothstep01(t) = t*t*(3 - 2*t): zero slope at both ends of the blend.
    const double blendFraction = std::clamp((distancePixels - kFullSupportPx) / std::max(static_cast<double>(source.mask.featherPx) - kFullSupportPx, 1.0), 0.0, 1.0);
    return util::smoothstep01(blendFraction);
}

// Map geographic coordinates, prepare each axis, then interpolate the raster in two passes.
std::optional<ChGeoTiffStack::Impl::RasterSamples> ChGeoTiffStack::Impl::reconstructGrid(const Source& source, const ChGeoGrid& grid) const {
    const auto coordinates = mapToRaster(source, grid);
    if (!coordinates) {
        if (source.isGeographic)
            return std::nullopt;
        return reconstructPointwise(source, grid);
    }
    const auto columns = prepareAxisSamples(coordinates->columns, source.loader->width());
    const auto rows = prepareAxisSamples(coordinates->rows, source.loader->height());
    return interpolateHeights(source, *coordinates, columns, rows);
}

std::optional<RasterCoordinates> ChGeoTiffStack::Impl::mapToRaster(const Source& source, const ChGeoGrid& grid) const {
    const auto [lon0, lat0, stepLon, stepLat, side, spacing] = grid;
    const GeoTransformInverse inverse(source.loader->geoTransform());
    if (!inverse.valid()) {
        return std::nullopt;
    }

    // Each column is shifted on its own: a grid may start short of the raster and reach into it
    std::vector<double> longitudes(side), latitudes(side);
    for (int i = 0; i < side; ++i) {
        const double longitude = lon0 + i * stepLon;
        longitudes[i] = longitude + longitudeShift(source, longitude);
    }
    for (int j = 0; j < side; ++j) {
        latitudes[j] = lat0 + j * stepLat;
    }

    // Raster x of every grid column, raster y of every grid row.
    std::vector<double> pixelColumns(side), pixelRows(side);
    if (source.isGeographic) {
        if (!inverse.axisAligned()) {
            warnNonseparableRaster();
            return std::nullopt;   // rotated raster
        }
        for (int i = 0; i < side; ++i) {
            pixelColumns[i] = inverse.col(longitudes[i], latitudes[0]);
        }
        for (int j = 0; j < side; ++j) {
            pixelRows[j] = inverse.row(longitudes[0], latitudes[j]);
        }
    } else {
        // Transform the first row and column, then check the far corners agree.
        std::vector<double> firstRowX(longitudes), firstRowY(side, latitudes[0]);
        std::vector<double> firstColumnX(side, longitudes[0]), firstColumnY(latitudes);
        double cornerX[2] = {longitudes[side - 1], longitudes[0]}, cornerY[2] = {latitudes[side - 1], latitudes[side - 1]};
        // A point outside the projection's domain is no error here: the samples are then taken one by one
        if (!source.toDataset->transform(side, firstRowX.data(), firstRowY.data()) || !source.toDataset->transform(side, firstColumnX.data(), firstColumnY.data()) ||
            !source.toDataset->transform(2, cornerX, cornerY)) {
            return std::nullopt;
        }
        const double tolerance = kProjectionRelativeTolerance * (std::abs(firstRowX[side - 1] - firstRowX[0]) + std::abs(firstColumnY[side - 1] - firstColumnY[0]) + 1.0);
        const bool separable = std::abs(cornerX[0] - firstRowX[side - 1]) < tolerance && std::abs(cornerY[0] - firstColumnY[side - 1]) < tolerance &&
                               std::abs(cornerX[1] - firstRowX[0]) < tolerance && std::abs(cornerY[1] - firstColumnY[side - 1]) < tolerance;
        if (!separable) {
            return std::nullopt;   // sampled point by point instead
        }
        for (int i = 0; i < side; ++i) {
            pixelColumns[i] = inverse.col(firstRowX[i], firstRowY[0]);
        }
        for (int j = 0; j < side; ++j) {
            pixelRows[j] = inverse.row(firstColumnX[0], firstColumnY[j]);
        }
    }

    return RasterCoordinates{std::move(pixelColumns), std::move(pixelRows)};
}

std::vector<double> ChGeoTiffStack::Impl::weightGrid(const Source& source, const ChGeoGrid& grid) const {
    std::vector<double> weights(static_cast<size_t>(grid.n) * grid.n, 0.0);
    if (const auto coordinates = mapToRaster(source, grid)) {
        for (int j = 0; j < grid.n; ++j)
            for (int i = 0; i < grid.n; ++i)
                weights[static_cast<size_t>(j) * grid.n + i] = edgeBlendWeight(source, coordinates->columns[i], coordinates->rows[j]);
    } else if (!source.isGeographic) {
        std::vector<double> x(weights.size()), y(weights.size());
        project(source, grid, x, y);
        const GeoTransformInverse inverse(source.loader->geoTransform());
        for (size_t k = 0; inverse.valid() && k < weights.size(); ++k)
            weights[k] = edgeBlendWeight(source, inverse.col(x[k], y[k]), inverse.row(x[k], y[k]));
    }
    return weights;
}

void ChGeoTiffStack::Impl::project(const Source& source, const ChGeoGrid& grid, std::vector<double>& x, std::vector<double>& y) const {
    if (!projectAboutPole(source, grid, x, y))
        projectEach(source, grid, x, y);
}

void ChGeoTiffStack::Impl::projectEach(const Source& source, const ChGeoGrid& grid, std::vector<double>& x, std::vector<double>& y) const {
    const size_t count = x.size();
    std::vector<int> transformed(count, 0);
    for (int j = 0; j < grid.n; ++j) {
        for (int i = 0; i < grid.n; ++i) {
            const size_t k = static_cast<size_t>(j) * grid.n + i;
            x[k] = grid.lon0 + i * grid.step_lon;
            y[k] = std::clamp(grid.lat0 + j * grid.step_lat, -90.0, 90.0);
        }
    }
    source.toDataset->transform(static_cast<int>(count), x.data(), y.data(), transformed.data());
    for (size_t k = 0; k < count; ++k) {
        if (!transformed[k])
            x[k] = y[k] = std::numeric_limits<double>::quiet_NaN();
    }
}

bool ChGeoTiffStack::Impl::projectAboutPole(const Source& source, const ChGeoGrid& grid, std::vector<double>& x, std::vector<double>& y) const {
    const int side = grid.n;
    const double lastLon = grid.lon0 + (side - 1) * grid.step_lon;
    const auto latitude = [&](int j) { return std::clamp(grid.lat0 + j * grid.step_lat, -90.0, 90.0); };

    // The first column, the far ends of the first and last rows, and the pole nearer to the grid
    std::vector<double> px(side + 3, grid.lon0), py(side + 3);
    for (int j = 0; j < side; ++j)
        py[j] = latitude(j);
    px[side] = px[side + 1] = lastLon;
    py[side] = latitude(0);
    py[side + 1] = latitude(side - 1);
    py[side + 2] = latitude(side / 2) < 0 ? -90.0 : 90.0;
    if (!source.toDataset->transform(side + 3, px.data(), py.data()))
        return false;
    const double poleX = px[side + 2], poleY = py[side + 2];
    const double extent = std::hypot(px[side - 1] - px[0], py[side - 1] - py[0]) + std::hypot(px[side] - px[0], py[side] - py[0]);
    const double tolerance = kProjectionRelativeTolerance * (extent + 1.0);

    // Longitude turns one way about the one pole and the other way about the other, or a raster may be mirrored
    for (double sense : {1.0, -1.0}) {
        const auto turned = [&](int j, double cosine, double sine, double& outX, double& outY) {
            const double dx = px[j] - poleX, dy = py[j] - poleY;
            outX = poleX + cosine * dx - sine * dy;
            outY = poleY + sine * dx + cosine * dy;
        };
        const auto meets = [&](int j, int corner) {
            const double angle = sense * util::deg2rad(lastLon - grid.lon0);
            double cornerX, cornerY;
            turned(j, std::cos(angle), std::sin(angle), cornerX, cornerY);
            return std::hypot(cornerX - px[corner], cornerY - py[corner]) < tolerance;
        };
        if (!meets(0, side) || !meets(side - 1, side + 1))
            continue;
        for (int i = 0; i < side; ++i) {
            const double angle = sense * util::deg2rad(i * grid.step_lon);
            const double cosine = std::cos(angle), sine = std::sin(angle);
            for (int j = 0; j < side; ++j) {
                const size_t k = static_cast<size_t>(j) * side + i;
                turned(j, cosine, sine, x[k], y[k]);
            }
        }
        return true;
    }
    return false;
}

ChGeoTiffStack::Impl::RasterSamples ChGeoTiffStack::Impl::reconstructPointwise(const Source& source, const ChGeoGrid& grid) const {
    const auto [lon0, lat0, stepLon, stepLat, side, spacing] = grid;
    const size_t count = static_cast<size_t>(side) * side;
    RasterSamples result{std::vector<double>(count, 0.0), std::vector<double>(count, 0.0)};
    const GeoTransformInverse inverse(source.loader->geoTransform());
    if (!inverse.valid()) {
        return result;
    }
    std::vector<double> x(count), y(count);
    project(source, grid, x, y);
#pragma omp parallel for schedule(static) if (count >= util::kParallelMinSamples)
    for (int j = 0; j < side; ++j) {
        const double latitude = lat0 + j * stepLat;
        if (latitude < -90.0 || latitude > 90.0)
            continue;
        for (int i = 0; i < side; ++i) {
            const size_t k = static_cast<size_t>(j) * side + i;
            if (!std::isfinite(x[k]) || !std::isfinite(y[k]))
                continue;
            const RasterSample sample = sampleAt(source, inverse.col(x[k], y[k]), inverse.row(x[k], y[k]));
            result.elevations[k] = sample.elevation;
            result.blendWeights[k] = sample.blendWeight;
        }
    }
    return result;
}

ChGeoTiffStack::Impl::RasterSample ChGeoTiffStack::Impl::sampleAt(const Source& source, double pixelColumn, double pixelRow) {
    const double weight = edgeBlendWeight(source, pixelColumn, pixelRow);
    if (!(weight > 0.0))
        return {};
    const int width = source.loader->width(), height = source.loader->height();
    const auto& rasterHeights = source.loader->elevation();
    const int baseColumn = static_cast<int>(std::floor(pixelColumn)), baseRow = static_cast<int>(std::floor(pixelRow));
    const auto columnWeights = bsplineWeights(pixelColumn - baseColumn), rowWeights = bsplineWeights(pixelRow - baseRow);
    double sum = 0.0;
    for (int rowTap = 0; rowTap < kSplineTaps; ++rowTap) {
        const double* rasterRow = &rasterHeights[static_cast<size_t>(std::clamp(baseRow - 1 + rowTap, 0, height - 1)) * width];
        double along = 0.0;
        for (int columnTap = 0; columnTap < kSplineTaps; ++columnTap)
            along += columnWeights[columnTap] * rasterRow[std::clamp(baseColumn - 1 + columnTap, 0, width - 1)];
        sum += rowWeights[rowTap] * along;
    }
    return {sum, weight};
}

std::optional<ChGeoTiffStack::Impl::Pixel> ChGeoTiffStack::Impl::pixelAt(const Source& source, double lon, double lat) const {
    const GeoTransformInverse inverse(source.loader->geoTransform());
    if (!inverse.valid())
        return std::nullopt;
    double x = lon + longitudeShift(source, lon), y = lat;
    if (source.isGeographic) {
        if (!inverse.axisAligned()) {
            warnNonseparableRaster();
            return std::nullopt;
        }
    } else {
        // A point outside the projection's domain is no error: the raster just does not cover it
        if (!source.toDataset->transform(1, &x, &y))
            return std::nullopt;
    }
    return Pixel{inverse.col(x, y), inverse.row(x, y)};
}

ChGeoTiffStack::Impl::RasterSample ChGeoTiffStack::Impl::samplePoint(const Source& source, double lon, double lat) const {
    const auto pixel = pixelAt(source, lon, lat);
    return pixel ? sampleAt(source, pixel->column, pixel->row) : RasterSample{};
}

double ChGeoTiffStack::Impl::weightAt(const Source& source, double lon, double lat) const {
    const auto pixel = pixelAt(source, lon, lat);
    return pixel ? edgeBlendWeight(source, pixel->column, pixel->row) : 0.0;
}

ChGeoTiffStack::Impl::RasterSamples ChGeoTiffStack::Impl::interpolateHeights(
    const Source& source, const RasterCoordinates& coordinates, const AxisSamples& columns, const AxisSamples& rows) const {
    const int side = static_cast<int>(coordinates.columns.size());
    const size_t count = static_cast<size_t>(side) * side;
    RasterSamples result{std::vector<double>(count, 0.0), std::vector<double>(count, 0.0)};
    if (!columns.hasCoverage() || !rows.hasCoverage())
        return result;

    // Horizontal pass: reuse each interpolated raster row across all output rows that need it.
    const int rasterWidth = source.loader->width();
    const auto& rasterHeights = source.loader->elevation();
    const int rasterRows = rows.lastPixel - rows.firstPixel + 1;
    std::vector<double> rowInterpolatedHeights(static_cast<size_t>(rasterRows) * side);
#pragma omp parallel for schedule(static) if (rowInterpolatedHeights.size() >= util::kParallelMinSamples)
    for (int row = 0; row < rasterRows; ++row) {
        const double* rasterRow = &rasterHeights[static_cast<size_t>(rows.firstPixel + row) * rasterWidth];
        double* outputRow = &rowInterpolatedHeights[static_cast<size_t>(row) * side];
        for (int column = 0; column < side; ++column) {
            double height = 0.0;
            for (int tap = 0; tap < kSplineTaps; ++tap)
                height += columns.weights[column][tap] * rasterRow[columns.pixels[column][tap]];
            outputRow[column] = columns.valid[column] ? height : 0.0;
        }
    }

    // Vertical pass: combine four intermediate rows, then discard samples unsupported by valid data.
#pragma omp parallel for schedule(static) if (count >= util::kParallelMinSamples)
    for (int row = 0; row < side; ++row) {
        if (!rows.valid[row])
            continue;
        const auto& weights = rows.weights[row];
        std::array<const double*, kSplineTaps> sampledRows;
        for (int tap = 0; tap < kSplineTaps; ++tap)
            sampledRows[tap] = &rowInterpolatedHeights[static_cast<size_t>(rows.pixels[row][tap] - rows.firstPixel) * side];
        double* outputHeights = &result.elevations[static_cast<size_t>(row) * side];
        double* blendWeights = &result.blendWeights[static_cast<size_t>(row) * side];
        // Keep validity separate from interpolation so the arithmetic loop can vectorize.
        for (int column = 0; column < side; ++column) {
            if (columns.valid[column])
                blendWeights[column] = edgeBlendWeight(source, coordinates.columns[column], coordinates.rows[row]);
        }
        for (int column = 0; column < side; ++column) {
            const double height = weights[0] * sampledRows[0][column] + weights[1] * sampledRows[1][column] +
                                  weights[2] * sampledRows[2][column] + weights[3] * sampledRows[3][column];
            outputHeights[column] = blendWeights[column] > 0.0 ? height : 0.0;
        }
    }
    return result;
}

}  // namespace planet
}  // namespace chrono
