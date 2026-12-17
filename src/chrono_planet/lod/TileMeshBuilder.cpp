#include "chrono_planet/lod/TileMeshBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/ChLevelOfDetail.h"
#include "chrono_planet/ChPlanetSurface.h"

namespace chrono {
namespace planet {

namespace {

// Vertex v of a flat array of x, y, z triples.
ChVector3d at(const std::vector<double>& xyz, size_t v) {
    return ChVector3d(xyz[v * 3], xyz[v * 3 + 1], xyz[v * 3 + 2]);
}

// The direction of a vector, or the vector itself if it is too short to have one.
ChVector3d unit(const ChVector3d& v) {
    const double length = v.Length();
    return length > 1e-8 ? ChVector3d(v.x() / length, v.y() / length, v.z() / length) : v;
}

// A rectangle of so many cells per side, grown by one cell on every side.
TileBounds withRing(const TileBounds& bounds, int cellsPerSide) {
    const double factor = 1.0 + 2.0 / cellsPerSide;
    TileBounds result = bounds;
    result.halfWidthDeg *= factor;
    result.halfHeightDeg *= factor;
    return result;
}

// The samples of a grid inside its outermost ring, for a grid of `side` samples a side.
std::vector<double> withoutRing(const std::vector<double>& samples, int side, int componentsPerSample) {
    std::vector<double> inner;
    inner.reserve(static_cast<size_t>(side - 2) * (side - 2) * componentsPerSample);
    for (int row = 1; row + 1 < side; ++row) {
        const auto first = samples.begin() + (static_cast<std::ptrdiff_t>(row) * side + 1) * componentsPerSample;
        inner.insert(inner.end(), first, first + static_cast<std::ptrdiff_t>(side - 2) * componentsPerSample);
    }
    return inner;
}

// Height of a cartesian point above a sphere of the given radius, meters.
double elevationOf(double x, double y, double z, double sphereRadiusM) {
    return std::sqrt(x * x + y * y + z * z) - sphereRadiusM;
}

// A border vertex lowered by depth meters toward the planet center.
ChVector3d skirtVertex(const ChVector3d& p, double depth) {
    const double r = p.Length();
    if (r < 1e-6) {
        return p;
    }
    const double s = (r - depth) / r;
    return ChVector3d(p.x() * s, p.y() * s, p.z() * s);
}

// The surface on a (divisions+1)^2 grid over a rectangle, row-major south to north.
struct SurfaceGrid {
    std::vector<double> positionsM;  // planet-centered, packed xyz
    std::vector<double> changesM;    // what the dynamic filters add to the heights
};

// Heights in meters above the reference sphere, with the relief filtered to the grid's own spacing on the ground.
// staticHeights, if given, caches the surface's static stage: an empty vector is filled with it, a filled one is used
// instead of recomputing it, so only the dynamic filters run again.
std::vector<double> elevationGrid(const TileBounds& b, int divisions, const ChPlanetSurface& surface, std::vector<double>* staticHeights, std::vector<double>& changesM) {
    const int n = divisions + 1;
    const size_t count = static_cast<size_t>(n) * n;
    const double stepLon = 2.0 * b.halfWidthDeg / divisions, stepLat = 2.0 * b.halfHeightDeg / divisions;
    const double startLat = b.centerLatDeg - b.halfHeightDeg;

    // Heights on the surface. The DEM sees the unwrapped origin; the surface wraps it for the relief.
    // The relief's spacing is the step in latitude, the same for every tile of a level wherever it lies: neighbors then
    // agree on the heights they share, and a physics query at the level's zoom gives them too.
    const ChGeoGrid grid{b.centerLonDeg - b.halfWidthDeg, startLat, stepLon, stepLat, n, stepLat};
    std::vector<double> uncached;
    std::vector<double>& statics = staticHeights ? *staticHeights : uncached;
    if (statics.size() != count)
        surface.GetStaticElevationGrid(grid, statics);
    std::vector<double> heights = statics;
    surface.ApplyDynamicFilters(grid, heights);
    changesM.resize(count);
    for (size_t k = 0; k < count; ++k)
        changesM[k] = heights[k] - statics[k];
    return heights;
}

SurfaceGrid sampleSurface(const TileBounds& b, int divisions, const ChPlanetSurface& surface, std::vector<double>* staticHeights) {
    const int n = divisions + 1;
    const size_t count = static_cast<size_t>(n) * n;
    const double stepLon = 2.0 * b.halfWidthDeg / divisions, stepLat = 2.0 * b.halfHeightDeg / divisions;
    const double startLon = util::wrapLongitude(b.centerLonDeg - b.halfWidthDeg), startLat = b.centerLatDeg - b.halfHeightDeg;

    SurfaceGrid grid;
    const auto elev = elevationGrid(b, divisions, surface, staticHeights, grid.changesM);

    // Trig of the grid's longitudes and latitudes.
    std::vector<double> cosLon(n), sinLon(n), cosLat(n), sinLat(n);
    for (int i = 0; i < n; ++i) {
        const double lam = util::deg2rad(util::wrapLongitude(startLon + i * stepLon));
        cosLon[i] = std::cos(lam);
        sinLon[i] = std::sin(lam);
    }
    for (int j = 0; j < n; ++j) {
        const double phi = util::deg2rad(startLat + j * stepLat);
        cosLat[j] = std::cos(phi);
        sinLat[j] = std::sin(phi);
    }

    const double radiusM = surface.GetBody().GetRadius();
    std::vector<double>& outPos = grid.positionsM;
    outPos.resize(count * 3);
    {
#pragma omp parallel for schedule(static) if (count >= util::kParallelMinSamples)
        for (int j = 0; j < n; ++j) {
            const double cp = cosLat[j], sp = sinLat[j];
            for (int i = 0; i < n; ++i) {
                const size_t v = static_cast<size_t>(j) * n + i;
                const double r = radiusM + elev[v], rcp = r * cp;   // == pointOnSphere(lon_i, lat_j, r)
                outPos[v * 3] = rcp * cosLon[i];
                outPos[v * 3 + 1] = rcp * sinLon[i];
                outPos[v * 3 + 2] = r * sp;
            }
        }
    }
    return grid;
}

}  // namespace

ChTileMesh TileMeshBuilder::build(const TileBounds& bounds, int level, const TileBounds* parentBounds, TileHeightCache* cache) const {
    const int divisions = ChLevelOfDetail::GetDivisions(level);
    const auto fine = sampleFineGrid(bounds, divisions, *surface_, cache ? &cache->fine : nullptr);
    const auto parent = parentBounds ? std::make_optional(sampleParentLattice(bounds, *parentBounds, level, *surface_, cache ? &cache->parent : nullptr)) : std::nullopt;
    const auto geometry = summarizeGeometry(fine.positionsM, surface_->GetBody().GetRadius());
    const double skirtDepthM = skirtDepthForLevel(level);
    ChTileMesh mesh;
    mesh.level = level;
    mesh.west = bounds.centerLonDeg - bounds.halfWidthDeg;
    mesh.south = bounds.centerLatDeg - bounds.halfHeightDeg;
    mesh.width = 2.0 * bounds.halfWidthDeg;
    mesh.height = 2.0 * bounds.halfHeightDeg;
    mesh.center = geometry.centerM;
    mesh.min_elevation = geometry.minElevationM;
    mesh.max_elevation = geometry.maxElevationM;
    mesh.radius = boundingRadiusM(fine.positionsM, geometry.centerM, skirtDepthM);
    mesh.vertices = packVertices(fine, parent, geometry.centerM, skirtDepthM);
    mesh.changes = packChanges(fine, parent);
    return mesh;
}

double TileMeshBuilder::skirtDepthForLevel(int level) {
    // Walls stay deeper than the sag a coarser neighbor's T-junctions open.
    static constexpr double depthByLevel[] = {2000.0, 1000.0, 500.0, 250.0, 150.0, 80.0, 70.0, 50.0, 30.0, 20.0};
    constexpr int count = sizeof(depthByLevel) / sizeof(depthByLevel[0]);
    return depthByLevel[std::clamp(level, 0, count - 1)];
}

TileMeshBuilder::FineGrid TileMeshBuilder::sampleFineGrid(const TileBounds& bounds, int divisions, const ChPlanetSurface& surface, std::vector<double>* cache) {
    FineGrid grid;
    grid.side = divisions + 1;
    // Sampled one ring of cells wider than the tile, so the normals along its border see the ground on both sides and
    // match those of the tile next to it.
    const int ringSide = grid.side + 2;
    const auto sampled = sampleSurface(withRing(bounds, divisions), divisions + 2, surface, cache);
    grid.positionsM = withoutRing(sampled.positionsM, ringSide, 3);
    grid.slopes = withoutRing(slopesFor(sampled.positionsM, ringSide), ringSide, 2);
    grid.changesM = withoutRing(sampled.changesM, ringSide, 1);
    grid.uv.resize(static_cast<size_t>(grid.side) * grid.side * 2);
    for (int row = 0; row < grid.side; ++row) {
        for (int column = 0; column < grid.side; ++column) {
            const size_t vertex = static_cast<size_t>(row) * grid.side + column;
            grid.uv[vertex * 2] = static_cast<float>(static_cast<double>(column) / divisions);
            grid.uv[vertex * 2 + 1] = static_cast<float>(static_cast<double>(row) / divisions);
        }
    }
    return grid;
}

// The lattice covers the tile's quarter of the parent, or all of the parent where the tile is one of two halves: either
// way as many parent cells wide as tall, which is what the surface samples.
TileMeshBuilder::ParentLattice TileMeshBuilder::sampleParentLattice(const TileBounds& bounds, const TileBounds& parentBounds, int level,
                                                                    const ChPlanetSurface& surface, std::vector<double>* cache) {
    const int divisions = ChLevelOfDetail::GetDivisions(level), parentDivisions = ChLevelOfDetail::GetDivisions(level - 1);
    const bool isHalf = bounds.halfWidthDeg > 0.75 * parentBounds.halfWidthDeg;
    ParentLattice parent;
    const int cells = isHalf ? parentDivisions : parentDivisions / 2;
    parent.side = cells + 3;
    parent.fineRowsPerCell = 2 * divisions / parentDivisions;
    parent.fineColumnsPerCell = isHalf ? divisions / parentDivisions : parent.fineRowsPerCell;
    parent.firstRow = 1 + (isHalf && bounds.centerLatDeg > parentBounds.centerLatDeg ? parentDivisions / 2 : 0);
    auto sampled = sampleSurface(withRing(isHalf ? parentBounds : bounds, cells), cells + 2, surface, cache);
    parent.positionsM = std::move(sampled.positionsM);
    parent.changesM = std::move(sampled.changesM);
    parent.slopes = slopesFor(parent.positionsM, parent.side);
    return parent;
}

TileMeshBuilder::GeometrySummary TileMeshBuilder::summarizeGeometry(const std::vector<double>& positionsM, double sphereRadiusM) {
    const size_t gridCount = positionsM.size() / 3;
    double cx = 0, cy = 0, cz = 0, maxElev = -1e30, minElev = 1e30;
    for (size_t v = 0; v < gridCount; ++v) {
        cx += positionsM[v * 3];
        cy += positionsM[v * 3 + 1];
        cz += positionsM[v * 3 + 2];
        const double e = elevationOf(positionsM[v * 3], positionsM[v * 3 + 1], positionsM[v * 3 + 2], sphereRadiusM);
        maxElev = std::max(maxElev, e);
        minElev = std::min(minElev, e);
    }
    return {ChVector3d(cx / double(gridCount), cy / double(gridCount), cz / double(gridCount)), minElev, maxElev};
}

std::vector<size_t> TileMeshBuilder::vertexSamples(int side) {
    const size_t n = side;
    std::vector<size_t> samples(n * n);
    std::iota(samples.begin(), samples.end(), size_t(0));
    samples.reserve(n * n + 4 * n);
    for (size_t k = 0; k < n; ++k)
        samples.push_back(k);  // south row
    for (size_t k = 0; k < n; ++k)
        samples.push_back((n - 1) * n + k);  // north row
    for (size_t k = 0; k < n; ++k)
        samples.push_back(k * n);  // west column
    for (size_t k = 0; k < n; ++k)
        samples.push_back(k * n + (n - 1));  // east column
    return samples;
}

std::vector<ChTileVertex> TileMeshBuilder::packVertices(const FineGrid& fine, const std::optional<ParentLattice>& parent,
                                                         const ChVector3d& centerM, double skirtDepthM) {
    const auto samples = vertexSamples(fine.side);
    const size_t gridCount = static_cast<size_t>(fine.side) * fine.side;
    std::vector<ChTileVertex> vertices;
    vertices.reserve(samples.size());
    for (size_t sample : samples) {
        const int row = static_cast<int>(sample) / fine.side, column = static_cast<int>(sample) % fine.side;
        ChVector3d positionM = at(fine.positionsM, sample), parentPositionM = parentPositionAt(fine, parent, row, column);
        if (vertices.size() >= gridCount) {
            positionM = skirtVertex(positionM, skirtDepthM);
            parentPositionM = skirtVertex(parentPositionM, skirtDepthM);
        }
        vertices.push_back(vertexAt(fine, sample, positionM - centerM, parentPositionM - centerM, parentSlopeAt(fine, parent, row, column)));
    }
    return vertices;
}

std::vector<ChTileMesh::Change> TileMeshBuilder::packChanges(const FineGrid& fine, const std::optional<ParentLattice>& parent) {
    auto none = [](const std::vector<double>& changesM) { return std::all_of(changesM.begin(), changesM.end(), [](double change) { return change == 0; }); };
    if (none(fine.changesM) && (!parent || none(parent->changesM)))
        return {};
    std::vector<ChTileMesh::Change> changes;
    for (size_t sample : vertexSamples(fine.side)) {
        const int row = static_cast<int>(sample) / fine.side, column = static_cast<int>(sample) % fine.side;
        const double own = fine.changesM[sample];
        changes.push_back({static_cast<float>(own), static_cast<float>(parent ? parentComponentAt(*parent, parent->changesM, 1, row, column, 0) : own)});
    }
    return changes;
}

double TileMeshBuilder::boundingRadiusM(const std::vector<double>& positionsM, const ChVector3d& centerM, double skirtDepthM) {
    double radiusSquaredM2 = 0.0;
    for (size_t vertex = 0; vertex < positionsM.size() / 3; ++vertex) {
        const double dx = positionsM[vertex * 3] - centerM.x();
        const double dy = positionsM[vertex * 3 + 1] - centerM.y();
        const double dz = positionsM[vertex * 3 + 2] - centerM.z();
        radiusSquaredM2 = std::max(radiusSquaredM2, dx * dx + dy * dy + dz * dz);
    }
    return std::sqrt(radiusSquaredM2) + skirtDepthM;
}

// Area-weighted face normals accumulated on a (side x side) grid.
std::vector<double> TileMeshBuilder::smoothNormals(const std::vector<double>& positionsM, int side) {
    std::vector<double> out;
    out.assign(static_cast<size_t>(side) * side * 3, 0.0);
    for (int j = 0; j + 1 < side; ++j) {
        for (int i = 0; i + 1 < side; ++i) {
            const size_t tl = static_cast<size_t>(j) * side + i, tr = tl + 1, bl = tl + side, br = bl + 1;
            const size_t tris[2][3] = {{tl, bl, tr}, {tr, bl, br}};
            for (const auto& t : tris) {
                const ChVector3d a = at(positionsM, t[0]);
                // j grows north, i grows east.
                const ChVector3d faceNormal = Vcross(at(positionsM, t[2]) - a, at(positionsM, t[1]) - a);
                for (size_t k : t) {
                    out[k * 3] += faceNormal.x();
                    out[k * 3 + 1] += faceNormal.y();
                    out[k * 3 + 2] += faceNormal.z();
                }
            }
        }
    }
    for (size_t v = 0; v < out.size() / 3; ++v) {
        const ChVector3d normal = unit(at(out, v));
        out[v * 3] = normal.x();
        out[v * 3 + 1] = normal.y();
        out[v * 3 + 2] = normal.z();
    }
    return out;
}

// A normal expressed as east/north rise over its own up component.
TileMeshBuilder::Slope2 TileMeshBuilder::slopeAt(const ChVector3d& positionM, const ChVector3d& normal) {
    // East, north and up at the position, with +x as east on the polar axis
    const ChVector3d up = unit(positionM);
    ChVector3d east = Vcross(ChVector3d(0.0, 0.0, 1.0), up);
    east = Vdot(east, east) > 1e-8 ? unit(east) : ChVector3d(1.0, 0.0, 0.0);
    const ChVector3d north = Vcross(up, east);
    const double upComponent = std::max(Vdot(normal, up), 0.05);
    return {Vdot(normal, east) / upComponent, Vdot(normal, north) / upComponent};
}

// Per-vertex slope of the smoothed grid normal.
std::vector<double> TileMeshBuilder::slopesFor(const std::vector<double>& positionsM, int side) {
    std::vector<double> outSlope2;
    const auto normals = smoothNormals(positionsM, side);
    const size_t count = static_cast<size_t>(side) * side;
    outSlope2.resize(count * 2);
    for (size_t v = 0; v < count; ++v) {
        const Slope2 slope = slopeAt(at(positionsM, v), at(normals, v));
        outSlope2[v * 2] = slope.east;
        outSlope2[v * 2 + 1] = slope.north;
    }
    return outSlope2;
}

ChVector3d TileMeshBuilder::parentPositionAt(const FineGrid& fine, const std::optional<ParentLattice>& parent, int row, int column) {
    if (!parent) {
        return at(fine.positionsM, static_cast<size_t>(row) * fine.side + column);
    }
    return ChVector3d(parentComponentAt(*parent, parent->positionsM, 3, row, column, 0), parentComponentAt(*parent, parent->positionsM, 3, row, column, 1),
                      parentComponentAt(*parent, parent->positionsM, 3, row, column, 2));
}

TileMeshBuilder::Slope2 TileMeshBuilder::parentSlopeAt(const FineGrid& fine, const std::optional<ParentLattice>& parent, int row, int column) {
    if (!parent) {
        const size_t offset = (static_cast<size_t>(row) * fine.side + column) * 2;
        return {fine.slopes[offset], fine.slopes[offset + 1]};
    }
    return {parentComponentAt(*parent, parent->slopes, 2, row, column, 0),
            parentComponentAt(*parent, parent->slopes, 2, row, column, 1)};
}

// On the two triangles the parent's mesh draws the cell with, split from its north-west to its south-east corner, so a
// tile in its parent's shape is the parent's surface.
double TileMeshBuilder::parentComponentAt(const ParentLattice& parent, const std::vector<double>& samples, int componentsPerSample,
                                             int row, int column, int component) {
    const int southRow = row / parent.fineRowsPerCell, westColumn = column / parent.fineColumnsPerCell;   // parent cell
    const double north = double(row % parent.fineRowsPerCell) / parent.fineRowsPerCell,
                 east = double(column % parent.fineColumnsPerCell) / parent.fineColumnsPerCell;   // place in the cell
    auto corner = [&](int up, int right) {
        return samples[(static_cast<size_t>(parent.firstRow + southRow + up) * parent.side + (1 + westColumn + right)) * componentsPerSample + component];
    };
    if (north + east <= 1.0) {
        return corner(0, 0) * (1.0 - north - east) + corner(0, 1) * east + corner(1, 0) * north;
    }
    return corner(1, 1) * (north + east - 1.0) + corner(0, 1) * (1.0 - north) + corner(1, 0) * (1.0 - east);
}

ChTileVertex TileMeshBuilder::vertexAt(const FineGrid& fine, size_t sample, const ChVector3d& positionM,
                                       const ChVector3d& parentPositionM, Slope2 parentSlope) {
    auto f = [](double value) { return static_cast<float>(value); };
    return {{f(positionM.x()), f(positionM.y()), f(positionM.z())},
            {f(fine.slopes[sample * 2]), f(fine.slopes[sample * 2 + 1])},
            {fine.uv[sample * 2], fine.uv[sample * 2 + 1]},
            {f(parentPositionM.x()), f(parentPositionM.y()), f(parentPositionM.z())},
            {f(parentSlope.east), f(parentSlope.north)}};
}

}  // namespace planet
}  // namespace chrono
