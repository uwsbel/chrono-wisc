#include "chrono_planet/lod/TileMeshBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>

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

// A tile's rectangle scaled about its center.
TileBounds expanded(const TileBounds& bounds, double factor) {
    TileBounds result = bounds;
    result.halfWidthDeg *= factor;
    result.halfHeightDeg *= factor;
    return result;
}

// Where a tile lies in the texture of the whole body: its south-west corner and its size, each in [0, 1].
void textureBounds(const TileBounds& b, double* origin, double* size) {
    origin[0] = (b.centerLonDeg - b.halfWidthDeg + 180.0) / 360.0;
    origin[1] = (b.centerLatDeg - b.halfHeightDeg + 90.0) / 180.0;
    size[0] = 2.0 * b.halfWidthDeg / 360.0;
    size[1] = 2.0 * b.halfHeightDeg / 180.0;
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

// Heights in meters above the reference sphere on a (divisions+1)^2 grid over b, row-major south to north, with the
// relief filtered to the grid's own spacing on the ground. staticHeights, if given, caches the surface's static stage:
// an empty vector is filled with it, a filled one is used instead of recomputing it, so only the dynamic filters run
// again.
std::vector<double> elevationGrid(const TileBounds& b, int divisions, const ChPlanetSurface& surface, std::vector<double>* staticHeights) {
    const int n = divisions + 1;
    const size_t count = static_cast<size_t>(n) * n;
    const double stepLon = 2.0 * b.halfWidthDeg / divisions, stepLat = 2.0 * b.halfHeightDeg / divisions;
    const double startLat = b.centerLatDeg - b.halfHeightDeg;

    // Heights on the surface. The DEM sees the unwrapped origin; the surface wraps it for the relief.
    // The relief's spacing is an angle on the body: the grid's coarser step on the ground. A tile as many degrees wide
    // as tall is coarser in latitude, and that step equals its step in longitude. One split north and south only is
    // wider in degrees, and its step in longitude is shortened by the cosine of its latitude.
    const double stepLonOnGround = stepLon * std::cos(util::deg2rad(b.centerLatDeg));
    const double spacingDeg = std::max(stepLat, std::min(stepLon, stepLonOnGround));
    const ChGeoGrid grid{b.centerLonDeg - b.halfWidthDeg, startLat, stepLon, stepLat, n, spacingDeg};
    std::vector<double> heights;
    if (!staticHeights) {
        surface.GetElevationGrid(grid, heights);
        return heights;
    }
    if (staticHeights->size() == count) {
        heights = *staticHeights;
    } else {
        surface.GetStaticElevationGrid(grid, heights);
        *staticHeights = heights;
    }
    surface.ApplyDynamicFilters(grid, heights);

    return heights;
}

// Planet-centered positions (packed xyz, meters) of the surface on the grid of elevationGrid.
std::vector<double> cartesianGrid(const TileBounds& b, int divisions, const ChPlanetSurface& surface, std::vector<double>* staticHeights) {
    const int n = divisions + 1;
    const size_t count = static_cast<size_t>(n) * n;
    const double stepLon = 2.0 * b.halfWidthDeg / divisions, stepLat = 2.0 * b.halfHeightDeg / divisions;
    const double startLon = util::wrapLongitude(b.centerLonDeg - b.halfWidthDeg), startLat = b.centerLatDeg - b.halfHeightDeg;

    const auto elev = elevationGrid(b, divisions, surface, staticHeights);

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
    std::vector<double> outPos(count * 3);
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
    return outPos;
}

}  // namespace

ChTileMesh TileMeshBuilder::build(const TileBounds& bounds, int level, TileHeightCache* cache) const {
    const int divisions = ChLevelOfDetail::GetDivisions(level);
    const auto fine = sampleFineGrid(bounds, divisions, *surface_, cache ? &cache->fine : nullptr);
    const auto parent = sampleParentLattice(bounds, level, divisions, *surface_, cache ? &cache->parent : nullptr);
    const auto geometry = summarizeGeometry(fine.positionsM, surface_->GetBody().GetRadius());
    const double skirtDepthM = skirtDepthForLevel(level);
    ChTileMesh mesh;
    mesh.level = level;
    mesh.centerX = geometry.centerM.x();
    mesh.centerY = geometry.centerM.y();
    mesh.centerZ = geometry.centerM.z();
    mesh.minElevation = geometry.minElevationM;
    mesh.maxElevation = geometry.maxElevationM;
    mesh.radius = boundingRadiusM(fine.positionsM, geometry.centerM, skirtDepthM);
    textureBounds(bounds, mesh.uvMin, mesh.uvSize);
    mesh.vertexData = packVertices(fine, parent, geometry.centerM, skirtDepthM);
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
    {
        grid.positionsM = cartesianGrid(bounds, divisions, surface, cache);
        grid.uv.resize(static_cast<size_t>(grid.side) * grid.side * 2);
        for (int row = 0; row < grid.side; ++row) {
            for (int column = 0; column < grid.side; ++column) {
                const size_t vertex = static_cast<size_t>(row) * grid.side + column;
                grid.uv[vertex * 2] = static_cast<float>(static_cast<double>(column) / divisions);
                grid.uv[vertex * 2 + 1] = static_cast<float>(static_cast<double>(row) / divisions);
            }
        }
    }
    {
        grid.slopes = slopesFor(grid.positionsM, grid.side);
    }
    return grid;
}

// The parent's lattice, one ring of cells wider than this tile, so every fine vertex has a parent cell.
std::optional<TileMeshBuilder::ParentLattice> TileMeshBuilder::sampleParentLattice(const TileBounds& bounds,
                                                                                    int level,
                                                                                    int divisions,
                                                                                    const ChPlanetSurface& surface,
                                                                                    std::vector<double>* cache) {
    const int parentDivisions = level > 0 ? ChLevelOfDetail::GetDivisions(level - 1) / 2 : 0;   // parent cells across this tile
    if (parentDivisions < 1) {
        return std::nullopt;
    }
    ParentLattice parent;
    parent.divisions = parentDivisions;
    parent.fineCellsPerCell = divisions / parentDivisions;   // fine cells per parent cell
    const TileBounds ring = expanded(bounds, 1.0 + 2.0 / parent.divisions);
    parent.side = parent.divisions + 3;   // coarse grid side incl. ring
    parent.positionsM = cartesianGrid(ring, parent.divisions + 2, surface, cache);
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

std::vector<float> TileMeshBuilder::packVertices(const FineGrid& fine, const std::optional<ParentLattice>& parent,
                                                    const ChVector3d& centerM, double skirtDepthM) {
    const size_t gridCount = static_cast<size_t>(fine.side) * fine.side;
    std::vector<float> vertices((gridCount + 4 * fine.side) * ChTileMesh::kFloatsPerVertex);
    {
        for (int j = 0; j < fine.side; ++j) {
            for (int i = 0; i < fine.side; ++i) {
                const size_t v = static_cast<size_t>(j) * fine.side + i;
                const ChVector3d positionM = at(fine.positionsM, v);
                writeVertex(vertices, v, {positionM - centerM, {fine.slopes[v * 2], fine.slopes[v * 2 + 1]}, {fine.uv[v * 2], fine.uv[v * 2 + 1]}, parentPositionAt(fine, parent, j, i) - centerM, parentSlopeAt(fine, parent, j, i)});
            }
        }
    }
    {
        size_t dst = gridCount;
        const int n = fine.side;
        auto skirt = [&](auto&& gridIndexAt) {
            for (int k = 0; k < n; ++k) {
                const size_t src = gridIndexAt(k);
                const ChVector3d skirtPositionM = skirtVertex(at(fine.positionsM, src), skirtDepthM) - centerM;
                const Slope2 slope{fine.slopes[src * 2], fine.slopes[src * 2 + 1]};
                writeVertex(vertices, dst++, {skirtPositionM, slope, {fine.uv[src * 2], fine.uv[src * 2 + 1]}, skirtPositionM, slope});
            }
        };
        skirt([n](int k) { return static_cast<size_t>(k); });                 // south row
        skirt([n](int k) { return static_cast<size_t>((n - 1) * n + k); });   // north row
        skirt([n](int k) { return static_cast<size_t>(k * n); });             // west column
        skirt([n](int k) { return static_cast<size_t>(k * n + (n - 1)); });   // east column
    }
    return vertices;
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

// Packed parent samples include one extra cell around the tile.
double TileMeshBuilder::parentComponentAt(const ParentLattice& parent, const std::vector<double>& samples, int componentsPerSample,
                                             int row, int column, int component) {
    const int southRow = row / parent.fineCellsPerCell,
              westColumn = column / parent.fineCellsPerCell;   // parent cell
    const int northRow = std::min(southRow + 1, parent.divisions),
              eastColumn = std::min(westColumn + 1, parent.divisions);
    const double rowFraction = double(row - southRow * parent.fineCellsPerCell) / parent.fineCellsPerCell,
                 columnFraction = double(column - westColumn * parent.fineCellsPerCell) / parent.fineCellsPerCell;
    auto at = [&](int r, int c) {
        return samples[(static_cast<size_t>(r + 1) * parent.side + (c + 1)) * componentsPerSample + component];
    };
    const double southValue = at(southRow, westColumn) * (1.0 - columnFraction) + at(southRow, eastColumn) * columnFraction;
    const double northValue = at(northRow, westColumn) * (1.0 - columnFraction) + at(northRow, eastColumn) * columnFraction;
    return southValue * (1.0 - rowFraction) + northValue * rowFraction;
}

void TileMeshBuilder::writeVertex(std::vector<float>& vertices, size_t vertexIndex, const VertexSample& sample) {
    float* output = &vertices[vertexIndex * ChTileMesh::kFloatsPerVertex];
    auto writePosition = [&output](const ChVector3d& positionM) {
        *output++ = static_cast<float>(positionM.x());
        *output++ = static_cast<float>(positionM.y());
        *output++ = static_cast<float>(positionM.z());
    };
    auto writeSlope = [&output](Slope2 slope) {
        *output++ = static_cast<float>(slope.east);
        *output++ = static_cast<float>(slope.north);
    };
    writePosition(sample.positionRelativeM);
    writeSlope(sample.slope);
    *output++ = sample.tileUV[0];
    *output++ = sample.tileUV[1];
    writePosition(sample.parentPositionRelativeM);
    writeSlope(sample.parentSlope);
}


}  // namespace planet
}  // namespace chrono
