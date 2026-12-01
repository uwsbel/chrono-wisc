#include "chrono_planet/lod/TileMeshBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/ChLevelOfDetail.h"
#include "chrono_planet/ChPlanetSurface.h"
#include "chrono_planet/lod/SphericalCoordinates.h"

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

}  // namespace

int MeshTopology::divisions(int level) { return ChLevelOfDetail::GetDivisions(level); }

double MeshTopology::vertexSpacingDeg(int level, double rootDeg) {
    return ChLevelOfDetail::GetVertexSpacing(level, rootDeg);
}

size_t MeshTopology::vertexCount(int level) {
    const size_t n = gridSide(level);
    return n * n + 4 * n;
}

namespace {

// Grid triangles followed by one skirt strip per border, for a grid of n vertices per side.
std::vector<unsigned int> buildIndices(int n) {
    const int divisions = n - 1;
    std::vector<unsigned int> out;
    out.reserve(static_cast<size_t>(divisions) * divisions * 6 + 4 * (n - 1) * 6);
    for (int j = 0; j < divisions; ++j) {
        for (int i = 0; i < divisions; ++i) {
            // j grows north and i east; counter-clockwise seen from above, so the front face is up.
            const unsigned int tl = j * n + i, tr = tl + 1, bl = (j + 1) * n + i, br = bl + 1;
            out.insert(out.end(), {tl, tr, bl, tr, br, bl});
        }
    }
    // Skirts, one strip per border, hanging off the skirt rows after the grid.
    unsigned int base = static_cast<unsigned int>(n) * n;
    // Walls face outward: south and east strips as listed, north and west ones reversed.
    auto strip = [&](bool reversed, auto&& topIndex) {
        for (int k = 0; k + 1 < n; ++k) {
            const unsigned int t0 = topIndex(k), t1 = topIndex(k + 1);
            const unsigned int b0 = base + k, b1 = base + k + 1;
            if (reversed)
                out.insert(out.end(), {t0, t1, b0, t1, b1, b0});
            else
                out.insert(out.end(), {t0, b0, t1, t1, b0, b1});
        }
        base += n;
    };
    strip(false, [n](int k) { return static_cast<unsigned int>(k); });                 // south row
    strip(true, [n](int k) { return static_cast<unsigned int>((n - 1) * n + k); });    // north row
    strip(true, [n](int k) { return static_cast<unsigned int>(k * n); });              // west column
    strip(false, [n](int k) { return static_cast<unsigned int>(k * n + (n - 1)); });   // east column
    return out;
}

}   // namespace

const std::vector<unsigned int>& MeshTopology::indices(int level) {
    // One table per distinct topology, all built on first use so any thread may read them afterwards.
    static const auto tables = [] {
        std::array<std::vector<unsigned int>, kMaxDistinctLevel + 1> t;
        for (int l = 0; l <= kMaxDistinctLevel; ++l) {
            t[l] = buildIndices(gridSide(l));
        }
        return t;
    }();
    return tables[std::clamp(level, 0, kMaxDistinctLevel)];
}

const std::vector<unsigned int>& ChTileMesh::GetIndices(int level) {
    return MeshTopology::indices(level);
}

Mesh TileMeshBuilder::build(const Boundary& bounds, int level, TileHeightCache* cache) const {
    const int divisions = MeshTopology::divisions(level);
    const auto fine = sampleFineGrid(bounds, level, divisions, *surface_, cache ? &cache->fine : nullptr);
    const auto parent = sampleParentLattice(bounds, level, divisions, *surface_, cache ? &cache->parent : nullptr);
    const auto geometry = summarizeGeometry(fine.positionsM, surface_->GetBody().GetRadius());
    const double skirtDepthM = skirtDepthForLevel(level);
    Mesh mesh;
    mesh.level = level;
    mesh.centerX = geometry.centerM.x();
    mesh.centerY = geometry.centerM.y();
    mesh.centerZ = geometry.centerM.z();
    mesh.minElevation = geometry.minElevationM;
    mesh.maxElevation = geometry.maxElevationM;
    mesh.radius = boundingRadiusM(fine.positionsM, geometry.centerM, skirtDepthM);
    SphericalTraits::textureBounds(bounds, mesh.uvMin, mesh.uvSize);
    mesh.vertexData = packVertices(fine, parent, geometry.centerM, skirtDepthM);
    return mesh;
}

double TileMeshBuilder::skirtDepthForLevel(int level) {
    // Walls stay deeper than the sag a coarser neighbor's T-junctions open.
    static constexpr double depthByLevel[] = {2000.0, 1000.0, 500.0, 250.0, 150.0, 80.0, 70.0, 50.0, 30.0, 20.0};
    constexpr int count = sizeof(depthByLevel) / sizeof(depthByLevel[0]);
    return depthByLevel[std::clamp(level, 0, count - 1)];
}

TileMeshBuilder::FineGrid TileMeshBuilder::sampleFineGrid(
    const Boundary& bounds, int level, int divisions, const ChPlanetSurface& surface, std::vector<double>* cache) {
    FineGrid grid;
    grid.side = divisions + 1;
    {
        grid.positionsM = SphericalTraits::cartesianGrid(bounds, divisions, surface, level, 0.0, cache);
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
std::optional<TileMeshBuilder::ParentLattice> TileMeshBuilder::sampleParentLattice(
    const Boundary& bounds, int level, int divisions, const ChPlanetSurface& surface, std::vector<double>* cache) {
    const int parentDivisions = level > 0 ? MeshTopology::divisions(level - 1) / 2 : 0;   // parent cells across this tile
    if (parentDivisions < 1) {
        return std::nullopt;
    }
    ParentLattice parent;
    parent.divisions = parentDivisions;
    parent.fineCellsPerCell = divisions / parentDivisions;   // fine cells per parent cell
    const Boundary ring = SphericalTraits::expanded(bounds, 1.0 + 2.0 / parent.divisions);
    parent.side = parent.divisions + 3;   // coarse grid side incl. ring
    parent.positionsM = SphericalTraits::cartesianGrid(ring, parent.divisions + 2, surface, level - 1, 0.0, cache);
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
        const double e = SphericalTraits::elevationOf(positionsM[v * 3], positionsM[v * 3 + 1], positionsM[v * 3 + 2], sphereRadiusM);
        maxElev = std::max(maxElev, e);
        minElev = std::min(minElev, e);
    }
    return {ChVector3d(cx / double(gridCount), cy / double(gridCount), cz / double(gridCount)), minElev, maxElev};
}

std::vector<float> TileMeshBuilder::packVertices(const FineGrid& fine, const std::optional<ParentLattice>& parent,
                                                    const ChVector3d& centerM, double skirtDepthM) {
    const size_t gridCount = static_cast<size_t>(fine.side) * fine.side;
    std::vector<float> vertices((gridCount + 4 * fine.side) * Mesh::kFloatsPerVertex);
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
                const ChVector3d skirtPositionM = SphericalTraits::skirtVertex(at(fine.positionsM, src), skirtDepthM) - centerM;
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
    float* output = &vertices[vertexIndex * Mesh::kFloatsPerVertex];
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
