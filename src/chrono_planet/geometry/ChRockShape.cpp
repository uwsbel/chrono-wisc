#include "chrono_planet/geometry/ChRockShape.h"
#include "chrono_planet/core/PlanetMath.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace chrono {
namespace planet {

namespace {

using field::hash01;

// A rock starts as a sphere of points, is stretched and made lumpy, has caps cut off by fracture planes, and is scaled
// back to unit radius. The three kinds differ only in the numbers below. Rounded: a lumpy ball with a few fracture
// faces, as a weathered boulder. Block: many deep cuts and little lumpiness, so it is all faces and edges, as freshly
// broken rock. Slab: a block a fifth as thick as it is long, cut about its rim and flat above and below, as a plate
// lifted from layered bedrock.
struct RockKind {
    int cutsMin, cutsMax;         // number of fracture planes
    double reachMin, reachSpan;   // where a plane cuts, as a fraction of the rock's reach along its normal
    double cutTilt;               // 1: planes face any way. Less: they face sideways, cutting the rim only
    double lumps;                 // strength of the lumps
    double widthMin, widthSpan;   // second axis, as a fraction of the longest
    double thickMin, thickSpan;   // third (vertical) axis, as a fraction of the longest
    bool flatFaces;               // cut flat, nearly parallel faces above and below
};
constexpr RockKind kRounded{3, 6, 0.52, 0.32, 1.0, 1.0, 0.70, 0.22, 0.52, 0.22, false};
constexpr RockKind kBlock{9, 14, 0.42, 0.36, 1.0, 0.35, 0.58, 0.34, 0.45, 0.30, false};
constexpr RockKind kSlab{6, 9, 0.42, 0.36, 0.25, 0.35, 0.58, 0.34, 0.16, 0.12, true};

// Blocks and slabs are most of the library: a field of rounded ones alone reads as pebbles, not as broken rock.
constexpr int kNumShapes = 12;
constexpr const RockKind* kKinds[kNumShapes] = {&kBlock, &kSlab, &kRounded, &kBlock, &kSlab, &kRounded, &kBlock, &kSlab, &kRounded, &kBlock, &kSlab, &kSlab};

// Faces whose normals differ by less than this are shaded as one smooth face, so fracture edges stay sharp.
constexpr double kCreaseDeg = 32.0;

// The sphere is an icosahedron subdivided this many times. Subdividing only appends points, so the points of a
// coarser level are the first ones of a finer level: the contact hull and the points for a rock's vertical extents
// are such prefixes of the drawn mesh's points.
constexpr int kMeshLevel = 3;
constexpr int kExtentLevel = 2;
constexpr int kHullLevel = 1;
constexpr int numPoints(int level) {
    return level == 0 ? 12 : 4 * numPoints(level - 1) - 6;
}

// A collapsed face or an empty sum points up.
ChVector3d unitOrUp(const ChVector3d& v) {
    const double length = v.Length();
    return length > 1e-12 ? v * (1.0 / length) : ChVector3d(0, 0, 1);
}

struct Sphere {
    std::vector<ChVector3d> points;
    std::vector<ChVector3i> faces;
};

const Sphere& unitSphere() {
    static const Sphere sphere = []() {
        Sphere s;
        const double t = (1.0 + std::sqrt(5.0)) / 2.0;
        for (const ChVector3d& corner : {ChVector3d(-1, t, 0), ChVector3d(1, t, 0), ChVector3d(-1, -t, 0), ChVector3d(1, -t, 0), ChVector3d(0, -1, t), ChVector3d(0, 1, t),
                                         ChVector3d(0, -1, -t), ChVector3d(0, 1, -t), ChVector3d(t, 0, -1), ChVector3d(t, 0, 1), ChVector3d(-t, 0, -1), ChVector3d(-t, 0, 1)}) {
            s.points.push_back(unitOrUp(corner));
        }
        s.faces = {{0, 11, 5}, {0, 5, 1},  {0, 1, 7},  {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
                   {3, 9, 4},  {3, 4, 2},  {3, 2, 6},  {3, 6, 8},  {3, 8, 9},   {4, 9, 5}, {2, 4, 11}, {6, 2, 10},  {8, 6, 7},  {9, 8, 1}};
        for (int level = 1; level <= kMeshLevel; ++level) {
            std::map<std::pair<int, int>, int> midpoints;
            auto midpoint = [&](int a, int b) {
                const auto [found, added] = midpoints.emplace(std::minmax(a, b), static_cast<int>(s.points.size()));
                if (added) {
                    s.points.push_back(unitOrUp(s.points[a] + s.points[b]));
                }
                return found->second;
            };
            std::vector<ChVector3i> finer;
            finer.reserve(s.faces.size() * 4);
            for (const ChVector3i& face : s.faces) {
                const int ab = midpoint(face.x(), face.y());
                const int bc = midpoint(face.y(), face.z());
                const int ca = midpoint(face.z(), face.x());
                finer.insert(finer.end(), {{face.x(), ab, ca}, {face.y(), bc, ab}, {face.z(), ca, bc}, {ab, bc, ca}});
            }
            s.faces = std::move(finer);
        }
        return s;
    }();
    return sphere;
}

// 3D value noise in -1..1 on a unit lattice: hashed corners, blended with smoothstep weights.
double valueNoise(const ChVector3d& p, int seed) {
    const int ix = field::fastFloor(p.x()), iy = field::fastFloor(p.y()), iz = field::fastFloor(p.z());
    const double u = util::smoothstep01(p.x() - ix), v = util::smoothstep01(p.y() - iy), w = util::smoothstep01(p.z() - iz);
    double sum = 0.0;
    for (int dz = 0; dz < 2; ++dz) {
        for (int dy = 0; dy < 2; ++dy) {
            for (int dx = 0; dx < 2; ++dx) {
                // hash01 is 2D, so z is folded into the first axis
                const double corner = hash01((ix + dx) * 73856093 ^ (iz + dz) * 19349663, iy + dy, seed);
                sum += (dx ? u : 1.0 - u) * (dy ? v : 1.0 - v) * (dz ? w : 1.0 - w) * corner;
            }
        }
    }
    return sum * 2.0 - 1.0;
}

// Move the points beyond a plane back onto it. The plane is at `reach` of the way to the farthest point along
// `normal`. The points keep their faces, so the mesh's topology does not change.
void cut(std::vector<ChVector3d>& points, const ChVector3d& normal, double reach) {
    double farthest = 0.0;
    for (const ChVector3d& point : points) {
        farthest = std::max(farthest, Vdot(point, normal));
    }
    const double offset = farthest * reach;
    for (ChVector3d& point : points) {
        const double along = Vdot(point, normal);
        if (along > offset) {
            point = point - normal * (along - offset);
        }
    }
}

// The points of a rock: those of the sphere, moved. Every number drawn for a rock comes from its seed.
std::vector<ChVector3d> rockPoints(int seed) {
    const RockKind& kind = *kKinds[seed];

    // Unequal axes give the rock a preferred resting orientation
    const ChVector3d axes(1.0, kind.widthMin + kind.widthSpan * hash01(seed, 1, 7001), kind.thickMin + kind.thickSpan * hash01(seed, 2, 7002));
    std::vector<ChVector3d> points;
    points.reserve(unitSphere().points.size());
    for (const ChVector3d& direction : unitSphere().points) {
        double radius = 1.0;
        radius += kind.lumps * 0.20 * valueNoise(direction * 1.6, seed * 3 + 11);
        radius += kind.lumps * 0.12 * valueNoise(direction * 3.4, seed * 3 + 12);
        radius += kind.lumps * 0.07 * valueNoise(direction * 7.0, seed * 3 + 13);
        radius = std::max(0.55, radius);
        points.emplace_back(direction.x() * radius * axes.x(), direction.y() * radius * axes.y(), direction.z() * radius * axes.z());
    }

    if (kind.flatFaces) {
        // Flat, and not quite parallel
        cut(points, unitOrUp(ChVector3d(0.10 * (hash01(seed, 40, 7040) - 0.5), 0.10 * (hash01(seed, 41, 7041) - 0.5), 1.0)), 0.70);
        cut(points, unitOrUp(ChVector3d(0.16 * (hash01(seed, 42, 7042) - 0.5), 0.16 * (hash01(seed, 43, 7043) - 0.5), -1.0)), 0.70);
    }
    // The 0.99 keeps the largest count reachable but never exceeded
    const int cuts = kind.cutsMin + static_cast<int>(hash01(seed, 3, 7003) * (kind.cutsMax - kind.cutsMin + 0.99f));
    for (int i = 0; i < cuts; ++i) {
        const double z = kind.cutTilt * (2.0 * hash01(seed, 10 + i, 7010) - 1.0);
        const double phi = CH_2PI * hash01(seed, 20 + i, 7020);
        const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
        cut(points, ChVector3d(r * std::cos(phi), r * std::sin(phi), z), kind.reachMin + kind.reachSpan * hash01(seed, 30 + i, 7030));
    }

    // Unit radius: the farthest point is at distance 1, so ChRockInstance::radius is the rock's scale
    double farthest = 0.0;
    for (const ChVector3d& point : points) {
        farthest = std::max(farthest, point.Length());
    }
    for (ChVector3d& point : points) {
        point = point * (1.0 / farthest);
    }
    return points;
}

// Texture coordinates of a point on a face: the point seen along the axis the face looks along most, with one repeat
// of the texture to the width of the rock.
ChVector2d textureCoords(const ChVector3d& point, const ChVector3d& faceNormal) {
    const ChVector3d facing(std::abs(faceNormal.x()), std::abs(faceNormal.y()), std::abs(faceNormal.z()));
    if (facing.z() >= facing.x() && facing.z() >= facing.y()) {
        return ChVector2d(point.x(), point.y()) * 0.5;
    }
    return (facing.x() >= facing.y() ? ChVector2d(point.y(), point.z()) : ChVector2d(point.x(), point.z())) * 0.5;
}

// The mesh over the points, with a vertex per face corner so that fracture edges can be sharp.
std::shared_ptr<ChTriangleMeshConnected> rockMesh(const std::vector<ChVector3d>& points) {
    // Face normals, facing out: a cut can leave a sliver wound the wrong way
    std::vector<ChVector3i> faces = unitSphere().faces;
    std::vector<ChVector3d> faceNormals;
    std::vector<std::vector<int>> facesAt(points.size());
    faceNormals.reserve(faces.size());
    for (size_t i = 0; i < faces.size(); ++i) {
        ChVector3i& face = faces[i];
        const ChVector3d &a = points[face.x()], &b = points[face.y()], &c = points[face.z()];
        ChVector3d normal = unitOrUp(Vcross(b - a, c - a));
        if (Vdot(normal, (a + b + c) * (1.0 / 3.0)) < 0.0) {
            std::swap(face.y(), face.z());
            normal = normal * -1.0;
        }
        faceNormals.push_back(normal);
        for (int corner = 0; corner < 3; ++corner) {
            facesAt[face[corner]].push_back(static_cast<int>(i));
        }
    }

    const double creaseCosine = std::cos(util::deg2rad(kCreaseDeg));
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices().reserve(faces.size() * 3);
    mesh->GetCoordsNormals().reserve(faces.size() * 3);
    mesh->GetCoordsUV().reserve(faces.size() * 3);
    for (size_t i = 0; i < faces.size(); ++i) {
        for (int corner = 0; corner < 3; ++corner) {
            // A corner's normal: the mean of the faces at its point that lie within the crease angle of its own
            ChVector3d sum(0, 0, 0);
            for (int neighbor : facesAt[faces[i][corner]]) {
                if (Vdot(faceNormals[neighbor], faceNormals[i]) >= creaseCosine) {
                    sum = sum + faceNormals[neighbor];
                }
            }
            const ChVector3d normal = unitOrUp(sum);
            mesh->GetCoordsVertices().push_back(points[faces[i][corner]]);
            mesh->GetCoordsNormals().push_back(Vdot(normal, faceNormals[i]) <= 0.0 ? faceNormals[i] : normal);
            mesh->GetCoordsUV().push_back(textureCoords(points[faces[i][corner]], faceNormals[i]));
        }
        const int first = static_cast<int>(3 * i);
        mesh->GetIndicesVertices().emplace_back(first, first + 1, first + 2);
        mesh->GetIndicesNormals().emplace_back(first, first + 1, first + 2);
        mesh->GetIndicesUV().emplace_back(first, first + 1, first + 2);
    }
    return mesh;
}

}  // namespace

ChRockShape::ChRockShape(std::shared_ptr<ChTriangleMeshConnected> mesh, std::vector<ChVector3d> hull_points, std::vector<ChVector3d> extent_points)
    : m_mesh(std::move(mesh)), m_hull(std::move(hull_points)), m_extent_points(std::move(extent_points)) {
    if (m_extent_points.empty())
        m_extent_points = m_hull;
}

void ChRockShapeLibrary::AddShape(std::shared_ptr<const ChRockShape> shape) {
    m_shapes.push_back(std::move(shape));
}

const ChRockShape& ChRockShapeLibrary::GetShape(int id) const {
    if (m_shapes.empty())
        throw std::out_of_range("ChRockShapeLibrary: no shapes");
    const int count = static_cast<int>(m_shapes.size());
    return *m_shapes[static_cast<size_t>(((id % count) + count) % count)];
}

std::shared_ptr<const ChRockShapeLibrary> ChRockShapeLibrary::GetDefault() {
    // Built once per process, the same everywhere
    static const std::shared_ptr<const ChRockShapeLibrary> library = []() {
        auto shapes = chrono_types::make_shared<ChRockShapeLibrary>();
        for (int seed = 0; seed < kNumShapes; ++seed) {
            const std::vector<ChVector3d> points = rockPoints(seed);
            shapes->AddShape(chrono_types::make_shared<ChRockShape>(rockMesh(points), std::vector<ChVector3d>(points.begin(), points.begin() + numPoints(kHullLevel)),
                                                                    std::vector<ChVector3d>(points.begin(), points.begin() + numPoints(kExtentLevel))));
        }
        return shapes;
    }();
    return library;
}

void ChRockShape::GetVerticalExtents(const ChQuaterniond& rot, double& below, double& height) const {
    double lo = 1e30, hi = -1e30;
    for (const ChVector3d& point : m_extent_points) {
        const double z = rot.Rotate(point).z();
        lo = std::min(lo, z);
        hi = std::max(hi, z);
    }
    below = -lo;
    height = hi - lo;
}

}  // namespace planet
}  // namespace chrono
