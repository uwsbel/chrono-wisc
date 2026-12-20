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
#include <map>
#include <utility>

#include "chrono_planet/core/PlanetMath.h"
#include "chrono_planet/geometry/ChRockShape.h"

namespace chrono {
namespace planet {

namespace {

using field::hash01;

// A rock starts as a sphere of points, is stretched and made lumpy, has caps cut off by fracture planes, and is scaled
// back to unit radius. The kinds differ only in these numbers.
struct RockKind {
    int min_cuts, max_cuts;         // number of fracture planes
    double min_reach, reach_range;  // where a plane cuts, as a fraction of the rock's reach along its normal
    double tilt;                    // 1: planes face any way. Less: they face sideways, cutting the rim only
    double lumps;                   // strength of the lumps
    double min_width, width_range;  // second axis, as a fraction of the longest
    double min_thick, thick_range;  // vertical axis, as a fraction of the longest
    bool flat;                      // cut flat above and below
};
constexpr RockKind kRounded{3, 6, 0.52, 0.32, 1.0, 1.0, 0.70, 0.22, 0.52, 0.22, false};  // a weathered boulder
constexpr RockKind kBlock{9, 14, 0.42, 0.36, 1.0, 0.35, 0.58, 0.34, 0.45, 0.30, false};  // freshly broken rock
constexpr RockKind kSlab{6, 9, 0.42, 0.36, 0.25, 0.35, 0.58, 0.34, 0.16, 0.12, true};    // a plate of layered bedrock

// Mostly blocks and slabs: a field of rounded rocks alone reads as pebbles
constexpr const RockKind* kKinds[ChRockShape::kNumShapes] = {&kBlock, &kSlab, &kRounded, &kBlock, &kSlab, &kRounded, &kBlock, &kSlab, &kRounded, &kBlock, &kSlab, &kSlab};

// Cosine of the angle between faces (32 degrees) from which on the edge between them is drawn sharp.
constexpr double kCreaseCosine = 0.848;

constexpr int kSubdivisions = 3;
// Points of the sphere after one subdivision, which come first.
constexpr size_t kHullPoints = 42;

ChVector3d Normalized(const ChVector3d& v) {
    const double length = v.Length();
    return length > 1e-12 ? v / length : VECT_Z;
}

struct Sphere {
    std::vector<ChVector3d> points;
    std::vector<ChVector3i> faces;
};

// An icosahedron, subdivided.
Sphere MakeSphere() {
    const double t = (1.0 + std::sqrt(5.0)) / 2.0;
    Sphere sphere{{{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}},
                  {{0, 11, 5}, {0, 5, 1},  {0, 1, 7},  {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
                   {3, 9, 4},  {3, 4, 2},  {3, 2, 6},  {3, 6, 8},  {3, 8, 9},   {4, 9, 5}, {2, 4, 11}, {6, 2, 10},  {8, 6, 7},  {9, 8, 1}}};
    auto& points = sphere.points;
    for (ChVector3d& point : points)
        point = Normalized(point);
    for (int level = 0; level < kSubdivisions; ++level) {
        std::map<std::pair<int, int>, int> midpoints;
        auto midpoint = [&](int a, int b) {
            const auto [it, added] = midpoints.emplace(std::minmax(a, b), static_cast<int>(points.size()));
            if (added)
                points.push_back(Normalized(points[a] + points[b]));
            return it->second;
        };
        std::vector<ChVector3i> finer;
        for (const ChVector3i& f : sphere.faces) {
            const int ab = midpoint(f[0], f[1]), bc = midpoint(f[1], f[2]), ca = midpoint(f[2], f[0]);
            finer.insert(finer.end(), {{f[0], ab, ca}, {f[1], bc, ab}, {f[2], ca, bc}, {ab, bc, ca}});
        }
        sphere.faces = std::move(finer);
    }
    return sphere;
}

// Noise in -1..1 on a unit lattice.
double ValueNoise(const ChVector3d& p, int seed) {
    const int ix = field::fastFloor(p.x()), iy = field::fastFloor(p.y()), iz = field::fastFloor(p.z());
    const double u = util::smoothstep01(p.x() - ix), v = util::smoothstep01(p.y() - iy), w = util::smoothstep01(p.z() - iz);
    double sum = 0;
    for (int dz = 0; dz < 2; ++dz)
        for (int dy = 0; dy < 2; ++dy)
            for (int dx = 0; dx < 2; ++dx)
                sum += (dx ? u : 1 - u) * (dy ? v : 1 - v) * (dz ? w : 1 - w) * hash01((ix + dx) * 73856093 ^ (iz + dz) * 19349663, iy + dy, seed);
    return 2 * sum - 1;
}

// Move the points beyond a plane back onto it, at a fraction `reach` of the way to the farthest point along its normal.
void Cut(std::vector<ChVector3d>& points, const ChVector3d& normal, double reach) {
    double farthest = 0;
    for (const ChVector3d& point : points)
        farthest = std::max(farthest, Vdot(point, normal));
    for (ChVector3d& point : points)
        point -= normal * std::max(0.0, Vdot(point, normal) - farthest * reach);
}

// The points of a rock: those of a sphere, moved.
std::vector<ChVector3d> ShapePoints(std::vector<ChVector3d> points, int id) {
    const RockKind& kind = *kKinds[id];
    auto random = [id](int k, int salt) { return static_cast<double>(hash01(id, k, salt)); };
    const ChVector3d axes(1.0, kind.min_width + kind.width_range * random(1, 7001), kind.min_thick + kind.thick_range * random(2, 7002));
    for (ChVector3d& point : points) {
        const double lumps = 0.20 * ValueNoise(point * 1.6, id * 3 + 11) + 0.12 * ValueNoise(point * 3.4, id * 3 + 12) + 0.07 * ValueNoise(point * 7.0, id * 3 + 13);
        point = point * axes * std::max(0.55, 1.0 + kind.lumps * lumps);
    }
    if (kind.flat) {
        Cut(points, Normalized(ChVector3d(0.10 * (random(40, 7040) - 0.5), 0.10 * (random(41, 7041) - 0.5), 1.0)), 0.70);
        Cut(points, Normalized(ChVector3d(0.16 * (random(42, 7042) - 0.5), 0.16 * (random(43, 7043) - 0.5), -1.0)), 0.70);
    }
    const int cuts = kind.min_cuts + static_cast<int>(random(3, 7003) * (kind.max_cuts - kind.min_cuts + 0.99));
    for (int i = 0; i < cuts; ++i) {
        const double z = kind.tilt * (2.0 * random(10 + i, 7010) - 1.0), phi = CH_2PI * random(20 + i, 7020), r = std::sqrt(1.0 - z * z);
        Cut(points, ChVector3d(r * std::cos(phi), r * std::sin(phi), z), kind.min_reach + kind.reach_range * random(30 + i, 7030));
    }
    double farthest = 0;
    for (const ChVector3d& point : points)
        farthest = std::max(farthest, point.Length());
    for (ChVector3d& point : points)
        point /= farthest;
    return points;
}

// The point seen along the axis that its face looks along most, with one repeat of the texture to the width of the rock.
ChVector2d TextureCoords(const ChVector3d& point, const ChVector3d& normal) {
    const double x = std::abs(normal.x()), y = std::abs(normal.y()), z = std::abs(normal.z());
    if (z >= x && z >= y)
        return ChVector2d(point.x(), point.y()) * 0.5;
    return ChVector2d(x >= y ? point.y() : point.x(), point.z()) * 0.5;
}

// The mesh over the points, with a vertex per face corner so that fracture edges can be sharp.
std::shared_ptr<ChTriangleMeshConnected> MakeMesh(const std::vector<ChVector3d>& points, std::vector<ChVector3i> faces) {
    std::vector<ChVector3d> normals;
    std::vector<std::vector<size_t>> faces_at(points.size());
    for (ChVector3i& face : faces) {
        const ChVector3d &a = points[face[0]], &b = points[face[1]], &c = points[face[2]];
        ChVector3d normal = Normalized(Vcross(b - a, c - a));
        if (Vdot(normal, a + b + c) < 0) {  // a cut can turn a sliver over
            std::swap(face[1], face[2]);
            normal = -normal;
        }
        for (int corner = 0; corner < 3; ++corner)
            faces_at[face[corner]].push_back(normals.size());
        normals.push_back(normal);
    }

    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    for (size_t i = 0; i < faces.size(); ++i) {
        for (int corner = 0; corner < 3; ++corner) {
            const int point = faces[i][corner];
            ChVector3d smooth = VNULL;
            for (size_t neighbor : faces_at[point])
                if (Vdot(normals[neighbor], normals[i]) >= kCreaseCosine)
                    smooth += normals[neighbor];
            mesh->GetCoordsVertices().push_back(points[point]);
            mesh->GetCoordsNormals().push_back(Normalized(smooth));
            mesh->GetCoordsUV().push_back(TextureCoords(points[point], normals[i]));
        }
        const int first = static_cast<int>(3 * i);
        mesh->GetIndicesVertices().push_back(ChVector3i(first, first + 1, first + 2));
    }
    mesh->GetIndicesNormals() = mesh->GetIndicesUV() = mesh->GetIndicesVertices();
    return mesh;
}

}  // namespace

ChRockShape::ChRockShape(int id) {
    static const Sphere sphere = MakeSphere();
    const std::vector<ChVector3d> points = ShapePoints(sphere.points, id);
    m_mesh = MakeMesh(points, sphere.faces);
    m_hull.assign(points.begin(), points.begin() + kHullPoints);

    // Its longest and shortest extent across, over the directions of the compass
    double longest = 0, shortest = 2;
    constexpr int kDirections = 36;
    for (int k = 0; k < kDirections; ++k) {
        const double c = std::cos(k * CH_PI / kDirections), s = std::sin(k * CH_PI / kDirections);
        double low = 1, high = -1;
        for (const ChVector3d& point : points) {
            low = std::min(low, point.x() * c + point.y() * s);
            high = std::max(high, point.x() * c + point.y() * s);
        }
        longest = std::max(longest, high - low);
        shortest = std::min(shortest, high - low);
    }
    m_width = 0.5 * (longest + shortest);
}

bool ChRockShape::IsSlab(int id) {
    return kKinds[((id % kNumShapes) + kNumShapes) % kNumShapes]->flat;
}

const ChRockShape& ChRockShape::Get(int id) {
    static const std::vector<ChRockShape> shapes = [] {
        std::vector<ChRockShape> shapes;
        for (int k = 0; k < kNumShapes; ++k)
            shapes.push_back(ChRockShape(k));
        return shapes;
    }();
    return shapes[((id % kNumShapes) + kNumShapes) % kNumShapes];
}

void ChRockShape::GetVerticalExtents(const ChQuaterniond& rot, double& below, double& height) const {
    const ChVector3d up = rot.RotateBack(VECT_Z);
    double lowest = 1, highest = -1;
    for (const ChVector3d& point : m_mesh->GetCoordsVertices()) {
        lowest = std::min(lowest, Vdot(point, up));
        highest = std::max(highest, Vdot(point, up));
    }
    below = -lowest;
    height = highest - lowest;
}

}  // namespace planet
}  // namespace chrono
