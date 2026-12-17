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

#include "chrono_planet/ChCompaction.h"

#include <algorithm>
#include <cstdint>
#include <unordered_map>

namespace chrono {
namespace planet {

namespace {

// Average each vertex's depth with its neighbors'.
void Smooth(const std::vector<ChVector3i>& faces, std::vector<double>& depth) {
    std::vector<double> sum(depth.size(), 0.0);
    std::vector<int> count(depth.size(), 0);
    for (const auto& face : faces) {
        for (int e = 0; e < 3; ++e) {
            const int a = face[e], b = face[(e + 1) % 3];
            sum[a] += depth[b], ++count[a];
            sum[b] += depth[a], ++count[b];
        }
    }
    for (size_t i = 0; i < depth.size(); ++i)
        if (count[i] > 0)
            depth[i] = 0.5 * depth[i] + 0.5 * sum[i] / count[i];
}

// Split the faces that a depth contour crosses along it, adding the contour's points to the mesh and to the depths.
std::vector<ChVector3i> SplitAlongContour(const std::vector<ChVector3i>& faces, double contour, ChTriangleMeshConnected& mesh, std::vector<double>& depth) {
    auto& vertices = mesh.GetCoordsVertices();
    auto& normals = mesh.GetCoordsNormals();
    auto& uvs = mesh.GetCoordsUV();
    auto& colors = mesh.GetCoordsColors();
    std::unordered_map<std::uint64_t, int> crossings;  // contour point on each split edge, by its end vertices
    auto crossing = [&](int a, int b) {
        const std::uint64_t key = (std::uint64_t(std::min(a, b)) << 32) | std::uint64_t(std::max(a, b));
        auto it = crossings.find(key);
        if (it != crossings.end())
            return it->second;
        // The two ends lie on either side of the contour, so the depths differ.
        const double t = (depth[a] - contour) / (depth[a] - depth[b]);
        const int i = static_cast<int>(vertices.size());
        vertices.push_back(vertices[a] + (vertices[b] - vertices[a]) * t);
        normals.push_back((normals[a] + (normals[b] - normals[a]) * t).GetNormalized());
        uvs.push_back(uvs[a] + (uvs[b] - uvs[a]) * t);
        if (!colors.empty()) {
            const float s = static_cast<float>(t);
            colors.push_back(ChColor(colors[a].R + (colors[b].R - colors[a].R) * s, colors[a].G + (colors[b].G - colors[a].G) * s, colors[a].B + (colors[b].B - colors[a].B) * s));
        }
        depth.push_back(contour);
        crossings.emplace(key, i);
        return i;
    };

    std::vector<ChVector3i> split;
    split.reserve(faces.size());
    for (const auto& face : faces) {
        const bool in[3] = {depth[face[0]] > contour, depth[face[1]] > contour, depth[face[2]] > contour};
        if (in[0] == in[1] && in[1] == in[2]) {
            split.push_back(face);
            continue;
        }
        // One vertex is alone on its side of the contour. Starting from it, in the face's order, cut off its
        // corner and fill the rest with two triangles, keeping the face's orientation.
        const int k = (in[0] != in[1] && in[0] != in[2]) ? 0 : (in[1] != in[0] && in[1] != in[2]) ? 1 : 2;
        const int a = face[k], b = face[(k + 1) % 3], c = face[(k + 2) % 3];
        const int ab = crossing(a, b), ac = crossing(a, c);
        split.push_back(ChVector3i(a, ab, ac));
        split.push_back(ChVector3i(ab, b, c));
        split.push_back(ChVector3i(ab, c, ac));
    }
    return split;
}

}  // namespace

std::vector<double> GetTileDepths(const ChTileMesh& tile, const ChDeformationFilter& filter) {
    std::vector<double> depth;
    depth.reserve(tile.vertices.size());
    for (const ChTileVertex& vertex : tile.vertices) {
        const ChVector2d at = tile.GetLonLat(vertex);
        // The lowering alone: Apply would also pull the ground toward the heights the nodes carry
        depth.push_back(-filter.GetDelta(at.x(), at.y(), tile.GetSpacing()));
    }
    return depth;
}

bool MarkCompaction(ChTriangleMeshConnected& mesh, std::vector<double> depth, const std::vector<double>& min_depths) {
    std::vector<ChVector3i> faces = mesh.GetIndicesVertices();

    // A rut wall drops within a vertex or two, and the soil nodes sink unevenly along it, so a contour through the
    // raw depths zigzags with the grid. Smoothing them moves the boundary between the materials, not the ground.
    for (int pass = 0; pass < 2; ++pass)
        Smooth(faces, depth);

    if (min_depths.empty() || std::none_of(depth.begin(), depth.end(), [&](double d) { return d > min_depths.front(); }))
        return false;

    for (double contour : min_depths)
        faces = SplitAlongContour(faces, contour, mesh, depth);

    std::vector<int> materials;
    materials.reserve(faces.size());
    for (const auto& face : faces) {
        const double d = (depth[face[0]] + depth[face[1]] + depth[face[2]]) / 3;
        materials.push_back(static_cast<int>(std::lower_bound(min_depths.begin(), min_depths.end(), d) - min_depths.begin()));
    }
    mesh.GetIndicesVertices() = faces;
    mesh.GetIndicesNormals() = faces;
    mesh.GetIndicesUV() = std::move(faces);
    mesh.GetIndicesMaterials() = std::move(materials);
    return true;
}

}  // namespace planet
}  // namespace chrono
