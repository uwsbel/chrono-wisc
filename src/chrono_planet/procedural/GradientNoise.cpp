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
#include "chrono_planet/procedural/GradientNoise.h"

namespace chrono {
namespace planet {
namespace field {

namespace {

// Unit gradients. The top four bits of a hash pick one.
constexpr int kGradients = 16, kGradientShift = 28;
struct GradientTable {
    double x[kGradients], y[kGradients];
    GradientTable() {
        for (int i = 0; i < kGradients; ++i) {
            x[i] = std::cos(i * (CH_2PI / kGradients));
            y[i] = std::sin(i * (CH_2PI / kGradients));
        }
    }
};

}  // namespace

// Goes in runs of a few samples, each in several passes that the compiler vectorizes.
void addGradientNoiseRow(double x0, double stepX, double y, const Rotation& rotation, int salt, double amplitude, bool shaped, int count, double* samples) {
    static const GradientTable table;
    constexpr int kRun = 64;
    int cellX[kRun], cellY[kRun], index[kRun];
    double fx[kRun], fy[kRun], corner[4][kRun];
    for (int begin = 0; begin < count; begin += kRun) {
        const int n = std::min(kRun, count - begin);
        for (int i = 0; i < n; ++i) {
            const double x = x0 + (begin + i) * stepX;
            const double rotatedX = rotation.cosine * x - rotation.sine * y, rotatedY = rotation.sine * x + rotation.cosine * y;
            cellX[i] = fastFloor(rotatedX);
            cellY[i] = fastFloor(rotatedY);
            fx[i] = rotatedX - cellX[i];
            fy[i] = rotatedY - cellY[i];
        }
        for (int c = 0; c < 4; ++c) {
            const int cx = c & 1, cy = c >> 1;
            for (int i = 0; i < n; ++i)
                index[i] = static_cast<int>(hash32(cellX[i] + cx, cellY[i] + cy, salt) >> kGradientShift);
            for (int i = 0; i < n; ++i)
                corner[c][i] = table.x[index[i]] * (fx[i] - cx) + table.y[index[i]] * (fy[i] - cy);
        }
        for (int i = 0; i < n; ++i) {
            const double u = util::smootherstep01(fx[i]), v = util::smootherstep01(fy[i]);
            const double noise = util::lerp(util::lerp(corner[0][i], corner[1][i], u), util::lerp(corner[2][i], corner[3][i], u), v);
            samples[begin + i] += amplitude * noise * (shaped ? std::abs(noise) : 1.0);
        }
    }
}

}  // namespace field
}  // namespace planet
}  // namespace chrono
