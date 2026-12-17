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

#include "chrono_planet/procedural/ChRockField.h"

namespace chrono {
namespace planet {

ChQuaterniond ChRockInstance::GetOrientation() const {
    // Yaw about the local up, then a lean about a horizontal axis. Double trig keeps the quaternion unit.
    const double halfYawRad = 0.5 * static_cast<double>(yaw);
    const double halfTiltRad = 0.5 * static_cast<double>(tilt);
    const double tiltAzimuthRad = static_cast<double>(tilt_azimuth);
    const double sinHalfYaw = std::sin(halfYawRad), cosHalfYaw = std::cos(halfYawRad);
    const double sinHalfTilt = std::sin(halfTiltRad), cosHalfTilt = std::cos(halfTiltRad);
    // The tilt axis is horizontal, perpendicular to the lean azimuth.
    const double tiltAxisX = -std::sin(tiltAzimuthRad), tiltAxisY = std::cos(tiltAzimuthRad);
    const double tiltQuaternion[4] = {tiltAxisX * sinHalfTilt, tiltAxisY * sinHalfTilt, 0.0, cosHalfTilt};   // (x, y, z, w)
    const double yawQuaternion[4] = {0.0, 0.0, sinHalfYaw, cosHalfYaw};
    // Hamilton product tiltQuaternion (x) yawQuaternion.
    const std::array<double, 4> orientation{
        tiltQuaternion[3] * yawQuaternion[0] + tiltQuaternion[0] * yawQuaternion[3] + tiltQuaternion[1] * yawQuaternion[2] - tiltQuaternion[2] * yawQuaternion[1],
        tiltQuaternion[3] * yawQuaternion[1] - tiltQuaternion[0] * yawQuaternion[2] + tiltQuaternion[1] * yawQuaternion[3] + tiltQuaternion[2] * yawQuaternion[0],
        tiltQuaternion[3] * yawQuaternion[2] + tiltQuaternion[0] * yawQuaternion[1] - tiltQuaternion[1] * yawQuaternion[0] + tiltQuaternion[2] * yawQuaternion[3],
        tiltQuaternion[3] * yawQuaternion[3] - tiltQuaternion[0] * yawQuaternion[0] - tiltQuaternion[1] * yawQuaternion[1] - tiltQuaternion[2] * yawQuaternion[2]};
    const double n = std::sqrt(orientation[0] * orientation[0] + orientation[1] * orientation[1] + orientation[2] * orientation[2] + orientation[3] * orientation[3]);
    return ChQuaterniond(orientation[3] / n, orientation[0] / n, orientation[1] / n, orientation[2] / n);
}

double ChRockField::GetCenterRise(const ChRockInstance& rock, double bottom_extent, double total_height) const {
    return bottom_extent - std::min(0.5 * total_height, rock.bury_fraction * total_height);
}

}  // namespace planet
}  // namespace chrono
