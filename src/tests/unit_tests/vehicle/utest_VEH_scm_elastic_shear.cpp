// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All right reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
//
// Test of the elastic shear of SCM soil (SCMTerrain::EnableElasticShear): a pad
// that stands on a slope stays where it is, and a pad that is pulled along
// slides as it does with the standard shear formula.
//
// =============================================================================

#include <cmath>

#include "gtest/gtest.h"

#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemSMC.h"

#include "chrono_vehicle/terrain/SCMTerrain.h"

using namespace chrono;

namespace {

// Where a 50 kg pad goes on level soil. Gravity is the Moon's, tipped by `tilt` toward +x, which is the same as soil
// that slopes by that angle. After `first` seconds a force `pull` along +x comes on for `second` seconds.
struct Outcome {
    double x_first;   // position along the slope after the first period (m)
    double x_second;  // position at the end (m)
};

Outcome RunPad(bool elastic_shear, double tilt, double first, double pull, double second) {
    const double step = 1e-3;
    const double g = 1.62;
    const ChVector3d size(0.4, 0.4, 0.1);

    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(ChVector3d(g * std::sin(tilt), 0, -g * std::cos(tilt)));

    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    auto pad = chrono_types::make_shared<ChBodyEasyBox>(size.x(), size.y(), size.z(), 3125.0, false, true, material);
    pad->SetPos(ChVector3d(0, 0, 0.5 * size.z()));
    sys.Add(pad);

    vehicle::SCMTerrain terrain(&sys, false);
    terrain.SetSoilParameters(820e3, 1400, 1.0, 170, 35, 0.018, 4e7, 3e4);
    terrain.EnableElasticShear(elastic_shear);
    terrain.AddActiveDomain(pad, VNULL, size + ChVector3d(0.2));
    terrain.Initialize(4.0, 2.0, 0.02);

    auto advance = [&](double duration) {
        for (int i = 0, n = static_cast<int>(std::lround(duration / step)); i < n; ++i)
            sys.DoStepDynamics(step);
    };

    Outcome out;
    advance(first);
    out.x_first = pad->GetPos().x();
    const unsigned int accumulator = pad->AddAccumulator();
    pad->AccumulateForce(accumulator, ChVector3d(pull, 0, 0), VNULL, true);
    advance(second);
    out.x_second = pad->GetPos().x();
    return out;
}

}  // namespace

// On a 10 degree slope the soil has four times the grip that the pad needs. With elastic shear the pad stops. With
// the standard formula the shear stress turns over with every step and the pad keeps creeping downhill, by about
// 0.3 mm/s at this step.
TEST(SCMElasticShear, HoldsAPadOnASlope) {
    const double tilt = 10 * CH_DEG_TO_RAD;
    const Outcome held = RunPad(true, tilt, 2.0, 0.0, 4.0);
    const Outcome plain = RunPad(false, tilt, 2.0, 0.0, 4.0);
    const double moved_held = std::abs(held.x_second - held.x_first);
    const double moved_plain = plain.x_second - plain.x_first;
    EXPECT_LT(moved_held, 3e-4);
    EXPECT_GT(moved_plain, 5 * moved_held);
    EXPECT_GT(moved_plain, 8e-4);
}

// Pulled one way with more force than the soil can resist, the pad slides the same distance with and without elastic
// shear: a node that is sheared one way is at its yield limit, which is the standard stress.
TEST(SCMElasticShear, SlidesAsTheStandardFormulaDoes) {
    const double pull = 130.0;  // N; the soil gives up at about 50 kg * 1.62 m/s2 * tan(35 deg) + 170 Pa * 0.16 m2 = 84 N
    const Outcome with = RunPad(true, 0.0, 0.5, pull, 1.0);
    const Outcome without = RunPad(false, 0.0, 0.5, pull, 1.0);
    const double slid_with = with.x_second - with.x_first;
    const double slid_without = without.x_second - without.x_first;
    EXPECT_GT(slid_without, 0.1);
    EXPECT_NEAR(slid_with, slid_without, 0.02 * slid_without);
}
