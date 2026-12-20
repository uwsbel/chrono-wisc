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
//
// What a renderer adds to the ground below the detail of its mesh.
//
// =============================================================================

#ifndef CH_GROUND_DETAIL_H
#define CH_GROUND_DETAIL_H

#include "chrono/assets/ChColor.h"

#include "chrono_planet/ChApiPlanet.h"

namespace chrono {
namespace planet {

/// @addtogroup planet_module
/// @{

/// Detail drawn on the ground per pixel, finer than a mesh can carry: relief, which tilts the ground to the light
/// without moving it, small pits, clods that stand on the ground, and variation of color. It is for looks alone; physics
/// does not have it. Relief and color are sums of octaves of noise by place on the ground. Everything is drawn only where
/// it is several pixels long.
/// The defaults are for a regolith.
struct CH_PLANET_API ChGroundDetail {
    double relief_wavelength = 0.12;  ///< longest relief (m), about what the finest tiles can no longer carry
    int relief_octaves = 5;           ///< relief octaves, each half as long as the one before
    double relief_slope = 0.08;       ///< strength of the relief, about the RMS slope (rise/run) of an octave
    double relief_shade = 0.35;       ///< how much darker hollows are than lumps, as a share of the color

    double clod_size = 0.04;          ///< diameter of the largest clods (m)
    int clod_sizes = 4;               ///< sizes of clods, each half as large as the one before, or 0 for none
    double clod_density = 0.6;        ///< how much of the room for clods is taken, from 0 to 1

    double pit_size = 0.25;           ///< diameter of the largest pits (m), below the craters of the mesh
    int pit_sizes = 4;                ///< sizes of pits, each half as large as the one before, or 0 for none (at most 8)
    double pit_density = 0.4;         ///< how much of the room for pits is taken, from 0 to 1

    double tone_wavelength = 2500;    ///< longest variation of brightness (m), seen from kilometers up
    int tone_octaves = 13;            ///< brightness octaves, each 0.4 times as long as the one before
    double tone_variation = 0.12;     ///< strength of an octave, as a share of the color

    ChColor patch_color;              ///< color of patches of other ground, as large as the variation of brightness
    double patch_strength = 0;        ///< how much of that color the patches show, from 0 to 1. Not drawn over an image
};

/// @} planet_module

}  // namespace planet
}  // namespace chrono

#endif
