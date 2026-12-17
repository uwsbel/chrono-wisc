# =============================================================================
# PROJECT CHRONO - http://projectchrono.org
#
# Copyright (c) 2026 projectchrono.org
# All rights reserved.
#
# Use of this source code is governed by a BSD-style license that can be found
# in the LICENSE file at the top level of the distribution and at
# http://projectchrono.org/license-chrono.txt.
#
# =============================================================================
# Authors: bgwitt
# =============================================================================
#
# Makes rock_normal.png and rock_occlusion.png, which give rocks of any color a surface. Both come from one height
# field that repeats in x and y: fractal relief with pits, and cracks between plates. Every run gives the same maps.
#
#     python3 make_rock_maps.py    (needs numpy and Pillow; writes next to this file)
#
# =============================================================================

from pathlib import Path

import numpy as np
from PIL import Image

SIZE = 512  # pixels along a side


def fractal(rng, slope, longest):
    """Noise of zero mean and unit deviation whose amplitudes fall as frequency^-slope, from `longest` waves a side."""
    fx, fy = np.meshgrid(np.fft.fftfreq(SIZE, 1 / SIZE), np.fft.rfftfreq(SIZE, 1 / SIZE), indexing="ij")
    frequency = np.hypot(fx, fy)
    amplitude = np.where(frequency >= longest, np.maximum(frequency, 1) ** -slope, 0)
    spectrum = amplitude * np.fft.rfft2(rng.standard_normal((SIZE, SIZE)))
    field = np.fft.irfft2(spectrum, s=(SIZE, SIZE))
    return (field - field.mean()) / field.std()


def cell_distances(rng, count, warp):
    """Distance from each pixel to the nearest and to the second nearest of `count` random points, in sides."""
    y, x = np.mgrid[0:SIZE, 0:SIZE] / SIZE
    x, y = x + warp * fractal(rng, 1.8, 2), y + warp * fractal(rng, 1.8, 2)
    nearest = np.full((2, SIZE, SIZE), np.inf)
    for px, py in rng.random((count, 2)):
        dx, dy = x - px, y - py
        distance = np.hypot(dx - np.round(dx), dy - np.round(dy))
        nearest = np.sort(np.concatenate([nearest, distance[None]]), axis=0)[:2]
    return nearest


def blur(field, sigma):
    """Gaussian blur across the repeating edges, `sigma` in pixels."""
    f = np.hypot(*np.meshgrid(np.fft.fftfreq(SIZE), np.fft.rfftfreq(SIZE), indexing="ij"))
    return np.fft.irfft2(np.fft.rfft2(field) * np.exp(-2 * (np.pi * f * sigma) ** 2), s=(SIZE, SIZE))


def main():
    rng = np.random.default_rng(7)
    height = 5.0 * fractal(rng, 2.0, 2) + 0.5 * fractal(rng, 1.4, 24)  # in pixels
    first, second = cell_distances(rng, 14, 0.02)
    height -= 5.0 * np.exp(-((second - first) / 0.008) ** 2) * np.clip(0.5 + 0.8 * fractal(rng, 2.0, 2), 0, 1)
    pit, _ = cell_distances(rng, 160, 0.004)
    height -= 4.0 * np.clip(1 - (pit / 0.016) ** 2, 0, 1)

    dx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) / 2
    dy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) / 2
    normal = np.stack([-dx, -dy, np.ones_like(height)], axis=-1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)

    # Hollows are darker than what stands above its surroundings, at a small and a large scale
    relief = (height - blur(height, 4)) / 3 + (height - blur(height, 30)) / 14
    occlusion = np.clip(0.82 + 0.28 * np.tanh(relief) + 0.05 * fractal(rng, 1.5, 2), 0.3, 1.0)

    folder = Path(__file__).resolve().parent
    Image.fromarray(np.uint8(np.round(127.5 + 127.5 * normal))).save(folder / "rock_normal.png", optimize=True)
    Image.fromarray(np.uint8(np.round(255 * occlusion))).convert("RGB").save(folder / "rock_occlusion.png", optimize=True)


if __name__ == "__main__":
    main()
