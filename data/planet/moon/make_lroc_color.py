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
# Makes lroc_color.jpg, the Moon preset's ground image, from a color map of NASA's CGI Moon Kit
# (https://svs.gsfc.nasa.gov/4720, made from LROC Wide Angle Camera mosaics). The kit's maps run from 180 deg west.
#
# The kit's maria are dark next to its highlands, and its colors are strong. Seen from a rover, whose view holds one
# of them alone, both look wrong: the dark end is lifted here and some of the saturation taken out.
#
#     python3 make_lroc_color.py lroc_color_poles_4k.tif lroc_color.jpg    (needs numpy and Pillow)
#
# =============================================================================

import argparse

import numpy as np
from PIL import Image

GAMMA = 0.55      # exponent on the sRGB values: under 1 lifts the dark end
SATURATION = 0.8  # share of the color kept


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", help="lroc_color_poles_4k.tif of the CGI Moon Kit")
    parser.add_argument("output", help="the JPEG to write")
    args = parser.parse_args()

    rgb = (np.asarray(Image.open(args.source).convert("RGB"), dtype=np.float32) / 255) ** GAMMA
    grey = rgb.mean(axis=2, keepdims=True)
    rgb = np.clip(grey + SATURATION * (rgb - grey), 0, 1)
    Image.fromarray(np.rint(255 * rgb).astype(np.uint8)).save(args.output, quality=90)


if __name__ == "__main__":
    main()
