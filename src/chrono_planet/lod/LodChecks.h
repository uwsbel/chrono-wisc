#ifndef CH_PLANET_LOD_CHECKS_H
#define CH_PLANET_LOD_CHECKS_H

// Argument checks shared by the level-of-detail rules. Internal to the library.

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/utils/ChConstants.h"

#include "chrono_planet/lod/ChLodCriterion.h"

namespace chrono {
namespace planet {

// Pixels per radian at the center of a view, checked.
inline double PixelsPerRadian(const char* who, double fov, int viewport_height, double max_pixels, double merge_ratio) {
    if (!(fov > 0 && fov < CH_PI) || viewport_height <= 0 || !(max_pixels > 0) || !(merge_ratio >= 1))
        throw std::invalid_argument(std::string(who) + ": needs a field of view in (0, pi), a positive viewport height and max_pixels, and a merge_ratio of at least 1");
    return 0.5 * viewport_height / std::tan(0.5 * fov);
}

// A list of rules to combine: not empty, and none null.
inline void CheckRules(const char* who, const std::vector<std::shared_ptr<const ChLodCriterion>>& rules) {
    if (rules.empty() || std::any_of(rules.begin(), rules.end(), [](const auto& rule) { return !rule; }))
        throw std::invalid_argument(std::string(who) + ": needs at least one rule, none of them null");
}

}  // namespace planet
}  // namespace chrono

#endif
