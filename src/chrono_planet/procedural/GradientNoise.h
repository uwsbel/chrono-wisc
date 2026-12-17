#ifndef CH_PLANET_GRADIENT_NOISE_H
#define CH_PLANET_GRADIENT_NOISE_H

// Gradient (Perlin) noise on a lattice of unit cells, internal to the procedural layers.

namespace chrono {
namespace planet {
namespace field {

// A rotation of the lattice.
struct Rotation {
    double cosine, sine;
};

// Adds amplitude * noise to each of `count` samples, at the points (x0 + i * stepX, y) as rotated. With `shaped`, the
// noise n becomes n|n|, which is flat near zero and keeps the peaks.
void addGradientNoiseRow(double x0, double stepX, double y, const Rotation& rotation, int salt, double amplitude, bool shaped, int count, double* samples);

}  // namespace field
}  // namespace planet
}  // namespace chrono

#endif
