#ifndef CH_PLANET_TILEMESHBUILDER_H
#define CH_PLANET_TILEMESHBUILDER_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "chrono/core/ChVector3.h"

#include "chrono_planet/lod/ChTileMesh.h"
#include "chrono_planet/lod/TileBounds.h"

namespace chrono {
namespace planet {

class ChPlanetSurface;

// The static-stage heights of a tile's two grids (see ChPlanetSurface::GetStaticElevationGrid), kept so a
// rebuild after a dynamic filter changes re-runs only the dynamic filters.
struct TileHeightCache {
    std::vector<double> fine, parent;
};

// Builds one tile's mesh from the planet surface.
class TileMeshBuilder {
public:
    explicit TileMeshBuilder(const std::shared_ptr<const ChPlanetSurface>& surface)
        : surface_(surface) {}

    // Builds an independent mesh. No per-build state is retained; repeated calls may
    // use different bounds and levels. Allocates mesh IDs and records profiling.
    // With a cache, its empty grids are filled and its filled ones reused.
    [[nodiscard]] ChTileMesh build(const TileBounds& bounds, int level, TileHeightCache* cache = nullptr) const;

    // Skirt depth in meters at level.
    static double skirtDepthForLevel(int level);

private:
    struct FineGrid {
        int side = 0;
        std::vector<double> positionsM, slopes;   // packed xyz positions and east/north slopes
        std::vector<float> uv;                    // packed tile-local UV pairs
    };
    struct ParentLattice {
        int side = 0, divisions = 0, fineCellsPerCell = 1;
        std::vector<double> positionsM, slopes;
    };
    struct GeometrySummary {
        ChVector3d centerM;
        double minElevationM, maxElevationM;
    };

    [[nodiscard]] static FineGrid sampleFineGrid(const TileBounds& bounds, int divisions, const ChPlanetSurface& surface, std::vector<double>* cache);
    [[nodiscard]] static std::optional<ParentLattice> sampleParentLattice(const TileBounds& bounds, int level, int divisions, const ChPlanetSurface& surface, std::vector<double>* cache);
    [[nodiscard]] static GeometrySummary summarizeGeometry(const std::vector<double>& positionsM, double sphereRadiusM);
    [[nodiscard]] static double boundingRadiusM(const std::vector<double>& positionsM, const ChVector3d& centerM, double skirtDepthM);
    [[nodiscard]] static std::vector<ChTileVertex> packVertices(const FineGrid& fine, const std::optional<ParentLattice>& parent,
                                                                const ChVector3d& centerM, double skirtDepthM);

    // The normal's east/north components divided by its up component.
    struct Slope2 {
        double east, north;
    };

    [[nodiscard]] static std::vector<double> smoothNormals(const std::vector<double>& positionsM, int side);
    [[nodiscard]] static Slope2 slopeAt(const ChVector3d& positionM, const ChVector3d& normal);
    [[nodiscard]] static std::vector<double> slopesFor(const std::vector<double>& positionsM, int side);
    // Bilinear parent samples at a fine-grid vertex; absent parent uses fine samples.
    [[nodiscard]] static ChVector3d parentPositionAt(const FineGrid& fine, const std::optional<ParentLattice>& parent, int row, int column);
    [[nodiscard]] static Slope2 parentSlopeAt(const FineGrid& fine, const std::optional<ParentLattice>& parent, int row, int column);
    [[nodiscard]] static double parentComponentAt(const ParentLattice& parent, const std::vector<double>& samples, int componentsPerSample,
                                                  int row, int column, int component);
    // The vertex at a fine-grid sample, at the given positions relative to the tile center.
    [[nodiscard]] static ChTileVertex vertexAt(const FineGrid& fine, size_t sample, const ChVector3d& positionM,
                                               const ChVector3d& parentPositionM, Slope2 parentSlope);

    // Shared read-only surface; every build owns its intermediate data.
    std::shared_ptr<const ChPlanetSurface> surface_;
};

}  // namespace planet
}  // namespace chrono

#endif   // CH_PLANET_TILEMESHBUILDER_H
