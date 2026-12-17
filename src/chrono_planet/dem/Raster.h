#ifndef CH_PLANET_RASTER_H
#define CH_PLANET_RASTER_H

// One elevation raster, held in memory and sampled by longitude and latitude. Internal: includes GDAL headers.

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "chrono_planet/ChGeoGrid.h"
#include "chrono_planet/dem/ChGeoTiffStack.h"
#include "chrono_planet/dem/Projection.h"

namespace chrono {
namespace planet {

class Raster {
  public:
    // Throws std::runtime_error if the file cannot be used.
    Raster(const ChGeoTiffSource& source, const ChPlanetBody& body);

    bool IsOverlay() const { return m_overlay; }
    double GetPixelSize() const { return m_pixel_size; }  // degrees on the ground

    // Whether it has ground in a box (degrees).
    bool Meets(double min_lon, double max_lon, double min_lat, double max_lat) const;

    // Heights over a grid and how much each counts, from 0 (there is none) to 1 (well inside).
    void Sample(const ChGeoGrid& grid, std::vector<double>& heights, std::vector<double>& weights) const;
    double GetWeight(double lon, double lat) const;

  private:
    void Load(const std::string& path, const OGRSpatialReference& body_lon_lat);
    void FlattenIfLonLat(const Projection& to_lon_lat);
    void CloseAroundBody();
    void FindPole();
    void FindFootprint(const Projection* to_lon_lat);
    void MeasureDistances();

    void Locate(const ChGeoGrid& grid, std::vector<double>& columns, std::vector<double>& rows) const;
    double GetWeightAtPixel(double column, double row) const;
    double Interpolate(double column, double row) const;

    int m_width = 0, m_height = 0;
    std::vector<float> m_heights;               // NaN where there are none
    std::array<double, 6> m_transform;          // GDAL's, from pixels to the raster's coordinates
    std::unique_ptr<Projection> m_projection;   // from longitude and latitude to those, or null if they are the same
    bool m_around_body = false;                 // holds every longitude and latitude, with its first columns repeated after its last

    // A projection centered on a pole: where the pole is, and which way around it longitude goes (0: not such a one)
    double m_pole_x = 0, m_pole_y = 0, m_pole_sense = 0;

    double m_min_lon, m_max_lon, m_min_lat, m_max_lat;  // longitudes may run past 180
    double m_pixel_size;
    bool m_overlay;

    std::vector<unsigned char> m_distances;  // of every pixel to the nearest hole or faded edge, in pixels. Empty: there are none
    double m_feather;                         // pixels
};

}  // namespace planet
}  // namespace chrono

#endif
