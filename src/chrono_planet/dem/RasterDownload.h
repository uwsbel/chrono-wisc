#ifndef CH_PLANET_RASTER_DOWNLOAD_H
#define CH_PLANET_RASTER_DOWNLOAD_H

#include <string>
#include <vector>

namespace chrono {
namespace planet {

// Makes a GeoTIFF at `path` from a raster on the web, of which it reads what the gdal_translate options ask for. Throws
// std::runtime_error, leaving no file, if that fails.
void DownloadRaster(const std::string& url, const std::vector<std::string>& options, const std::string& path);

}  // namespace planet
}  // namespace chrono

#endif
