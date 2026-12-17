#=============================================================================
# CMake configuration file for the Chrono Planet module
#
# Cannot be used stand-alone (it's loaded by CMake config. file in parent dir.)
#=============================================================================

option(CH_ENABLE_MODULE_PLANET "Enable the Chrono Planet module (GeoTIFF DEM terrain with quadtree LOD)" OFF)

# Return now if this module is not enabled
if(NOT CH_ENABLE_MODULE_PLANET)
  return()
endif()

message(STATUS "\n==== Chrono Planet module ====\n")

#-----------------------------------------------------------------------------
# GDAL reads the GeoTIFFs. CMake's own FindGDAL provides the GDAL::GDAL target.
#-----------------------------------------------------------------------------

find_package(GDAL REQUIRED)
message(STATUS "GDAL version: ${GDAL_VERSION}")

#-----------------------------------------------------------------------------
# ISA for the terrain core's grid loops. Contraction stays off so every build
# sums the same bits; "native" is faster but not reproducible across machines.
#-----------------------------------------------------------------------------

set(CH_PLANET_SIMD "off" CACHE STRING "Planet module grid-loop ISA: off (the compiler's baseline), avx2 (x86-64 only) or native")
set_property(CACHE CH_PLANET_SIMD PROPERTY STRINGS off avx2 native)
if(CH_PLANET_SIMD STREQUAL "avx2" AND NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  message(WARNING "CH_PLANET_SIMD=avx2 needs an x86-64 target, not ${CMAKE_SYSTEM_PROCESSOR}; using off")
  set(CH_PLANET_SIMD "off" CACHE STRING "Planet module grid-loop ISA: off (the compiler's baseline), avx2 (x86-64 only) or native" FORCE)
endif()
if(CH_PLANET_SIMD STREQUAL "native")
  set(CH_PLANET_SIMD_FLAGS "$<$<CXX_COMPILER_ID:GNU,Clang>:-march=native;-ffp-contract=off>")
elseif(CH_PLANET_SIMD STREQUAL "avx2")
  set(CH_PLANET_SIMD_FLAGS "$<$<CXX_COMPILER_ID:GNU,Clang>:-mavx2;-ffp-contract=off>")
else()
  set(CH_PLANET_SIMD_FLAGS "$<$<CXX_COMPILER_ID:GNU,Clang>:-ffp-contract=off>")
endif()

#-----------------------------------------------------------------------------

set(Chrono_PLANET_FILES
    ChApiPlanet.h
    ChGeoGrid.h
    ChLevelOfDetail.h
    ChLevelOfDetail.cpp
    ChPlanetBody.h
    ChPlanetBody.cpp
    ChCompaction.h
    ChCompaction.cpp
    ChGroundImage.h
    ChPlanetSurface.h
    ChPlanetSurface.cpp
    ChPlanetVisualMesh.h
    ChPlanetVisualMesh.cpp
    ChRockBodies.h
    ChRockBodies.cpp
    ChSiteFrame.h
    ChSiteHoles.h
    ChSiteHoles.cpp
    ChTilePlacement.h
    ChTilePlacement.cpp
)
source_group("" FILES ${Chrono_PLANET_FILES})

set(Chrono_PLANET_TERRAIN_FILE_FILES
    terrain_file/ChPlanetTerrainFactory.h
    terrain_file/ChPlanetTerrainFactory.cpp
    terrain_file/ChPlanetTerrainFile.h
    terrain_file/ChPlanetTerrainFile.cpp
    terrain_file/ChTerrainFileEntry.h
    terrain_file/ChTerrainFileEntry.cpp
    terrain_file/TerrainFileTypes.h
    terrain_file/TerrainFileTypes.cpp
)
source_group("terrain_file" FILES ${Chrono_PLANET_TERRAIN_FILE_FILES})

set(Chrono_PLANET_PAINTERS_FILES
    painters/ChDeformationPainter.h
    painters/ChDeformationPainter.cpp
    painters/ChImagePainter.h
    painters/ChImagePainter.cpp
    painters/ChMaterialVariants.h
    painters/ChMaterialVariants.cpp
    painters/ChTilePainter.h
)
source_group("painters" FILES ${Chrono_PLANET_PAINTERS_FILES})

set(Chrono_PLANET_CORE_FILES
    core/Perlin.h
    core/Perlin.cpp
    core/PlanetMath.h
)
source_group("core" FILES ${Chrono_PLANET_CORE_FILES})

set(Chrono_PLANET_SAMPLERS_FILES
    samplers/ChElevationSampler.h
    samplers/ChElevationSampler.cpp
    samplers/ChElevationFunction.h
    samplers/ChElevationFunction.cpp
    samplers/ChNoiseElevation.h
    samplers/ChNoiseElevation.cpp
)
source_group("samplers" FILES ${Chrono_PLANET_SAMPLERS_FILES})

set(Chrono_PLANET_DEM_FILES
    dem/ChDemCatalog.h
    dem/ChDemCatalog.cpp
    dem/ChRasterDownload.h
    dem/ChRasterDownload.cpp
    dem/ChGeoTiffStack.h
    dem/ChGeoTiffStack.cpp
    dem/GeoTIFFLoader.h
    dem/GeoTIFFLoader.cpp
    dem/Projection.h
    dem/Projection.cpp
)
source_group("dem" FILES ${Chrono_PLANET_DEM_FILES})

set(Chrono_PLANET_LOD_FILES
    lod/ChLodCriterion.h
    lod/ChDistanceLod.h
    lod/ChDistanceLod.cpp
    lod/ChScreenSpaceLod.h
    lod/ChScreenSpaceLod.cpp
    lod/ChPlanetQuadtree.h
    lod/ChPlanetQuadtree.cpp
    lod/ChTileSunlight.h
    lod/ChTileSunlight.cpp
    lod/ChTileMesh.h
    lod/ChTileMesh.cpp
    lod/ChTileVertex.h
    lod/QuadtreeTile.h
    lod/QuadtreeTile.cpp
    lod/TileBounds.h
    lod/TileBounds.cpp
    lod/TileMeshBuilder.h
    lod/TileMeshBuilder.cpp
)
source_group("lod" FILES ${Chrono_PLANET_LOD_FILES})

set(Chrono_PLANET_FILTERS_FILES
    filters/ChSurfaceFilter.h
    filters/ChSurfaceFilter.cpp
    filters/ChClampFilter.h
    filters/ChClampFilter.cpp
    filters/ChFilterChain.h
    filters/ChFilterChain.cpp
    filters/ChFunctionFilter.h
    filters/ChFunctionFilter.cpp
    filters/ChRegionFilter.h
    filters/ChRegionFilter.cpp
    filters/ChScaleFilter.h
    filters/ChScaleFilter.cpp
    filters/ChDynamicFilter.h
    filters/ChDynamicFilter.cpp
    filters/ChDeformationFilter.h
    filters/ChDeformationFilter.cpp
)
source_group("filters" FILES ${Chrono_PLANET_FILTERS_FILES})

set(Chrono_PLANET_GEOMETRY_FILES
    geometry/ChRockShape.h
    geometry/ChRockShape.cpp
)
source_group("geometry" FILES ${Chrono_PLANET_GEOMETRY_FILES})

set(Chrono_PLANET_PROCEDURAL_FILES
    procedural/ChReliefLayer.h
    procedural/ChReliefLayer.cpp
    procedural/ChBaseReliefLayer.h
    procedural/ChBaseReliefLayer.cpp
    procedural/ChCraterLayer.h
    procedural/ChCraterLayer.cpp
    procedural/ChSizeFrequency.h
    procedural/ChPowerLawSizeFrequency.h
    procedural/ChPowerLawSizeFrequency.cpp
    procedural/ChNeukumSizeFrequency.h
    procedural/ChNeukumSizeFrequency.cpp
    procedural/ChMinimumSizeFrequency.h
    procedural/ChMinimumSizeFrequency.cpp
    procedural/ChRockField.h
    procedural/ChRockField.cpp
    procedural/ChRockLayer.h
    procedural/ChRockLayer.cpp
    procedural/ChRoughnessLayer.h
    procedural/ChRoughnessLayer.cpp
    procedural/FieldGrid.h
    procedural/SphereLattice.h
)
source_group("procedural" FILES ${Chrono_PLANET_PROCEDURAL_FILES})


# Presets for particular bodies. They use only the public API above; nothing in the
# core includes them.
set(Chrono_PLANET_PLANETS_FILES
    planets/earth/ChEarth.h
    planets/earth/ChEarth.cpp
    planets/mars/ChMars.h
    planets/mars/ChMars.cpp
    planets/moon/ChMoon.h
    planets/moon/ChMoon.cpp
    planets/ChPlanetPreset.h
    planets/ChPlanetPreset.cpp
)
source_group("planets" FILES ${Chrono_PLANET_PLANETS_FILES})

# The grid loops in these files only vectorise if the compiler may hoist
# floating-point work out of a conditional and skip the errno check on sqrt.
# Neither changes a result and nothing here reads errno.
set_source_files_properties(
    procedural/ChBaseReliefLayer.cpp
    procedural/ChCraterLayer.cpp
    procedural/ChRockLayer.cpp
    procedural/ChRoughnessLayer.cpp
    dem/ChGeoTiffStack.cpp
    lod/ChTileSunlight.cpp
    lod/TileMeshBuilder.cpp
    PROPERTIES COMPILE_OPTIONS "$<$<CXX_COMPILER_ID:GNU,Clang>:-fno-math-errno;-fno-trapping-math>"
)

#-----------------------------------------------------------------------------
# In most cases, you do not need to edit the lines below.

add_library(Chrono_planet
    ${Chrono_PLANET_FILES}
    ${Chrono_PLANET_CORE_FILES}
    ${Chrono_PLANET_SAMPLERS_FILES}
    ${Chrono_PLANET_DEM_FILES}
    ${Chrono_PLANET_TERRAIN_FILE_FILES}
    ${Chrono_PLANET_PAINTERS_FILES}
    ${Chrono_PLANET_LOD_FILES}
    ${Chrono_PLANET_FILTERS_FILES}
    ${Chrono_PLANET_GEOMETRY_FILES}
    ${Chrono_PLANET_PROCEDURAL_FILES}
    ${Chrono_PLANET_PLANETS_FILES}
)
add_library(Chrono::planet ALIAS Chrono_planet)

set_target_properties(Chrono_planet PROPERTIES DEBUG_POSTFIX ${CH_DEBUG_POSTFIX})

if(CH_WHOLE_PROG_OPT)
  set_target_properties(Chrono_planet PROPERTIES COMPILE_FLAGS "/GL")
  set_target_properties(Chrono_planet PROPERTIES LINK_FLAGS "/LTCG")
endif()

if(CH_STATIC)
  set_target_properties(Chrono_planet PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

if(MSVC)
  set_target_properties(Chrono_planet PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
endif()

target_compile_definitions(Chrono_planet PRIVATE $<$<COMPILE_LANGUAGE:CXX>:CH_API_COMPILE_PLANET>)

target_compile_options(Chrono_planet PRIVATE ${CH_PLANET_SIMD_FLAGS})

# GDAL stays inside the DEM implementation; installed headers do not include it.
# Users link GDAL but need not have its headers.
target_link_libraries(Chrono_planet PUBLIC Chrono_core PRIVATE GDAL::GDAL)

install(TARGETS Chrono_planet
        EXPORT ChronoTargets
        RUNTIME DESTINATION bin
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        INCLUDES DESTINATION include/chrono_planet)

#-------------------------------------------------------------------------------
# Add the Chrono_planet_terraingen library: TerrainGen terrains as samplers and rock fields
#-------------------------------------------------------------------------------

option(CH_PLANET_ENABLE_TERRAINGEN "Build the TerrainGen adapters of Chrono::Planet (needs the terraingen CMake package)" OFF)

if(CH_PLANET_ENABLE_TERRAINGEN)
  # A release of https://github.com/alexmaietta/terraingen, or an install of a build of it: point terraingen_DIR at
  # its lib/cmake/terraingen. Its API is not yet stable; the adapters are written against 0.3.0.
  find_package(terraingen 0.3 CONFIG REQUIRED)
  message(STATUS "Add Chrono_planet_terraingen library (TerrainGen ${terraingen_VERSION})")

  set(Chrono_PLANET_TERRAINGEN_FILES
      terraingen/ChTerrainGenFile.h
      terraingen/ChTerrainGenFile.cpp
      terraingen/ChTerrainGenRocks.h
      terraingen/ChTerrainGenRocks.cpp
      terraingen/ChTerrainGenSampler.h
      terraingen/ChTerrainGenSampler.cpp
  )
  source_group("terraingen" FILES ${Chrono_PLANET_TERRAINGEN_FILES})

  add_library(Chrono_planet_terraingen ${Chrono_PLANET_TERRAINGEN_FILES})
  add_library(Chrono::planet_terraingen ALIAS Chrono_planet_terraingen)

  set_target_properties(Chrono_planet_terraingen PROPERTIES DEBUG_POSTFIX ${CH_DEBUG_POSTFIX})

  if(CH_STATIC)
    set_target_properties(Chrono_planet_terraingen PROPERTIES POSITION_INDEPENDENT_CODE ON)
  endif()

  if(MSVC)
    set_target_properties(Chrono_planet_terraingen PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
  endif()

  target_compile_definitions(Chrono_planet_terraingen PRIVATE $<$<COMPILE_LANGUAGE:CXX>:CH_API_COMPILE_PLANET>)
  # For code that uses the adapters only where they were built
  target_compile_definitions(Chrono_planet_terraingen INTERFACE CHRONO_PLANET_TERRAINGEN)

  # TerrainGen's headers are not part of the adapters' own, so it is linked privately
  target_link_libraries(Chrono_planet_terraingen PUBLIC Chrono_planet PRIVATE terraingen::terraingen)

  install(TARGETS Chrono_planet_terraingen
          EXPORT ChronoTargets
          RUNTIME DESTINATION bin
          LIBRARY DESTINATION lib
          ARCHIVE DESTINATION lib
          INCLUDES DESTINATION include/chrono_planet)
endif()

#-------------------------------------------------------------------------------
# Install files
#-------------------------------------------------------------------------------

# Public headers only: core/, the tile building behind ChPlanetQuadtree, and the helpers of dem/, procedural/,
# geometry/ and terrain_file/ are internal, and no public header includes them.
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/
        DESTINATION include/chrono_planet
        FILES_MATCHING PATTERN "*.h"
        PATTERN "core" EXCLUDE
        PATTERN "GeoTIFFLoader.h" EXCLUDE
        PATTERN "Projection.h" EXCLUDE
        PATTERN "TerrainFileTypes.h" EXCLUDE
        PATTERN "FieldGrid.h" EXCLUDE
        PATTERN "SphereLattice.h" EXCLUDE
        PATTERN "QuadtreeTile.h" EXCLUDE
        PATTERN "TileBounds.h" EXCLUDE
        PATTERN "TileMeshBuilder.h" EXCLUDE)

# Dependencies on other Chrono components, for the exported ChronoConfig.
set(DEPENDENCIES_PLANET "" PARENT_SCOPE)

#-------------------------------------------------------------------------------
# Add the Chrono_planet_vsg library: the quadtree terrain as a VSG plugin
#-------------------------------------------------------------------------------

if(CH_ENABLE_MODULE_VSG)
  message(STATUS "Add Chrono_planet_vsg library")

  set(Chrono_PLANET_VSG_FILES
      visualization/ChPlanetVisualizationVSG.h
      visualization/ChPlanetVisualizationVSG.cpp
      visualization/BackgroundThread.h
      visualization/BackgroundThread.cpp
      visualization/ChGroundDetail.h
      visualization/ChTileDrawsVSG.h
      visualization/ChTileDrawsVSG.cpp
      visualization/ChTileLoaderVSG.h
      visualization/ChTileLoaderVSG.cpp
      visualization/ChTileNormalsVSG.h
      visualization/ChTileNormalsVSG.cpp
  )
  source_group("visualization" FILES ${Chrono_PLANET_VSG_FILES})

  add_library(Chrono_planet_vsg ${Chrono_PLANET_VSG_FILES})
  add_library(Chrono::planet_vsg ALIAS Chrono_planet_vsg)

  set_target_properties(Chrono_planet_vsg PROPERTIES DEBUG_POSTFIX ${CH_DEBUG_POSTFIX})

  if(CH_WHOLE_PROG_OPT)
    set_target_properties(Chrono_planet_vsg PROPERTIES COMPILE_FLAGS "/GL")
    set_target_properties(Chrono_planet_vsg PROPERTIES LINK_FLAGS "/LTCG")
  endif()

  if(CH_STATIC)
    set_target_properties(Chrono_planet_vsg PROPERTIES POSITION_INDEPENDENT_CODE ON)
  endif()

  if(MSVC)
    set_target_properties(Chrono_planet_vsg PROPERTIES MSVC_RUNTIME_LIBRARY ${CH_MSVC_RUNTIME_LIBRARY})
  endif()

  target_compile_definitions(Chrono_planet_vsg PRIVATE $<$<COMPILE_LANGUAGE:CXX>:CH_API_COMPILE_PLANET>)

  target_link_libraries(Chrono_planet_vsg PUBLIC Chrono_planet Chrono_vsg)

  install(TARGETS Chrono_planet_vsg
          EXPORT ChronoTargets
          RUNTIME DESTINATION bin
          LIBRARY DESTINATION lib
          ARCHIVE DESTINATION lib
          INCLUDES DESTINATION include/chrono_planet)
endif()
