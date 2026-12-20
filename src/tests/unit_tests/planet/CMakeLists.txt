set(TESTS
    utest_PLANET_surface
    utest_PLANET_dem
    utest_PLANET_cached_sampler
    utest_PLANET_quadtree
    utest_PLANET_extension
)

list(APPEND LIBS Chrono_core)
list(APPEND LIBS Chrono_planet)

message(STATUS "Add unit test programs for PLANET module")
build_utests(YES "${TESTS}" "planet" "${LIBS}")

# The TerrainGen adapters, where they were built
if(TARGET Chrono_planet_terraingen)
    list(APPEND LIBS Chrono_planet_terraingen)
    build_utests(YES "utest_PLANET_terraingen" "planet" "${LIBS}")
endif()

# The VSG plugin, where it was built
if(TARGET Chrono_planet_vsg)
    list(APPEND LIBS Chrono_planet_vsg)
    build_utests(YES "utest_PLANET_vsg" "planet" "${LIBS}")
endif()
