set(TESTS
    utest_PLANET_surface
    utest_PLANET_quadtree
)

list(APPEND LIBS Chrono_core)
list(APPEND LIBS Chrono_planet)

message(STATUS "Add unit test programs for PLANET module")
build_utests(YES "${TESTS}" "planet" "${LIBS}")
