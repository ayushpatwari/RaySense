add_executable(raysense_tests
    geometry_tests.cpp
    ray_tests.cpp
    scan_tests.cpp
    clustering_tests.cpp
    occupancy_tests.cpp)
target_link_libraries(raysense_tests PRIVATE raysense_core GTest::gtest_main)
raysense_warnings(raysense_tests)
gtest_discover_tests(raysense_tests)
