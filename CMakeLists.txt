cmake_minimum_required(VERSION 3.28)
project(RaySense VERSION 0.1.0 LANGUAGES CXX)

include(FetchContent)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build static dependencies")
set(SFML_BUILD_AUDIO OFF CACHE BOOL "Unused for the initial window")
set(SFML_BUILD_NETWORK OFF CACHE BOOL "Unused for the initial window")
FetchContent_Declare(SFML
    GIT_REPOSITORY https://github.com/SFML/SFML.git
    GIT_TAG 0fa201c969e48ecc253581c5841ce73f44d42f49 # SFML 3.0.2
    GIT_SHALLOW FALSE)
FetchContent_MakeAvailable(SFML)

# Algorithm modules are shared by the application and headless unit tests.
add_library(raysense_core STATIC
    src/geometry.cpp
    src/scan.cpp
    src/clustering.cpp
    src/occupancy.cpp)
target_include_directories(raysense_core PUBLIC include)
target_compile_features(raysense_core PUBLIC cxx_std_20)
target_link_libraries(raysense_core PUBLIC SFML::Graphics)

add_executable(raysense
    src/main.cpp
    src/application.cpp
    src/world.cpp
    src/renderer.cpp)
target_link_libraries(raysense PRIVATE raysense_core)
set_target_properties(raysense PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

function(raysense_warnings target)
    set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()
raysense_warnings(raysense_core)
raysense_warnings(raysense)

include(CTest)
option(RAYSENSE_ENABLE_TESTS "Fetch GoogleTest and enable future unit tests" OFF)
if(BUILD_TESTING AND RAYSENSE_ENABLE_TESTS)
    FetchContent_Declare(googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG v1.15.2
        GIT_SHALLOW TRUE)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
    include(GoogleTest)
    add_subdirectory(tests)
endif()

add_executable(clustering_benchmark EXCLUDE_FROM_ALL
    benchmarks/clustering_benchmark.cpp
    src/world.cpp)
target_link_libraries(clustering_benchmark PRIVATE raysense_core)
raysense_warnings(clustering_benchmark)
