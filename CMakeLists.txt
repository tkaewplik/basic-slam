cmake_minimum_required(VERSION 3.15)
project(SLAMProject VERSION 1.0.0 LANGUAGES CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -O3")
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g -O0")

# Output directories
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)

# Find required packages
find_package(OpenCV 4 REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# Optional: Pangolin for visualization
find_package(Pangolin QUIET)
if(Pangolin_FOUND)
    message(STATUS "Pangolin found - building with visualization support")
    add_definitions(-DUSE_PANGOLIN)
else()
    message(WARNING "Pangolin not found - visualization will be limited")
endif()

# Include directories
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

if(Pangolin_FOUND)
    include_directories(${Pangolin_INCLUDE_DIRS})
endif()

# Source files
set(SLAM_SOURCES
    src/VideoProcessor.cpp
    src/FeatureDetector.cpp
    src/MapBuilder.cpp
    src/Visualizer.cpp
)

# Create SLAM library
add_library(slam_lib SHARED ${SLAM_SOURCES})
target_link_libraries(slam_lib
    ${OpenCV_LIBS}
    Eigen3::Eigen
)

if(Pangolin_FOUND)
    target_link_libraries(slam_lib ${Pangolin_LIBRARIES})
endif()

# Main executable
add_executable(slam_project src/main.cpp)
target_link_libraries(slam_project slam_lib)

# Enable testing
option(BUILD_TESTING "Build tests" ON)
if(BUILD_TESTING)
    enable_testing()
    add_subdirectory(tests)
endif()

# Installation rules
install(TARGETS slam_project slam_lib
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
)

install(DIRECTORY include/
    DESTINATION include/slam_project
    FILES_MATCHING PATTERN "*.h"
)

# Print configuration summary
message(STATUS "")
message(STATUS "========== SLAM Project Configuration ==========")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "OpenCV version: ${OpenCV_VERSION}")
message(STATUS "Eigen3 version: ${EIGEN3_VERSION_STRING}")
if(Pangolin_FOUND)
    message(STATUS "Pangolin: Found")
else()
    message(STATUS "Pangolin: Not found (optional)")
endif()
message(STATUS "================================================")
message(STATUS "")
