# Google Test setup
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
)

# For Windows: Prevent overriding the parent project's compiler/linker settings
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# Enable Google Test
include(GoogleTest)

# Test files
set(TEST_SOURCES
    test_video_processor.cpp
    test_feature_detector.cpp
    test_map_builder.cpp
)

# Create test executable
add_executable(slam_tests ${TEST_SOURCES})
target_link_libraries(slam_tests
    slam_lib
    GTest::gtest_main
    GTest::gmock
)

# Discover tests
gtest_discover_tests(slam_tests)

# Add custom test target
add_custom_target(run_tests
    COMMAND slam_tests
    DEPENDS slam_tests
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Running SLAM unit tests..."
)
