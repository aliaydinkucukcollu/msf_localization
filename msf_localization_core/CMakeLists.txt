cmake_minimum_required(VERSION 3.8)
project(msf_localization_core)

# ==============================================================================
# Compiler Options
# ==============================================================================

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(
        -Wall
        -Wextra
        -Wpedantic
    )
endif()

# ==============================================================================
# C++ Standard
# ==============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==============================================================================
# Library
# ==============================================================================

add_library(${PROJECT_NAME}
    src/filters/lkf.cpp
    src/filters/ekf.cpp
    src/filters/ukf.cpp
    src/filters/eskf.cpp
    src/filters/filter_creator.cpp
)

target_include_directories(${PROJECT_NAME}
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

# dependencies
find_package(Eigen3 REQUIRED)

target_link_libraries(${PROJECT_NAME}
    PUBLIC Eigen3::Eigen
)

# ==============================================================================
# Examples
# ==============================================================================

add_executable(lkf_demo
    examples/lkf_demo.cpp
)

target_link_libraries(lkf_demo
    PRIVATE ${PROJECT_NAME}
)

add_executable(ekf_demo
    examples/ekf_demo.cpp
)

target_link_libraries(ekf_demo
    PRIVATE ${PROJECT_NAME}
)

add_executable(ukf_demo
    examples/ukf_demo.cpp
)

target_link_libraries(ukf_demo
    PRIVATE ${PROJECT_NAME}
)

add_executable(eskf_demo
    examples/eskf_demo.cpp
)

target_link_libraries(eskf_demo
    PRIVATE ${PROJECT_NAME}
)

# ==============================================================================
# Unit Tests (GoogleTest)
# ==============================================================================
# Built only when this package is the top-level project (colcon builds it as
# its own package), not when it is added with add_subdirectory() from
# msf_localization_ros2, so the tests are not built and run twice.

option(BUILD_TESTING "Build the unit tests" ON)

if(BUILD_TESTING AND CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    find_package(GTest QUIET)

    if(GTest_FOUND)
        include(CTest) # enables testing and writes the CTest config colcon expects
        include(GoogleTest)

        foreach(test_name
            test_lkf
            test_ekf
            test_ukf
            test_eskf
            test_filter_creator
            test_motion_model
        )
            add_executable(${test_name} test/${test_name}.cpp)
            target_link_libraries(${test_name}
                PRIVATE ${PROJECT_NAME} GTest::gtest_main
            )
            gtest_discover_tests(${test_name})
        endforeach()
    else()
        message(WARNING
            "GTest not found, unit tests are not built "
            "(install with: sudo apt install libgtest-dev)")
    endif()
endif()

# ==============================================================================
# Installation
# ==============================================================================

install(
    TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(
    DIRECTORY include/
    DESTINATION include
)