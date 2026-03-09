cmake_minimum_required(VERSION 3.10)
project(OCSort VERSION 1.0 LANGUAGES CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find Eigen3
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

# Add library
add_library(ocsort_lib
    src/KalmanFilter.cpp
    src/KalmanBoxTracker.cpp
    src/Utilities.cpp
    src/Association.cpp
    src/OCSort.cpp
    src/lapjv.cpp
)

target_include_directories(ocsort_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIR}
)

# Build shared library
set_target_properties(ocsort_lib PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION 1
)

# Build main executable
add_executable(ocsort_cpp_tracker main.cpp)
target_link_libraries(ocsort_cpp_tracker ocsort_lib)

# Installation rules
install(TARGETS ocsort_lib
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/
    DESTINATION include/ocsort
)

# Print configuration summary
message(STATUS "")
message(STATUS "OCSort Configuration:")
message(STATUS "  Version: ${PROJECT_VERSION}")
message(STATUS "  C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "  Eigen3 Include Dir: ${EIGEN3_INCLUDE_DIR}")
message(STATUS "  Build Example: ${BUILD_EXAMPLE}")
message(STATUS "")
