cmake_minimum_required(VERSION 3.10)
project(assist_cgal)
# cmake_policy(SET CMP0074 NEW)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)
# set(CMAKE_BUILD_TYPE RelWithDebInfo)

include_directories(src/)


file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

set(CGAL_DATA_DIR "/usr")
set(assist_cgal_ROOT "/usr")

find_package(assist_core REQUIRED)
find_package(assist_image REQUIRED)
find_package(assist_cimg REQUIRED)

find_package(CGAL REQUIRED COMPONENTS ImageIO)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core assist_image assist_cimg CGAL::CGAL CGAL::CGAL_ImageIO)

cmake_policy(SET CMP0074 NEW)

assist_create_plugin(${PROJECT_NAME})
