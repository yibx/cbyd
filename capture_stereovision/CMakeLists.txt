cmake_minimum_required(VERSION 3.14)
project(capture_box_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/3rdparty/include)
link_directories(${PROJECT_SOURCE_DIR}/3rdparty/lib)

aux_source_directory(./src SRC)

add_executable(capture_box_demo ${SRC})
target_link_libraries(capture_box_demo PRIVATE srt pthread)
