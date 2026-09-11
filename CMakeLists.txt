cmake_minimum_required(VERSION 2.6)
project(cbyd)
add_definitions(-DELPP_THREAD_SAFE)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=armv8-a -mtune=native -ffast-math -funroll-loops -fomit-frame-pointer")
add_definitions(-DEIGEN_NO_DEBUG -DEIGEN_VECTORIZE_NEON -DNDEBUG)
set(CMAKE_BUILD_TYPE "Debug")

# 全局替换不安全localtime为localtime_r
#add_compile_definitions(localtime(x)=localtime_r(x, &tm_buf_tmp))

find_package(PCL 1.13.0 REQUIRED)
find_package(Eigen3 REQUIRED)
include_directories(${PCL_INCLUDE_DIRS}  ./include ./include/stereovision ./third-party/X86/libhv/include ./include/LSSDK/Include ./third-party/X86/yaml/include 
./third-party/rapidjson/include ./third-party/spdlog/include ./third-party/X86/srt/include)
link_directories(${PCL_LIBRARY_DIRS} ./lib ./third-party/X86/yaml/lib ./third-party/X86/libhv/lib ./third-party/X86/srt/lib)
add_definitions(${PCL_DEFINITIONS})
#add_library(test_pcl $(./LSSDK))

add_executable(cbyd ./src/main.cpp ./src/point_cloud_acquirer.cpp ./src/point_cloud_fuser.cpp
./src/six_dof_calculator.cpp ./src/data_outputter.cpp ./src/system_state_manager.cpp ./src/wharf_dock_checker.cpp 
./src/Logger.cpp ./src/config_loader.cpp ./src/lidar_bg_diff.cpp ./src/industrial_mqtt_client.cpp ./src/file_clean.cpp ./src/ship_static_detector.cpp
./include/stereovision/srt_capture_workflow.cpp ./include/stereovision/srt_controller.cpp ./include/stereovision/srt_receiver.cpp)
 
target_link_libraries (cbyd ${PCL_LIBRARIES} yaml-cpp pthread hv srt) 
#install(TARGETS test_pcl RUNTIME DESTINATION bin)
