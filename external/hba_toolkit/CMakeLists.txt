cmake_minimum_required(VERSION 3.16)
project(hba_offline LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search)
find_package(Ceres REQUIRED)
find_package(GTSAM REQUIRED)
find_package(OpenMP)

add_executable(hba
  src/main.cpp
  src/io.cpp
  src/pgo.cpp
  src/ba.cpp
  src/loops.cpp)

target_include_directories(hba PRIVATE src ${PCL_INCLUDE_DIRS})
target_compile_definitions(hba PRIVATE ${PCL_DEFINITIONS})
target_link_libraries(hba PRIVATE gtsam Ceres::ceres Eigen3::Eigen ${PCL_LIBRARIES})
if(OpenMP_CXX_FOUND)
  target_link_libraries(hba PRIVATE OpenMP::OpenMP_CXX)
endif()
target_compile_options(hba PRIVATE -O3)
