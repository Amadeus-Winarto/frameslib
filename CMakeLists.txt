cmake_minimum_required(VERSION 3.16)
project(
  "frames"
  VERSION 0.1.0
  DESCRIPTION
  "A frames library for working with frames and coordinate system"
)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Boost REQUIRED)
find_package(roscpp QUIET)

if(roscpp_FOUND)
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}
    CATKIN_DEPENDS roscpp
  )

  include_directories(
    include
    ${catkin_INCLUDE_DIRS}
  )
else()
  include_directories(include)
endif()

add_compile_options(-fconstexpr-depth=4096 -Wall -Wextra -Wpedantic -O3)

add_library(${PROJECT_NAME} tests/src/tests.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_23)
target_link_libraries(${PROJECT_NAME} Boost::headers)

if(roscpp_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC HAS_ROS)
  add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})
endif()

add_subdirectory(examples)