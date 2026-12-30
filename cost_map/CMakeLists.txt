cmake_minimum_required(VERSION 3.8)
project(cost_map)

add_compile_options(-O3)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(OpenMP)
if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()
ament_auto_find_build_dependencies()
if(NOT TARGET spdlog::spdlog)
  find_package(spdlog REQUIRED)
endif()

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/main.cpp
)
target_include_directories(${PROJECT_NAME}_component PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
)

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN      "map_tools::CostMap"
  EXECUTABLE  ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_component
  ${OpenCV_LIBS}
  spdlog::spdlog
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  ament_auto_add_executable(test_cost_map test/test_cost_map.cpp)
  target_include_directories(test_cost_map PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_cost_map ${OpenCV_LIBS} spdlog::spdlog)
  add_test(NAME test_cost_map COMMAND test_cost_map)
endif()

ament_auto_package()
