cmake_minimum_required(VERSION 3.8)
project(pointcloud_removal)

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
find_package(PCL REQUIRED)
ament_auto_find_build_dependencies()
if(NOT TARGET spdlog::spdlog)
  find_package(spdlog REQUIRED)
endif()

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/main.cpp
)
target_include_directories(${PROJECT_NAME}_component PRIVATE
  include
  ${PCL_INCLUDE_DIRS}
)

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN      "map_tools::PointCloudRemoval"
  EXECUTABLE  ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_component
  ${PCL_LIBRARIES}
  spdlog::spdlog
)
target_compile_definitions(${PROJECT_NAME}_component PRIVATE ${PCL_DEFINITIONS})

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  ament_auto_add_executable(test_pointcloud_removal test/test_pointcloud_removal.cpp)
  target_include_directories(test_pointcloud_removal PRIVATE include ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_pointcloud_removal ${PCL_LIBRARIES} spdlog::spdlog)
  target_compile_definitions(test_pointcloud_removal PRIVATE ${PCL_DEFINITIONS})
  add_test(NAME test_pointcloud_removal COMMAND test_pointcloud_removal)
endif()

ament_auto_package()
