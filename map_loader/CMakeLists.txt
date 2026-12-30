cmake_minimum_required(VERSION 3.8)
project(map_loader)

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
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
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
  PLUGIN "map_tools::MapLoader"
  EXECUTABLE ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_component
  ${OpenCV_LIBS}
  yaml-cpp
  spdlog::spdlog
)

install(
  DIRECTORY map launch
  DESTINATION share/${PROJECT_NAME}/
)

install(
  PROGRAMS scripts/dummy_scan_pub.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  ament_auto_add_executable(test_map_loader test/test_map_loader.cpp)
  target_include_directories(test_map_loader PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_map_loader ${OpenCV_LIBS} yaml-cpp spdlog::spdlog)
  add_test(NAME test_map_loader COMMAND test_map_loader)
endif()

ament_auto_package()
