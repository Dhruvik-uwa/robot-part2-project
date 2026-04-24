cmake_minimum_required(VERSION 3.8)
project(ariaNode)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

set(ARIA_ROOT "$ENV{ARIA_ROOT}")
if(NOT ARIA_ROOT)
  set(ARIA_ROOT "/opt/AriaCoda")
endif()

find_path(ARIA_INCLUDE_DIR
  NAMES Aria/Aria.h
  PATHS "${ARIA_ROOT}/include" "/usr/local/Aria/include" "/usr/local/include"
  REQUIRED
)

find_library(ARIA_LIBRARY
  NAMES Aria
  PATHS "${ARIA_ROOT}/lib" "/usr/local/Aria/lib" "/usr/local/lib"
  REQUIRED
)

add_executable(ariaNode src/ariaNode.cpp)
ament_target_dependencies(ariaNode geometry_msgs rclcpp)
target_include_directories(ariaNode PRIVATE "${ARIA_INCLUDE_DIR}")
target_link_libraries(ariaNode "${ARIA_LIBRARY}" pthread dl rt)
set_target_properties(ariaNode PROPERTIES
  BUILD_RPATH "${ARIA_ROOT}/lib"
  INSTALL_RPATH "${ARIA_ROOT}/lib"
)

install(TARGETS ariaNode DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
