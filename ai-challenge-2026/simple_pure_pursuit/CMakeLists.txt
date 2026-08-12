cmake_minimum_required(VERSION 3.8)
project(simple_pure_pursuit)

find_package(autoware_cmake REQUIRED)
autoware_package()

# find dependencies
find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_executable(simple_pure_pursuit
  src/simple_pure_pursuit_node.cpp
  src/simple_pure_pursuit.cpp
)

ament_auto_add_library(simple_pure_pursuit_node SHARED
  src/simple_pure_pursuit.cpp
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gtest(test_simple_pure_pursuit
    test/test_simple_pure_pursuit_helper.cpp
  )
  target_link_libraries(test_simple_pure_pursuit
    simple_pure_pursuit_node
  )
endif()

ament_auto_package()
