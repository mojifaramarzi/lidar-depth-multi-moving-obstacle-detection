cmake_minimum_required(VERSION 3.8)
project(fusion_obstacle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation features search)
find_package(Eigen3 REQUIRED)

set(ROS_DEPS
  rclcpp sensor_msgs std_msgs geometry_msgs visualization_msgs
  pcl_conversions tf2_ros tf2_sensor_msgs
)

find_library(CSF_LIBRARY NAMES CSF libCSF
  PATHS /usr/local/lib /usr/lib /usr/lib/x86_64-linux-gnu)

include_directories(include ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

# ═══ نود اصلی: فیوژن + تشخیص مانع ═══
add_executable(ground_segmentation_fusion_node
  src/ground_segmentation_fusion_ros.cpp
  src/ground_segmentation.cpp
  src/obstacle_detection.cpp
)
ament_target_dependencies(ground_segmentation_fusion_node ${ROS_DEPS})
target_link_libraries(ground_segmentation_fusion_node ${PCL_LIBRARIES} ${CSF_LIBRARY})

# ═══ نود ارزیابی ═══
add_executable(evaluation_node src/evaluation_node.cpp)
ament_target_dependencies(evaluation_node ${ROS_DEPS})
target_link_libraries(evaluation_node ${PCL_LIBRARIES})

install(TARGETS
  ground_segmentation_fusion_node
  evaluation_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
        DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/stamp_arrival_republisher.py
        DESTINATION lib/${PROJECT_NAME})
ament_package()
