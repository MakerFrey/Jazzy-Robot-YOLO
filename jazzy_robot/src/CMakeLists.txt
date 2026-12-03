cmake_minimum_required(VERSION 3.8)
project(jazzy_robot)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn)
find_package(Torch REQUIRED)

# AprilTag PID Approach Controller.
add_executable(pid_node src/pid_node.cpp)
target_compile_features(pid_node PRIVATE cxx_std_17)
target_include_directories(pid_node PRIVATE include)
ament_target_dependencies(pid_node 
  apriltag_msgs 
  geometry_msgs 
  rclcpp 
  std_msgs 
  tf2 
  tf2_ros
)

# AprilTag & YOLO Comparison Log.
add_executable(compare_tag src/compare_tag.cpp)
ament_target_dependencies(compare_tag 
  apriltag_msgs 
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2 
  tf2_ros
)

# YOLO detection node.
add_executable(centroid_node src/centroid_node.cpp)
ament_target_dependencies(centroid_node 
  cv_bridge 
  geometry_msgs 
  rclcpp 
  sensor_msgs
)
target_include_directories(centroid_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(centroid_node ${OpenCV_LIBS} ${TORCH_LIBRARIES})
set_target_properties(centroid_node 
  PROPERTIES 
  INSTALL_RPATH_USE_LINK_PATH TRUE
)

# Install executables & assets.
install(TARGETS pid_node compare_tag centroid_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models rviz urdf worlds DESTINATION share/${PROJECT_NAME})

set(tag_model_dir
"${CMAKE_CURRENT_SOURCE_DIR}/../../gazebo_apriltag_harmonic/models")
if(NOT EXISTS "${tag_model_dir}/Apriltag36_11_00004/model.sdf")
  message(FATAL_ERROR "Generate Harmonic tag models.")
endif()
install(DIRECTORY "${tag_model_dir}/" 
  DESTINATION share/${PROJECT_NAME}/models
)

ament_package()