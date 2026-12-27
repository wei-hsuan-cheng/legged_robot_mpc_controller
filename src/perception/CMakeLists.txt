find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

# Independent ROS processes: no perception work runs in the MPC solve thread.
add_library(legged_robot_terrain_perception SHARED
  ElevationMapper.cpp
  MapProcessing.cpp
  PlaneSegmentation.cpp
  ros_conversions.cpp
)
target_compile_features(legged_robot_terrain_perception PUBLIC cxx_std_17)
target_include_directories(legged_robot_terrain_perception PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(legged_robot_terrain_perception SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(legged_robot_terrain_perception PUBLIC Eigen3::Eigen ${OpenCV_LIBRARIES})
ament_target_dependencies(legged_robot_terrain_perception PUBLIC
  grid_map_core geometry_msgs sensor_msgs std_msgs visualization_msgs
)

foreach(node IN ITEMS elevation_mapping_node plane_segmentation_node)
  add_executable(${node} ${node}.cpp)
  target_link_libraries(${node} legged_robot_terrain_perception)
  ament_target_dependencies(${node}
    grid_map_ros grid_map_msgs rclcpp tf2 tf2_eigen tf2_ros
  )
endforeach()

install(TARGETS legged_robot_terrain_perception LIBRARY DESTINATION lib)
install(TARGETS elevation_mapping_node plane_segmentation_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test IN ITEMS elevation_mapping plane_segmentation)
    ament_add_gtest(terrain_${test}_test
      ${PROJECT_SOURCE_DIR}/tests/terrain_perception/${test}_test.cpp TIMEOUT 60)
    target_link_libraries(terrain_${test}_test legged_robot_terrain_perception)
  endforeach()
endif()
