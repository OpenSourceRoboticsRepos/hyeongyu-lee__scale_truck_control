# (replication) messages-only build of tysik/obstacle_detector: scale_truck_control
# only needs obstacle_detector/Obstacles; the lidar nodes and RViz plugins are not
# needed without a real RPLidar (avoids pulling rviz/Qt into the image).
cmake_minimum_required(VERSION 3.0.2)
project(obstacle_detector)
find_package(catkin REQUIRED COMPONENTS message_generation std_msgs geometry_msgs)
add_message_files(FILES CircleObstacle.msg SegmentObstacle.msg Obstacles.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs geometry_msgs)
