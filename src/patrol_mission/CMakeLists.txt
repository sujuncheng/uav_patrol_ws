cmake_minimum_required(VERSION 3.0.2)
project(patrol_mission)
find_package(catkin REQUIRED COMPONENTS
  rospy std_msgs std_srvs geometry_msgs sensor_msgs rosgraph_msgs mavros_msgs tf message_generation)
catkin_python_setup()
add_message_files(FILES ReleaseStamped.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
catkin_install_python(PROGRAMS scripts/mission_node.py scripts/field_sim.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/field_view.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../config/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
  PATTERN "local" EXCLUDE)
if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(${CMAKE_CURRENT_SOURCE_DIR}/../../tests TIMEOUT 240)
endif()
