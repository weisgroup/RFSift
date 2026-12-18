# Minimal stand-in for the MYNT-EYE-S-SDK ROS wrapper (replication only): only the GetInfo service
# type (same definition and MD5 as the header vendored in vins_estimator) and a calibration server.
cmake_minimum_required(VERSION 2.8.3)
project(mynt_eye_ros_wrapper)
find_package(catkin REQUIRED COMPONENTS message_generation rospy)
add_service_files(FILES GetInfo.srv)
generate_messages()
catkin_package(CATKIN_DEPENDS message_runtime)
catkin_install_python(PROGRAMS scripts/calib_info_server.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
