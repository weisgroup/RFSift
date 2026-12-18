# Build-time stand-in for the MYNT-EYE-S-SDK CMake package (replication only, not part of RFSift).
# vins_estimator/CMakeLists.txt builds vins_s_node against vins_lib_s (the RFSift parameter reader in
# src/estimator/mynt_eye_ros_wrapper/get_calib_info.cpp) only if find_package(mynteye 2.3.3) succeeds.
# That reader uses no SDK symbol: it queries the /mynteye/get_info ROS service (vendored GetInfo.h).
# An empty INTERFACE target therefore satisfies "target_link_libraries(... mynteye)".
if(NOT TARGET mynteye)
  add_library(mynteye INTERFACE IMPORTED)
endif()
set(mynteye_FOUND TRUE)
