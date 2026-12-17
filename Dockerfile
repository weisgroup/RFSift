# RFSift (Tang, Zhang et al., "Conquering Textureless with RF-referenced Monocular Vision for MAV State
# Estimation", ICRA 2021) - headless, CPU-only, ROS 1 Melodic / Ubuntu 18.04 / Ceres 1.13 / OpenCV 3.2.
#
# The paper's sensors (MYNT EYE S camera + Nooploop LinkTrack AoA UWB pair) and its recordings are not
# public. The demo replays the public EuRoC V1_01_easy sequence (left camera + IMU) through the RFSift
# estimator and adds UWB range/AoA messages (nlink_parser/LinktrackAoaNodeframe0) simulated from the
# Vicon ground truth for one anchor; it compares the configurations of the config file's switch table
# (VINS only, VINS+UWB, RFSift = VINS+UWB+RF-sifting) on the original and on contrast-reduced images.
#
# Build (3 parallel jobs):
#   docker build --progress=plain -t osrr/weisgroup__rfsift:demo .
# Data: EuRoC V1_01_easy in ASL format (ground truth) and as a rosbag (/cam0/image_raw, /imu0):
#   docker/demo/fetch_euroc.sh /path/to/data V1_01_easy  (-> /path/to/data/EuRoC/V1_01_easy/mav0/...)
#   (if /data/bags/V1_01_easy.bag is missing, run_demo.sh converts the ASL folder to $OUT/bags/ first)
# Run:
#   docker run --rm --cpus=3 --name osrr_rfsift -e NVIDIA_VISIBLE_DEVICES=void \
#       -e ROS_MASTER_URI=http://localhost:11369 -v /path/to/data:/data:ro -v /path/to/out:/out \
#       -e OUT=/out osrr/weisgroup__rfsift:demo
#   Prints ATE per configuration, whether VINS+UWB / RFSift lowered the error vs VINS, and
#   "[demo] RESULT: PASS|FAIL" (PASS = every configuration produced a trajectory over > 80 % of the run).
#   Environment: SEQ (V1_01_easy), MODES ("vins vinsuwb rfsift"), TEXTURE ("orig low"), RATE (bag rate, 1.0).
FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres-dev libgoogle-glog-dev libeigen3-dev libsuitesparse-dev \
        ros-melodic-serial ros-melodic-tf ros-melodic-image-transport ros-melodic-cv-bridge \
        ros-melodic-rosbag ros-melodic-rostest python-numpy python-opencv \
    && rm -rf /var/lib/apt/lists/*

# Workspace: upstream packages unchanged + stand-ins for the MYNT EYE SDK (see docker/mynteye_stub).
COPY camera_models /catkin_ws/src/RFSift/camera_models
COPY vins_estimator /catkin_ws/src/RFSift/vins_estimator
COPY nlink_parser /catkin_ws/src/RFSift/nlink_parser
COPY loop_fusion /catkin_ws/src/RFSift/loop_fusion
COPY global_fusion /catkin_ws/src/RFSift/global_fusion
COPY config /catkin_ws/src/RFSift/config
COPY support_files /catkin_ws/src/RFSift/support_files
COPY docker/mynt_eye_ros_wrapper /catkin_ws/src/mynt_eye_ros_wrapper
COPY docker/mynteye_stub /opt/mynteye_stub

# nlink_parser was vendored without its git submodule src/utils/nlink/nlink_unpack; the vendored
# nlink_parser matches upstream nooploop-dev/nlink_parser 03be9a2 (2020-06-23), whose submodule
# pointer is nlink_unpack 6e6aed3.
ARG NLINK_UNPACK=6e6aed3bcc9d37bedab28a87f47cb25ef2a9fa8d
ADD https://github.com/nooploop-dev/nlink_unpack/archive/${NLINK_UNPACK}.tar.gz /tmp/nlink_unpack.tar.gz
RUN mkdir -p /catkin_ws/src/RFSift/nlink_parser/src/utils/nlink/nlink_unpack \
    && tar xzf /tmp/nlink_unpack.tar.gz --strip-components=1 \
           -C /catkin_ws/src/RFSift/nlink_parser/src/utils/nlink/nlink_unpack \
    && rm /tmp/nlink_unpack.tar.gz

# (the nlink_parser gtest calls ros::init + NodeHandle, i.e. needs a master: run_demo.sh runs it.)
# nlink_parser links a bare "serial" (wjwwood/serial installed to /usr/local in its README); the
# apt package ros-melodic-serial puts libserial.so in /opt/ros/melodic/lib -> add it to the link path.
WORKDIR /catkin_ws
RUN . /opt/ros/melodic/setup.sh \
    && export LIBRARY_PATH=/opt/ros/melodic/lib \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release -Dmynteye_DIR=/opt/mynteye_stub \
    && catkin_make -j3 tests

COPY docker/demo /opt/demo
RUN chmod 755 /opt/demo/*.sh /opt/demo/*.py \
    && useradd -m -u 1000 rfsift \
    && mkdir -p /out && chown rfsift /out

ENV ROS_MASTER_URI=http://localhost:11369 OUT=/out
USER rfsift
WORKDIR /home/rfsift
ENTRYPOINT ["/opt/demo/run_demo.sh"]
CMD []
