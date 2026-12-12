# Onion-LO++ (ICRA 2026) -- headless ROS 1 Noetic replication image.
#
# Catkin workspace /ws: livox_ros_driver v2.6.0 (upstream; the copy bundled in this repo lacks its
# CMakeLists.txt) on top of Livox-SDK v2.3.0, plus this repo's onion-lo++ package (onion_lo_plus_node).
#
# Build:
#   docker build --progress=plain -t osrr/huashu996__onion-lo-plus:demo .
#
# Demo (Livox Avia CustomMsg bag, e.g. the LI-Init avia_500ms_indoor.bag, see docker/fetch_data.sh):
#   docker run --rm --name osrr_onionlo -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=16 \
#       -v <data>:/data osrr/huashu996__onion-lo-plus:demo
#     -> plays /data/avia_500ms_indoor.bag (or BAG=/data/<other>.bag) into onion_lo_plus_node with the
#        repo's config/livox.yaml, writes the TUM trajectory to /data/out/onion_traj.txt and prints
#        per-scan timing, start-to-end drift and "[demo] RESULT: PASS|FAIL".
# Options: -e BAG=/data/x.bag  -e RATE=0.5 (rosbag play rate)  -e DRIFT_MAX=0.5 (m, PASS threshold)
#          -e GT=/data/gt_tum.txt (optional TUM ground truth -> evo APE)
# Hilti 2022 exp14_basement_2 (Hesai PointCloud2) with ground truth, through the relay adapter:
#   docker run --rm --name osrr_onionlo_hilti -e NVIDIA_VISIBLE_DEVICES=void -v <hilti>:/data -e BAG=/data/exp14_basement_2.bag \
#       -e TOPIC=/hesai/pandar -e RELAY_FIELD=timestamp -e MIN_RANGE=1.0 -e CONFIG=/opt/demo/hilti.yaml \
#       -e GT=/data/exp14_basement_2_imu.txt -e DRIFT_MAX=100 osrr/huashu996__onion-lo-plus:demo
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git python3-pip python3-numpy procps \
        libeigen3-dev libpcl-dev libceres-dev libfmt-dev libtbb-dev liboctomap-dev \
        ros-noetic-sophus ros-noetic-pcl-ros ros-noetic-tf ros-noetic-tf2-sensor-msgs \
        ros-noetic-eigen-conversions ros-noetic-octomap ros-noetic-octomap-msgs \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir evo==1.28.0 scipy==1.10.1

# Livox-SDK (only needed so livox_ros_driver builds; the node only uses its CustomMsg)
RUN git clone --depth 1 -b v2.3.0 https://github.com/Livox-SDK/Livox-SDK.git /opt/Livox-SDK \
    && cd /opt/Livox-SDK/build && cmake .. && make -j4 && make install && rm -rf /opt/Livox-SDK
RUN mkdir -p /ws/src && cd /ws/src \
    && git clone --depth 1 -b v2.6.0 https://github.com/Livox-SDK/livox_ros_driver.git

COPY onion-lo++ /ws/src/onion-lo++
# One-line crash guard (empty time segment -> segfault in UndistortRawPoints; hit on the Hilti Hesai bag)
COPY docker/patches /opt/patches
RUN cd /ws/src && git apply -p1 /opt/patches/*.patch && rm -f onion-lo++/results/Onion.txt
RUN cd /ws && source /opt/ros/noetic/setup.bash \
    && catkin_make -j4 -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -n 40 \
    && test -x /ws/devel/lib/onion_lo_plus/onion_lo_plus_node

COPY docker/demo /opt/demo
RUN chmod +x /opt/demo/*.sh /opt/demo/*.py
CMD ["/opt/demo/run_demo.sh"]
