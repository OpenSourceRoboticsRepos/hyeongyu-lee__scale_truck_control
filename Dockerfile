# Cyclops: Open Platform for Scale Truck Platooning (ICRA 2022) -- hardware-free replication.
#
# Upstream targets Jetson AGX Xavier (JetPack 4.5.1, ROS Melodic, OpenCV 4.4 + CUDA),
# OpenCR 1.0, USB camera and RPLidar A3.  This image builds the ROS package on
# x86 / CPU only (ROS Noetic, system OpenCV 4.2, libzmq 4.3.4 with DRAFT API for
# RADIO/DISH), replaces the CUDA lane-detection calls by the same CPU OpenCV calls
# (docker/patch_upstream.py, applied to the in-image copy only), builds the
# obstacle_detector messages, the Central Resiliency Coordinator (etc/Controller/crc)
# and a small harness (docker/cyclops_sim): the real OpenCR firmware controller
# extracted from etc/OpenCR/*.ino into an emulator, a ZMQ control center and a
# 3-truck world simulator (plant + lidar gap + synthetic camera images).
#
# Build:  docker build --progress=plain -t osrr/hyeongyu-lee__scale_truck_control:demo .
# Run:    docker run --rm --cpus=3 --name osrr_cyclops -e ROS_DOMAIN_ID=271 \
#             -v /tmp/cyclops_out:/tmp/cyclops_out osrr/hyeongyu-lee__scale_truck_control:demo
#         (runs docker/run_demo.sh: paper Scenario 2 then Scenario 1, ~2.5 min,
#          prints [demo] metrics and "[demo] RESULT: PASS|FAIL"; ROS master on port 11571)
#         SCENARIOS=s1 / s2 via -e SCENARIOS="s2"; ROS_PORT to change the master port.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget pkg-config libopencv-dev python3-opencv python3-numpy \
        libboost-thread-dev libsodium-dev \
        ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-geometry-msgs \
        ros-noetic-sensor-msgs ros-noetic-std-msgs ros-noetic-message-generation ros-noetic-message-runtime \
    && rm -rf /var/lib/apt/lists/*

# ZeroMQ with DRAFT API (ZMQ_RADIO/ZMQ_DISH used by zmq_class.cpp) + cppzmq header
RUN cd /tmp && wget -q https://github.com/zeromq/libzmq/releases/download/v4.3.4/zeromq-4.3.4.tar.gz \
    && tar xzf zeromq-4.3.4.tar.gz && cd zeromq-4.3.4 \
    && ./configure --prefix=/usr/local --enable-drafts --with-libsodium --disable-static >/dev/null \
    && make -j3 >/dev/null && make install && ldconfig \
    && cd /tmp && wget -q https://github.com/zeromq/cppzmq/archive/refs/tags/v4.7.1.tar.gz -O cppzmq.tgz \
    && tar xzf cppzmq.tgz && cp cppzmq-4.7.1/zmq.hpp cppzmq-4.7.1/zmq_addon.hpp /usr/local/include/ \
    && rm -rf /tmp/zeromq-4.3.4* /tmp/cppzmq*

# obstacle_detector (tysik, pinned) -- messages only
RUN mkdir -p /ws/src && cd /ws/src && git clone -q https://github.com/tysik/obstacle_detector.git \
    && cd obstacle_detector && git checkout -q bd59d405b2284f05c46f7b99cb9cb4247934e2ff
COPY docker/obstacle_detector_msgs/CMakeLists.txt /ws/src/obstacle_detector/CMakeLists.txt

COPY . /ws/src/scale_truck_control
RUN rm -rf /ws/src/scale_truck_control/etc/Controller/crc/build \
    && python3 /ws/src/scale_truck_control/docker/patch_upstream.py /ws/src/scale_truck_control \
    && cp -r /ws/src/scale_truck_control/docker/cyclops_sim /ws/src/cyclops_sim \
    && touch /ws/src/scale_truck_control/docker/CATKIN_IGNORE

# Built without optimisation like upstream's plain catkin_make: several upstream
# functions fall off the end without returning (int/void* thread functions); with
# GCC 9 -O2 this UB segfaults every node and the CRC.
# upstream CMakeLists lacks add_dependencies(<lib> ..._generate_messages_cpp) for the
# two libraries -> generate the messages first, then build everything
RUN . /opt/ros/noetic/setup.sh && cd /ws \
    && catkin_make -j3 scale_truck_control_generate_messages_cpp obstacle_detector_generate_messages_cpp >/dev/null \
    && catkin_make -j3 2>&1 | grep -vE "warning|note:|^\s+[0-9|]|~~~|\^" | tail -60 \
    && test -x devel/lib/scale_truck_control/scale_truck_control && test -x devel/lib/scale_truck_control/LRC \
    && test -x devel/lib/cyclops_sim/ocr_FV1 && test -x devel/lib/cyclops_sim/control_center

# Diagnostic variant (overlay workspace /ws_fix, used only with VARIANTS=fixed):
# same build plus the one-line LV/FV branch fix described in docker/patch_upstream.py
RUN mkdir -p /ws_fix/src && cp -r /ws/src/scale_truck_control /ws_fix/src/ \
    && python3 /ws/src/scale_truck_control/docker/patch_upstream.py /ws_fix/src/scale_truck_control --fix-zipcode \
    && . /ws/devel/setup.sh && cd /ws_fix \
    && catkin_make -j3 scale_truck_control_generate_messages_cpp >/dev/null && catkin_make -j3 >/dev/null \
    && test -x /ws_fix/devel/lib/scale_truck_control/scale_truck_control

# Central Resiliency Coordinator (etc/Controller/crc)
RUN mkdir -p /ws/crc && cd /ws/src/scale_truck_control/etc/Controller/crc \
    && g++ -O0 -std=c++14 -Iincludes $(pkg-config --cflags opencv4) main.cpp crc.cpp sock_udp.cpp -o /ws/crc/crc -lpthread

WORKDIR /ws
CMD ["/ws/src/scale_truck_control/docker/run_demo.sh"]
