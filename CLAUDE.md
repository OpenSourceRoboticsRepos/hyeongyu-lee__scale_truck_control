# CLAUDE.md

## What this is

`scale_truck_control` is the ROS 1 software of **Cyclops: Open Platform for Scale Truck Platooning**
(Lee et al., ICRA 2022, arXiv 2202.05385). Three 1/14-scale semi-trailer trucks (LV, FV1, FV2) drive in a
platoon. Each truck has a Jetson AGX Xavier (high-level), an OpenCR 1.0 (low-level motor control), a USB
camera (lane keeping) and an RPLidar A3 (gap to the preceding trailer).

## Layout

- `src/ScaleTruckController.cpp`, `nodes/control_node.cpp`: Xavier node `scale_truck_control`. It runs a loop
  that spawns a lane-detection thread and an object (gap) thread. It publishes `xav2lrc` (steer angle, gap,
  target vel/gap) and talks to the other trucks with ZeroMQ RADIO/DISH (draft API) over
  `udp://239.255.255.250:8080`, using groups LV -> FV1 -> FV2 and payload `"<zipcode> <vel> <dist>"`.
- `src/lane_detect.cpp`: undistortion, bird's-eye warp, threshold, sliding windows, quadratic fit, and a
  speed-scheduled lateral law (K1/K2 polynomials in `config/*.yaml`). Upstream uses `cv::cuda`.
- `src/lrc.cpp`, `nodes/lrc_node.cpp`: Local Resiliency Coordinator. It relays xav2lrc to the OpenCR
  (`lrc2ocr`) and runs an encoder-fault observer (alpha). It exchanges UDP multicast with the CRC on port 9392.
- `src/zmq_class.cpp`, `src/sock_udp.cpp`: communication helpers.
- `etc/OpenCR/{LV,FV1,FV2}/*.ino`: firmware. `setSPEED()` holds the gap PD (FVs) and the FF + anti-windup PI
  velocity controller, plus the inverse quadratic motor map (Table II of the paper).
- `etc/Controller/crc`: Central Resiliency Coordinator (plain C++). `etc/Controller/Controller`: Qt GUI. The
  GUI's raw-UDP protocol (port 9307) does not match the ZMQ protocol the Xavier code uses.
- `config/`: per-truck yaml files (LV/FV1/FV2) plus `config.yaml` and `lrc.yaml`. `launch/`: hardware launch
  files (usb_cam, rplidar, laser_filters, obstacle_detector, rosserial).

## Build (upstream)

JetPack 4.5.1, ROS Melodic, OpenCV 4.4 with CUDA at /usr/local, libzmq/cppzmq with DRAFT API, plus
`obstacle_detector`, `usb_cam`, `rplidar_ros` and `laser_filters` in a catkin workspace, then `catkin_make`.

## Docker (replication, hardware-free)

```
docker build --progress=plain -t osrr/hyeongyu-lee__scale_truck_control:demo .
docker run --rm --cpus=3 --name osrr_cyclops -e ROS_DOMAIN_ID=271 \
    -v /tmp/cyclops_out:/tmp/cyclops_out osrr/hyeongyu-lee__scale_truck_control:demo
```

- Base `ros:noetic-ros-base-focal` (x86, CPU only). Uses system OpenCV 4.2, libzmq 4.3.4 built with
  `--enable-drafts`, cppzmq 4.7.1, and a messages-only `obstacle_detector` (pinned bd59d40).
- `docker/patch_upstream.py` edits the in-image copy only. It relaxes the CMake requirements (OpenCV 4, no
  Boost python) and swaps the CUDA lane pipeline for identical CPU OpenCV calls.
  `--fix-zipcode` builds the diagnostic variant in `/ws_fix`.
- Built without optimisation, like a plain `catkin_make`. Upstream non-void functions fall off the end, and at
  -O2 under GCC 9 every node and the CRC segfault. Messages are generated first because the upstream libraries
  lack message dependencies.
- `docker/cyclops_sim/` (catkin package):
  - `ocr_<T>`: OpenCR emulator. It compiles `LrcCallback` and `setSPEED` verbatim from the `.ino` files (see
    `docker/cyclops_sim/extract_firmware.sh`; only the uninitialised locals `u`, `u_k` are zero-initialised).
  - `control_center`: ZMQ RADIO to group LV.
  - `world_sim.py`: plant from the paper's quadratic motor map with a ±8% gain mismatch and tau 0.3 s, lidar
    gap as `obstacle_detector/Obstacles`, synthetic distorted lane images per truck, scenario, metrics.
  - `launch/platoon_demo.launch`: three namespaced trucks (lv, fv1, fv2), each running unmodified
    scale_truck_control + LRC + emulator. Overrides: `ref_vel` (feed-forward the LV relays), `truck_info`
    (LRC index, missing from the yaml files), LRC log path, console off.
- `docker/run_demo.sh` (default CMD): roscore on port 11571 plus the CRC, then RUNS
  `upstream:s2 fixed:s2 fixed:s1`. It prints `[sim]` traces, `[demo]` metrics and
  `[demo] RESULT:` (upstream code, Scenario 2) / `[demo] RESULT_FIXED:`.

## Known upstream issues found while replicating

- `objectdetectInThread()` uses `if(zipcode_.compare("00000"))`, which is true for the followers. The FVs
  therefore run the "LV" safety slow-down law: when the gap is below 1.5 m the feed-forward drops to
  safety_vel 0.45 m/s. The steady gap becomes about `ref + (v_LV - 0.45)/Kp_dist`, so the FVs do not
  converge to the gap reference.
- The FV feed-forward is the preceding truck's static `params/ref_vel` (default 0, so the FVs would never
  move). In the paper it is the preceding truck's saturated velocity reference.
- `params/truck_info` is never set, so every LRC/OpenCR would use index 0 (no gap control).
- The LRC observer latches alpha (encoder fault) with no recovery. It runs in a busy loop, and so does the CRC.
