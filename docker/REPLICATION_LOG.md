---
venue: ICRA
year: 2022
repo: hyeongyu-lee__scale_truck_control
url: https://github.com/hyeongyu-lee/scale_truck_control
commit: 556de54
paper: "Cyclops: Open Platform for Scale Truck Platooning"
languages: C++ (ROS nodes, Arduino/OpenCR firmware, Qt GUI)
ros: ROS 1 Melodic upstream (replicated on ROS 1 Noetic)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/patch_upstream.py, docker/run_demo.sh, docker/obstacle_detector_msgs/CMakeLists.txt, docker/cyclops_sim/ (package.xml, CMakeLists.txt, extract_firmware.sh, src/ocr_emulator.cpp, src/control_center.cpp, scripts/world_sim.py, launch/platoon_demo.launch)
base_image: ros:noetic-ros-base-focal
gpu_required: no (upstream uses CUDA on Jetson; replaced by the same CPU OpenCV calls)
data: synthetic (lane images rendered through each truck's calibration/ROI; lidar gap and vehicle plant simulated); the upstream rosbags (3.6 GB each, Google Drive) were not used
demo: "3-truck hardware-free platoon: unmodified scale_truck_control + LRC nodes per truck, the OpenCR velocity/gap controller compiled from the .ino sketches, the CRC, ZMQ radio/dish + UDP multicast on localhost, and a world simulator; replays paper Scenario 2 (1.0 m/s, gap 1.2->0.6 m) and Scenario 1 (LV 0.6->1.2 m/s, gap 1.2 m)"
run_command: docker build --progress=plain -t osrr/hyeongyu-lee__scale_truck_control:demo . && docker run --rm --cpus=3 --name osrr_cyclops -e ROS_DOMAIN_ID=271 -v /tmp/cyclops_out:/tmp/cyclops_out osrr/hyeongyu-lee__scale_truck_control:demo
result: partial
result_detail: "Whole stack builds and runs CPU-only. Scenario 2 with the released code: gaps stay at 1.15 m vs a 0.6 m reference (RMS err 0.48/0.52 m) because the LV/FV branch test is inverted. With a one-line fix, FV1/FV2 gap RMS err is 0.008/0.037 m and both settle at 0.600 m (paper Fig. 8). Scenario 1: gap is 1.8 vs 1.2 m because of a static feed-forward. Lane steer sign is correct; ZMQ/UDP relay works."
fixes: "CPU replacements for cv::cuda lane pipeline (image copy only); CMake OpenCV 4.4@/usr/local -> system OpenCV 4, drop Boost python; libzmq 4.3.4 built with --enable-drafts + cppzmq 4.7.1 for RADIO/DISH; obstacle_detector messages-only build; generate messages before libraries (missing add_dependencies); build at -O0 (non-void functions without return segfault all nodes and the CRC at -O2); launch overrides: params/truck_info (never set upstream), params/ref_vel, LRC log path, console off; firmware emulator zero-initialises the uninitialised locals u/u_k in setSPEED"
image_size: 3.14 GB
build_minutes: 2
work_minutes: 75
date: "2026-12-06"
---

## Summary

Cyclops is the software for 1/14-scale platooning trucks. Each truck has a Jetson Xavier running ROS 1 Melodic and OpenCV/CUDA, an OpenCR motor controller, a USB camera and an RPLidar. No truck hardware is available, so I built the ROS package in Docker on x86 with CPU only. I closed the loop around the repository's own code with a simulator. Each of the three trucks (LV, FV1, FV2) runs:
- the unmodified `scale_truck_control` and `LRC` nodes (Xavier side);
- an OpenCR emulator that compiles `LrcCallback()`/`setSPEED()` verbatim from `etc/OpenCR/<T>/<T>.ino`. These hold the FF+AW-PI velocity controller, the PD gap controller and the inverse motor map.

These are shared by all trucks:
- the Central Resiliency Coordinator from `etc/Controller/crc`;
- a ZMQ control center;
- `world_sim.py`, which provides the plant (the paper's quadratic motor maps, ±8% gain mismatch, τ = 0.3 s), the lidar gap as `obstacle_detector/Obstacles`, and synthetic camera images.

All inter-truck traffic is real: ZMQ RADIO/DISH over UDP multicast between LV, FV1 and FV2, and UDP multicast between the LRCs and the CRC, all inside the container.

The platooning results only partly reproduce. With the code as released, the followers never reach the gap reference. A one-line inversion in `objectdetectInThread()` makes the followers run the leader's "safety slow-down" law. With that line flipped (the diagnostic `fixed` variant), paper Scenario 2 reproduces well: the gap ramps 1.2 → 0.6 m at 1.0 m/s and is tracked with RMS error under 4 cm. Scenario 1 does not reproduce even with the fix. Here the LV speeds up from 0.6 to 1.2 m/s. The followers' feed-forward is a static parameter (`params/ref_vel`), not the preceding truck's reference velocity as in the paper's equation (6). This leaves a steady gap offset of (v_LV − ref_vel)/K_GP = 0.6 m.

## Repository

- `src/`, `nodes/`, `include/`: the Xavier `scale_truck_control` node and the `LRC` node.
  - The Xavier node does lane detection (sliding windows, quadratic fit, speed-scheduled lateral law) and lidar gap extraction, and exchanges ZMQ RADIO/DISH messages with the other trucks.
  - LRC relays to the OpenCR, runs an encoder-fault observer and exchanges UDP multicast with the CRC.
- `etc/OpenCR/*.ino`: low-level firmware (velocity, gap and steering control).
- `etc/Controller/`: the CRC, plus a Qt GUI whose raw UDP (port 9307) protocol no longer matches the ZMQ protocol of the nodes.
- `config/*.yaml`: per-truck parameters (calibration, ROI, lateral gains, targets).
- `launch/`: hardware launch files (usb_cam, rplidar_ros, laser_filters, obstacle_detector, rosserial).
- No tests, no Docker, no sample data except two 3.6 GB rosbags on Google Drive, above the 2 GB limit.

## Steps

1. Read the README, CMake, nodes and firmware. I chose ROS Noetic (focal) over Melodic so cv_bridge and OpenCV 4 match without building OpenCV 4.4 from source.
   - The lane detector uses `cv::cuda` (remap, warpPerspective, Gaussian filter, cvtColor, threshold). `docker/patch_upstream.py` replaces these with the identical CPU calls in the image copy only.
   - CMake changes: drop the hard-coded `/usr/local` OpenCV 4.4.0 and the bogus Boost `python` component.
2. ZMQ: `zmq_class.cpp` needs the DRAFT API (ZMQ_RADIO/ZMQ_DISH, `set_group`, `join`). I built libzmq 4.3.4 with `--enable-drafts` and installed the cppzmq 4.7.1 headers.
3. obstacle_detector (tysik, pinned bd59d40): only its messages are needed, so I replaced its CMakeLists with a messages-only build. This avoids rviz/Qt.
4. Build error 1: my harness linked against `scale_truck_control` through catkin. Its `catkin_package(LIBRARIES scale_truck_control)` names an executable. I switched to the generated headers only.
5. Build error 2: `fatal error: scale_truck_control/xav2lrc.h: No such file`. The upstream libraries have no dependency on message generation, so parallel builds race. I now generate the messages first and then run `catkin_make -j3`.
6. First run: every node and the CRC died with exit code -11 (segfault). Several upstream non-void functions fall off the end without a return, for example `UDPsocket::recvInit/sendInit/recvData` and the `void*` thread functions. GCC 9 at -O2 turns this undefined behaviour into crashes. Building without optimisation, as a plain upstream `catkin_make` does, fixes it.
7. Harness fixes:
   - `params/truck_info` is never set in the repo, so every LRC/OpenCR would use index 0 and no gap control would run. I set it to 0/1/2 in my launch.
   - The FV feed-forward is the predecessor's `params/ref_vel`, which defaults to 0, so the followers would never move. I set it to the cruise speed.
   - The LRC's encoder-fault flag (alpha) latches forever. It also tripped when the encoder reported speed before the firmware was commanded, so the simulation now starts from rest.
   - In `setSPEED()` the locals `u`/`u_k` are read uninitialised on the `tar_vel <= 0` path (copied into `prev_u`/`prev_u_k`). On x86 this blew up the anti-windup term and saturated the LV at 2 m/s. The emulator zero-initialises them; this is the only change to the extracted firmware.
8. With the released code, the LV tracks perfectly but the followers settle at gap ≈ dref + 0.55 m. I traced this to `if(ZMQ_SOCKET_.zipcode_.compare(std::string("00000")))`, which is true for the followers (zipcodes 00001/00002). The FVs therefore run the "LV velocity" branch: below safety_dist 1.5 m, ResultVel_ converges to safety_vel 0.45 m/s. That value becomes the feed-forward of the firmware gap PD (Kp_dist = 1), so the gap settles at dref + (1.0 − 0.45). This matches the observed 1.15 m. I added a diagnostic variant (`/ws_fix` overlay, `patch_upstream.py --fix-zipcode`) that flips this one test.
9. Final run: three runs of about 62 s each, `--cpus=3`, 215 s wall. Host load average was 10 before and 26 after the run, from other jobs.

## Result

From `/data/ecervera/replication_scratch/hyeongyu-lee__scale_truck_control/final/demo.log`:

```
[demo] ===== variant upstream, scenario s2 (preceding-truck ref_vel=1.0) =====
[demo] LV velocity tracking RMS error (t=10..55 s): 0.000 m/s
[demo] gap tracking RMS error FV1 / FV2: 0.484 / 0.521 m (max |e| 0.612 / 0.937 m)
[demo] gap at t=50 s FV1 / FV2: 1.150 / 1.150 m (ref 0.60)
[demo] target-gap relay control center->LV->FV1->FV2 over ZMQ radio/dish: max |tar_dist_FV2 - dref| = 0.063 m
[demo] CRC predicted velocity reached LRCs over UDP multicast: max pred_vel FV1 = 1.357 m/s; encoder-fault flag alpha raised: True
[demo] mean lane-keeping steer angle (synthetic lanes centred / shifted +40px / -40px) LV/FV1/FV2: 0.04 / -7.60 / 10.07 deg
[demo] variant upstream scenario s2: FAIL
[demo] ===== variant fixed, scenario s2 =====
[sim] t= 20.0 vref=1.00 dref=1.20 | v LV/FV1/FV2 = 1.00/1.00/1.00 | gap FV1/FV2 = 1.200/1.198
[sim] t= 32.0 vref=1.00 dref=0.84 | v LV/FV1/FV2 = 1.00/1.03/1.04 | gap FV1/FV2 = 0.854/0.846
[sim] t= 48.0 vref=1.00 dref=0.60 | v LV/FV1/FV2 = 1.00/1.00/1.00 | gap FV1/FV2 = 0.600/0.600
[demo] gap tracking RMS error FV1 / FV2: 0.008 / 0.037 m (max |e| 0.024 / 0.211 m)
[demo] start (t<10 s incl. stack start-up): min gap -0.458 m | cruise window t=10..55 s: min gap 0.564 m, collision: False | final stop (LV target 0 at t=55 s): min gap -0.622 m, all trucks stopped: True
[demo] variant fixed scenario s2: PASS
[demo] ===== variant fixed, scenario s1 (preceding-truck ref_vel=0.6) =====
[demo] LV velocity tracking RMS error (t=10..55 s): 0.005 m/s
[demo] gap tracking RMS error FV1 / FV2: 0.400 / 0.414 m (max |e| 0.600 / 0.644 m)
[demo] gap at t=50 s FV1 / FV2: 1.800 / 1.837 m (ref 1.20)
[demo] RESULT_FIXED: PASS   (fixed variant, paper Scenario 2)
[demo] RESULT: FAIL   (repository code as released, paper Scenario 2)
```

Comparison with the paper:
- **Scenario 2 (Fig. 8):** the paper's gaps "stick well to the dynamic reference gap" (1.2 → 0.6 m at 1.0 m/s). With the fixed variant this reproduces: 0.600 m steady, 4 cm RMS error. The released code does not reproduce it (gaps stuck at 1.15 m).
- **Scenario 1 (Fig. 7):** the paper keeps a 1.2 m gap while the LV ramps 0.6 → 1.2 m/s. The code cannot do this, because the FV feed-forward is a static yaml parameter, not the predecessor's saturated reference v̄_{r,i−1} of the paper's equation (6). The gap ends at 1.8 m.
- **Gains differ from the paper:**

  | gain | code | paper |
  |---|---|---|
  | K_GP | 1.0 | 0.5 |
  | K_GD | 0.05 | 0.1 |
  | K_A | 0.01 | 0.0001 |
  | V_r max | 1.2 m/s | 1.4 m/s |

  K_P = 0.8, K_I = 2.0 and K_F = 1 match the paper.
- **Lane keeping:** on synthetic straight lanes, steer is ≈ 0° when centred. Lanes shifted ±40 px in the bird's-eye view give opposite-sign steering (−7.6° / +10.1°).

Output files: `platoon_<s>.csv` per run, synthetic camera PNGs and the LRC CSV logs are in `/data/ecervera/replication_scratch/hyeongyu-lee__scale_truck_control/final/{upstream,fixed}/`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hyeongyu-lee__scale_truck_control.git
cd hyeongyu-lee__scale_truck_control
docker build --progress=plain -t osrr/hyeongyu-lee__scale_truck_control:demo .
docker run --rm --cpus=3 --name osrr_cyclops -e ROS_DOMAIN_ID=271 \
    -v /tmp/cyclops_out:/tmp/cyclops_out osrr/hyeongyu-lee__scale_truck_control:demo
# subsets: -e RUNS="upstream:s2"  or  -e RUNS="fixed:s1 upstream:s1" ; ROS master port: -e ROS_PORT=11571 (default)
```

## Limitations / notes

- No real hardware or recorded data was used. The plant, lidar and camera are simulated (synthetic lane images, not the rosbags), so lane-keeping accuracy (Fig. 8(c) lateral errors) is not evaluated. Only the sign and plausibility of the steering output are checked.
- Start and stop are unsafe in the code as released. Each truck relays its own static `ref_vel` as the next truck's feed-forward, even when the LV is stopped. The followers therefore drive off before the LV moves and keep their feed-forward when the LV stops. In the simulation (fixed variant) this gives negative gaps (collisions) at start-up and at the final stop. The cruise window (t = 10..55 s) has no collision. The paper's scenarios show only cruising.
- In every run, the LRC alpha (encoder-fault) observer trips during the start transient and never recovers. From then on, the firmware uses the CRC's predicted velocity instead of the encoder. The LRC and CRC run in busy loops (one core each) and write a CSV line per iteration, about 30 MB per minute per truck.
- The Qt control GUI (`etc/Controller/Controller`) uses an outdated raw-UDP protocol. A small ZMQ RADIO control center stands in for it.
- The "fixed" variant is a one-line diagnostic patch applied in the image only (flip `zipcode_.compare`). The default `[demo] RESULT` refers to the code as released.
- Software substitutions: ROS Noetic/OpenCV 4.2 instead of Melodic/OpenCV 4.4, and CPU OpenCV instead of CUDA. The CPU (GPU-free) path is the only one built.
