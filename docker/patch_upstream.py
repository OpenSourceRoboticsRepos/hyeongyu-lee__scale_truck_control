#!/usr/bin/env python3
"""Image-only patches applied to the COPY of scale_truck_control inside the
Docker workspace (tracked upstream files in the repository are never touched).

1. CMakeLists.txt: OpenCV 4.4.0 hard-coded at /usr/local (Jetson build) ->
   any system OpenCV 4 (Ubuntu 20.04 ships 4.2); drop the bogus Boost 'python'
   component (only boost::thread is used).
2. lane_detect: the Jetson CUDA pipeline (cv::cuda::remap / warpPerspective /
   GaussianFilter / cvtColor / threshold) is replaced by the identical CPU
   OpenCV calls, so lane detection runs on x86 without a GPU.
"""
import re, sys, pathlib
ws = pathlib.Path(sys.argv[1])
fix_zipcode = "--fix-zipcode" in sys.argv

cm = ws / "CMakeLists.txt"
t = cm.read_text()
t = t.replace("set(OpenCV_DIR /usr/local/lib/cmake/opencv4/)", "# (replication) system OpenCV 4")
t = t.replace("find_package(OpenCV 4.4.0 REQUIRED)", "find_package(OpenCV 4 REQUIRED)")
t = t.replace("find_package(Boost REQUIRED python\n  COMPONENTS\n    thread\n)",
              "find_package(Boost REQUIRED COMPONENTS thread)")
assert "OpenCV 4 REQUIRED" in t and "COMPONENTS thread)" in t, "CMake patch failed"
cm.write_text(t)

hpp = ws / "include/lane_detect/lane_detect.hpp"
h = hpp.read_text()
h = re.sub(r"#include <opencv2/(cuda\w*|core/cuda)\.hpp>\n", "", h)
hpp.write_text(h)

cpp = ws / "src/lane_detect.cpp"
c = cpp.read_text()
CPU = """\t/* (replication) CPU version of the Jetson CUDA pipeline */
\tMat remap_frame, warped_frame, blur_frame, gray1_frame;
\tremap(new_frame, remap_frame, map1_, map2_, INTER_LINEAR);
\tnew_frame = remap_frame;
\twarpPerspective(remap_frame, warped_frame, trans, Size(width_, height_));
\tGaussianBlur(warped_frame, blur_frame, Size(5,5), 0, 0, BORDER_DEFAULT);
\tcvtColor(blur_frame, gray1_frame, COLOR_BGR2GRAY);
\tthreshold(gray1_frame, gray_frame, threshold_, 255, THRESH_BINARY);"""
if "cuda::GpuMat" in c:  # (idempotent)
  start = c.index("\tcuda::GpuMat gpu_map1, gpu_map2;")
  end = c.index("\tgpu_binary_frame.download(gray_frame);") + len("\tgpu_binary_frame.download(gray_frame);")
  c = c[:start] + CPU + c[end:]
assert "cuda::" not in c
cpp.write_text(c)
if fix_zipcode:
    # Optional diagnostic variant (NOT used by default): objectdetectInThread()
    # selects the "LV velocity" branch with zipcode_.compare("00000"), which is
    # non-zero (true) for the FOLLOWERS, so FVs run the LV safety-slowdown law
    # (feed-forward -> safety_vel 0.45 m/s whenever gap < safety_dist) and the
    # LV the FV law.  This flips the test so each truck runs its labelled branch.
    s = ws / "src/ScaleTruckController.cpp"
    c = s.read_text()
    old = 'if(ZMQ_SOCKET_.zipcode_.compare(std::string("00000"))){'
    assert c.count(old) == 1
    s.write_text(c.replace(old, 'if(!ZMQ_SOCKET_.zipcode_.compare(std::string("00000"))){ /* (replication variant) */'))
    print("[patch] zipcode branch flipped (fixed variant)")
print("[patch] CMakeLists.txt + lane_detect CPU patches applied")
