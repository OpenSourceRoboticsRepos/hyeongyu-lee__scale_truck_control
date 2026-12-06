#!/bin/bash
# Extract the OpenCR firmware's ROS callback + velocity/gap controller
# (LrcCallback .. setSPEED) from an Arduino sketch, verbatim, so it can be
# compiled into a host-side emulator.  Only change: the locals u/u_k are
# zero-initialised (setSPEED copies them into prev_u/prev_u_k even on the
# tar_vel <= 0 path where they are never assigned -> undefined behaviour that
# blows up the anti-windup term on x86).  Usage: extract_firmware.sh X.ino out.h
awk '/^void LrcCallback/{p=1} p{print} p&&/^float setSPEED/{s=1} s&&/^}/{exit}' "$1" \
  | sed -e 's/^  float u, u_k;/  float u = 0, u_k = 0;  \/\/ (replication) zero-init: read uninitialised when tar_vel <= 0/' \
        -e 's/^  float u_dist, u_dist_k;/  float u_dist = 0, u_dist_k = 0;/' > "$2"
grep -q "float u = 0, u_k = 0" "$2" || { echo "zero-init patch failed for $1"; exit 1; }
grep -q "throttle_.writeMicroseconds" "$2" || { echo "extraction failed for $1"; exit 1; }
echo "[firmware] $1 -> $2 ($(wc -l < "$2") lines)"
