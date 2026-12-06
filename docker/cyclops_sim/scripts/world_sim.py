#!/usr/bin/env python3
"""3-truck longitudinal world simulator replacing the hardware of Cyclops.

Closes the loop around the unmodified ROS nodes (scale_truck_control + LRC per
truck) and the emulated OpenCR firmware:
  * plant: PWM written by each truck's firmware -> velocity via the paper's
    quadratic motor map (Table II, same coefficients as the sketches) times a
    model-mismatch gain, first-order lag tau;
  * lidar: obstacle_detector/Obstacles with one circle at the true gap to the
    preceding truck (FVs only; scale_truck_control uses -x - true_radius);
  * camera: synthetic 640x480 lane image per truck, rendered through the inverse
    of the truck's own ROI warp and lens distortion (from its config yaml);
  * control center target (vel, gap) for the scenario -> /cc/target.
At the end, prints metrics and `[demo] RESULT: PASS|FAIL`.
"""
import math, os, sys, csv
import numpy as np, cv2, rospy
from std_msgs.msg import Float32, Float32MultiArray
from sensor_msgs.msg import Image
from obstacle_detector.msg import Obstacles, CircleObstacle
from scale_truck_control.msg import xav2lrc, lrc2ocr, lane_coef

NS = ["lv", "fv1", "fv2"]
MAP = {"lv": (-1.1446e-05, 4.8278e-02, -47.94),   # Table II, i = 0
       "fv1": (-2.0975e-05, 8.152e-02, -76.87),   # i = 1
       "fv2": (-1.0444e-05, 4.3253e-02, -42.3682)}  # i = 2
GAIN = {"lv": 0.92, "fv1": 1.06, "fv2": 0.95}  # plant/model mismatch
TAU = 0.3
LANE_SHIFT = {"lv": 0, "fv1": 40, "fv2": -40}  # px in bird's-eye view


def scenario(name, t):
    """(LV target velocity [m/s], target gap [m]) like the paper's Fig. 7/8."""
    if t >= 55.0:
        return 0.0, (1.2 if name == "s1" else 0.6)        # final stop
    if name == "s1":   # Scenario 1: LV 0.6 -> 1.2 m/s, gap 1.2 m
        v = min(0.6, 0.12 * t) if t < 20 else (0.6 + 0.6 * min(1.0, (t - 20) / 20.0))
        return v, 1.2
    v = min(1.0, 0.2 * t)  # Scenario 2: 1.0 m/s, gap 1.2 -> 0.6 m (start ramp 0.2 m/s^2)
    d = 1.2 if t < 20 else max(0.6, 1.2 - 0.6 * (t - 20) / 20.0)
    return v, d


def lane_image(ns):
    p = rospy.get_param("/%s/scale_truck_control" % ns)
    W, H = int(p["ROI"]["width"]), int(p["ROI"]["height"])
    m, dc = p["Calibration"]["matrix"], p["Calibration"]["dist_coef"]
    K = np.array([[m["a"], m["b"], m["c"]], [m["d"], m["e"], m["f"]], [m["g"], m["h"], m["i"]]], float)
    D = np.array([dc["a"], dc["b"], dc["c"], dc["d"], dc["e"]], float)
    r = p["ROI"]
    tg, bg = int(W * r["top_gap"]), int(W * r["bot_gap"])
    th, bh = int(H * r["top_height"]), int(H * r["bot_height"])
    fe, be, up, dn = r["extra_f"], r["extra_b"], r["extra_up"], r["extra_down"]
    corners = np.float32([[tg + fe, bh], [W - tg + fe, bh], [bg + be, th], [W - bg + be, th]])
    warp = np.float32([[up, 0], [W - up, 0], [dn, H], [W - dn, H]])
    bird = np.full((H, W, 3), 50, np.uint8)
    s = LANE_SHIFT[ns]
    for x in (200 + s, 440 + s):
        cv2.line(bird, (x, 0), (x, H), (255, 255, 255), 14)
    und = cv2.warpPerspective(bird, cv2.getPerspectiveTransform(warp, corners), (W, H))
    ys, xs = np.mgrid[0:H, 0:W].astype(np.float32)
    pts = np.stack([xs.ravel(), ys.ravel()], 1).reshape(-1, 1, 2)
    upts = cv2.undistortPoints(pts, K, D, P=K).reshape(H, W, 2)
    dist = cv2.remap(und, upts[..., 0].astype(np.float32), upts[..., 1].astype(np.float32), cv2.INTER_LINEAR)
    msg = Image(height=H, width=W, encoding="bgr8", is_bigendian=0, step=W * 3, data=dist.tobytes())
    return msg, dist


class Sim:
    def __init__(self):
        self.name = rospy.get_param("~scenario", "s2")
        self.T = rospy.get_param("~duration", 62.0)
        self.out = rospy.get_param("~out_dir", "/tmp/cyclops_out")
        os.makedirs(self.out, exist_ok=True)
        self.v = {n: 0.0 for n in NS}
        self.min_gap_start = 9.9
        self.pwm = {n: 1500.0 for n in NS}
        init_gap = 1.2
        self.gap = {"fv1": init_gap, "fv2": init_gap}
        self.xav = {n: None for n in NS}
        self.ocr = {n: None for n in NS}
        self.lane = {n: None for n in NS}
        self.pub_vel = {n: rospy.Publisher("/%s/sim/vel" % n, Float32, queue_size=1) for n in NS}
        self.pub_img = {n: rospy.Publisher("/%s/usb_cam/image_raw" % n, Image, queue_size=1) for n in NS}
        self.pub_obs = {n: rospy.Publisher("/%s/tracked_obstacles" % n, Obstacles, queue_size=1) for n in NS}
        self.pub_cc = rospy.Publisher("/cc/target", Float32MultiArray, queue_size=1)
        for n in NS:
            rospy.Subscriber("/%s/sim/pwm" % n, Float32, self.cb_pwm, n)
            rospy.Subscriber("/%s/xav2lrc_msg" % n, xav2lrc, self.cb_set, (self.xav, n))
            rospy.Subscriber("/%s/lrc2ocr_msg" % n, lrc2ocr, self.cb_set, (self.ocr, n))
            rospy.Subscriber("/%s/lane_msg" % n, lane_coef, self.cb_set, (self.lane, n))
        self.img = {}
        for n in NS:
            self.img[n], arr = lane_image(n)
            cv2.imwrite(os.path.join(self.out, "synthetic_camera_%s.png" % n), arr)

    def cb_pwm(self, m, n): self.pwm[n] = m.data
    def cb_set(self, m, a): a[0][a[1]] = m

    def plant_target(self, n):
        a, b, c = MAP[n]
        p = self.pwm[n]
        if p <= 1500.0:
            return 0.0
        return max(0.0, GAIN[n] * (a * p * p + b * p + c))

    def obstacles(self, n):
        o = Obstacles()
        o.header.stamp = rospy.Time.now(); o.header.frame_id = "laser"
        if n != "lv":
            c = CircleObstacle()
            c.true_radius = 0.10; c.radius = 0.40
            c.center.x = -(max(self.gap[n], 0.0) + c.true_radius); c.center.y = 0.0
            o.circles.append(c)
        return o

    def run(self):
        rate = rospy.Rate(100.0)
        # The plant runs (from rest) from the very first moment, also while the
        # stacks come up, so firmware commands always act on a moving model.
        # The scenario clock starts once every truck's stack is alive
        # (xav2lrc and lrc2ocr flowing) plus 2 s.
        t0 = rospy.Time.now(); start = None; ready_at = None; k = 0; rows = []
        collision = False; min_gap = 9.9; t_prev = 0.0; next_log = 0.0; next_print = 0.0; w_prev = 0.0
        while not rospy.is_shutdown():
            w = (rospy.Time.now() - t0).to_sec()
            dt = min(0.05, max(1e-4, w - w_prev)); w_prev = w   # real elapsed time
            if start is None:
                if ready_at is None and all(self.xav[n] is not None and self.ocr[n] is not None for n in NS):
                    ready_at = w
                    print("[demo] all 3 truck stacks up after %.1f s; scenario %s starts in 2 s" % (w, self.name), flush=True)
                if ready_at is not None and w - ready_at >= 2.0:
                    start = w
                if w > 60 and ready_at is None:
                    print("[demo] stacks did not come up: xav=%s ocr=%s" % (
                        {n: self.xav[n] is not None for n in NS}, {n: self.ocr[n] is not None for n in NS}), flush=True)
                    return False
            t = -1.0 if start is None else w - start
            if t > self.T: break
            vref, dref = scenario(self.name, max(t, 0.0))
            if k % 5 == 0: self.pub_cc.publish(Float32MultiArray(data=[vref, dref]))
            for n in NS:
                self.v[n] += dt / TAU * (self.plant_target(n) - self.v[n])
            self.gap["fv1"] += dt * (self.v["lv"] - self.v["fv1"])
            self.gap["fv2"] += dt * (self.v["fv1"] - self.v["fv2"])
            for g in self.gap.values():
                min_gap = min(min_gap, g); collision |= g <= 0.0
                if t < 0: self.min_gap_start = min(self.min_gap_start, g)
            if k % 2 == 0:
                for n in NS: self.pub_vel[n].publish(Float32(self.v[n]))
            if k % 3 == 0:
                for n in NS: self.pub_obs[n].publish(self.obstacles(n))
            if k % 7 == 0:
                for n in NS:
                    self.img[n].header.stamp = rospy.Time.now(); self.pub_img[n].publish(self.img[n])
            if t >= 0 and t >= next_log:
                next_log += 0.1
                x = self.xav; o = self.ocr
                rows.append([round(t, 2), vref, dref] + [self.v[n] for n in NS] + [self.gap["fv1"], self.gap["fv2"]]
                            + [x[n].tar_vel for n in NS] + [x["fv1"].tar_dist, x["fv2"].tar_dist]
                            + [x[n].steer_angle for n in NS] + [o[n].index for n in NS]
                            + [o[n].pred_vel for n in NS] + [int(o[n].alpha) for n in NS] + [self.pwm[n] for n in NS])
            if t >= 0 and t >= next_print:
                next_print += 4.0
                print("[sim] t=%5.1f vref=%.2f dref=%.2f | v LV/FV1/FV2 = %.2f/%.2f/%.2f | gap FV1/FV2 = %.3f/%.3f | steer = %.1f/%.1f/%.1f deg"
                      % (t, vref, dref, self.v["lv"], self.v["fv1"], self.v["fv2"], self.gap["fv1"], self.gap["fv2"],
                         self.xav["lv"].steer_angle, self.xav["fv1"].steer_angle, self.xav["fv2"].steer_angle), flush=True)
            k += 1
            rate.sleep()
        hdr = ("t,vref,dref,v_lv,v_fv1,v_fv2,gap_fv1,gap_fv2,xav_tarvel_lv,xav_tarvel_fv1,xav_tarvel_fv2,"
               "xav_tardist_fv1,xav_tardist_fv2,steer_lv,steer_fv1,steer_fv2,idx_lv,idx_fv1,idx_fv2,"
               "predvel_lv,predvel_fv1,predvel_fv2,alpha_lv,alpha_fv1,alpha_fv2,pwm_lv,pwm_fv1,pwm_fv2").split(",")
        path = os.path.join(self.out, "platoon_%s.csv" % self.name)
        with open(path, "w") as f:
            w = csv.writer(f); w.writerow(hdr); w.writerows(rows)
        return self.evaluate(np.array(rows, float), hdr, collision, min_gap, path)

    def evaluate(self, A, hdr, collision, min_gap, path):
        c = {h: A[:, i] for i, h in enumerate(hdr)}
        t = c["t"]; win = (t >= 10) & (t < 55)
        rms = lambda e: float(np.sqrt(np.mean(e[win] ** 2)))
        e1 = c["gap_fv1"] - c["dref"]; e2 = c["gap_fv2"] - c["dref"]
        ev = c["v_lv"] - c["vref"]
        relay = float(np.max(np.abs(c["xav_tardist_fv2"][win] - c["dref"][win])))
        st = {n: float(np.mean(c["steer_" + n][win])) for n in NS}
        crc = float(np.max(c["predvel_fv1"]))
        alpha = int(np.max(c["alpha_lv"] + c["alpha_fv1"] + c["alpha_fv2"]))
        stopped = bool(np.all(A[-1, 3:6] < 0.05))
        g = np.minimum(c["gap_fv1"], c["gap_fv2"])
        coll_cruise = bool(np.any(g[win] <= 0)); min_stop = float(np.min(g[t >= 55])) if np.any(t >= 55) else float("nan")
        print("[demo] scenario %s, %d samples (10 Hz) -> %s" % (self.name, len(t), path))
        print("[demo] LV velocity tracking RMS error (t=10..55 s): %.3f m/s" % rms(ev))
        print("[demo] gap tracking RMS error FV1 / FV2: %.3f / %.3f m (max |e| %.3f / %.3f m)"
              % (rms(e1), rms(e2), np.max(np.abs(e1[win])), np.max(np.abs(e2[win]))))
        print("[demo] gap at t=50 s FV1 / FV2: %.3f / %.3f m (ref %.2f)" % (
            np.interp(50, t, c["gap_fv1"]), np.interp(50, t, c["gap_fv2"]), np.interp(50, t, c["dref"])))
        print("[demo] start (t<10 s incl. stack start-up): min gap %.3f m | cruise window t=10..55 s: min gap %.3f m, collision: %s | final stop (LV target 0 at t=55 s): min gap %.3f m, all trucks stopped: %s"
              % (min(self.min_gap_start, float(np.min(g[t < 10]))), float(np.min(g[win])), coll_cruise, min_stop, stopped))
        print("[demo] target-gap relay control center->LV->FV1->FV2 over ZMQ radio/dish: max |tar_dist_FV2 - dref| = %.3f m" % relay)
        print("[demo] firmware truck index seen by OpenCR LV/FV1/FV2: %s" % [int(c["idx_" + n][-1]) for n in NS])
        print("[demo] CRC predicted velocity reached LRCs over UDP multicast: max pred_vel FV1 = %.3f m/s; encoder-fault flag alpha raised: %s" % (crc, bool(alpha)))
        print("[demo] mean lane-keeping steer angle (synthetic lanes centred / shifted +40px / -40px) LV/FV1/FV2: %.2f / %.2f / %.2f deg"
              % (st["lv"], st["fv1"], st["fv2"]))
        lane_ok = abs(st["lv"]) < 2.0 and st["fv1"] * st["fv2"] < 0 and abs(st["fv1"]) > 1.0
        ok = (not coll_cruise) and relay < 0.06 and crc > 0.1 and lane_ok
        if self.name == "s2":
            ok = ok and rms(e1) < 0.10 and rms(e2) < 0.10 and rms(ev) < 0.10
        print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"), flush=True)
        return ok


if __name__ == "__main__":
    rospy.init_node("world_sim")
    ok = Sim().run()
    open(os.path.join(rospy.get_param("~out_dir", "/tmp/cyclops_out"), "result_%s.txt" % rospy.get_param("~scenario", "s2")), "w").write("PASS\n" if ok else "FAIL\n")
    rospy.signal_shutdown("done")
