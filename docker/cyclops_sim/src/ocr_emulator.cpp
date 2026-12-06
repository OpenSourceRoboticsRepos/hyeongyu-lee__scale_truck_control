// OpenCR 1.0 emulator: runs the truck's real firmware controller code
// (LrcCallback + setSPEED, extracted verbatim from etc/OpenCR/<T>/<T>.ino at
// build time) on the host.  Timer2 (CheckEN, 100 ms) -> setSPEED(tar_vel,
// cur_vel); the encoder velocity comes from the world simulator (/sim/vel)
// and the PWM written to the "throttle servo" is published on /sim/pwm.
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <sensor_msgs/Imu.h>
#include <cmath>
#include <scale_truck_control/lrc2ocr.h>
#include <scale_truck_control/ocr2lrc.h>

#define ZERO_PWM (1500)
#define WHEEL_DIM (0.085)  // m, as in the sketch
struct ServoStub { float us = ZERO_PWM; void writeMicroseconds(float v) { us = v; } };
static ServoStub throttle_;
int Index_ = 0;
bool Alpha_ = false;
float tx_throttle_ = 0, tx_steer_ = 0, tx_dist_ = 0, tx_tdist_ = 0, pred_vel_ = 0;

#include FW_HEADER   // verbatim firmware: LrcCallback(), gains, pub_msg_, setSPEED()

static float enc_vel_ = 0;
void velCb(const std_msgs::Float32 &m) { enc_vel_ = m.data < 0 ? 0 : m.data; }

int main(int argc, char **argv) {
  ros::init(argc, argv, "ocr_emulator");
  ros::NodeHandle nh;
  ros::Subscriber s1 = nh.subscribe("/lrc2ocr_msg", 1, &LrcCallback);
  ros::Subscriber s2 = nh.subscribe("sim/vel", 1, &velCb);
  ros::Publisher p1 = nh.advertise<scale_truck_control::ocr2lrc>("/ocr2lrc_msg", 1);
  ros::Publisher p2 = nh.advertise<std_msgs::Float32>("sim/pwm", 1);
  ros::Time last_cycle = ros::Time::now();
  ros::Rate r(1000.0 / 33.0);  // loop(): publish ocr2lrc every ANGLE_TIME (33 ms)
  while (ros::ok()) {
    ros::spinOnce();
    if ((ros::Time::now() - last_cycle).toSec() >= 0.1) {  // Timer2: CYCLE_TIME 100 ms
      last_cycle = ros::Time::now();
      setSPEED(tx_throttle_, enc_vel_);
      std_msgs::Float32 pwm; pwm.data = throttle_.us; p2.publish(pwm);
    }
    p1.publish(pub_msg_);
    r.sleep();
  }
  return 0;
}
