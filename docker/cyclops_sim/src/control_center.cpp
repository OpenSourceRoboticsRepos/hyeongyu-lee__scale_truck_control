// Stand-in for the platoon control center: ZMQ RADIO (draft API) to group
// "LV" on the same udp multicast endpoint the trucks' DISH sockets bind
// (udp://239.255.255.250:8080), payload "<zipcode> <target_vel> <target_dist>"
// exactly as parsed by ScaleTruckController::spin().  Targets come from the
// scenario in world_sim.py via /cc/target [vel, dist].
#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <zmq.hpp>
#include <cstdio>
static float vel_ = 0, dist_ = 0.8;
void cb(const std_msgs::Float32MultiArray &m) { if (m.data.size() >= 2) { vel_ = m.data[0]; dist_ = m.data[1]; } }
int main(int argc, char **argv) {
  ros::init(argc, argv, "control_center");
  ros::NodeHandle nh("~");
  std::string url, group;
  nh.param("udp_url", url, std::string("udp://239.255.255.250:8080"));
  nh.param("group", group, std::string("LV"));
  ros::Subscriber s = nh.subscribe("/cc/target", 1, cb);
  zmq::context_t ctx(1);
  zmq::socket_t rad(ctx, ZMQ_RADIO);
  rad.connect(url);
  ros::Rate r(100);
  while (ros::ok()) {
    ros::spinOnce();
    zmq::message_t msg(20);
    msg.set_group(group.c_str());
    snprintf((char *)msg.data(), 20, "%s %.3f %.3f", "00000", vel_, dist_);
    rad.send(msg, zmq::send_flags::none);
    r.sleep();
  }
  return 0;
}
