// Read-only ROS 2 Jazzy TF receiver; DDS writer GID from rclcpp MessageInfo.
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
using namespace std::chrono_literals;
using TF = tf2_msgs::msg::TFMessage;
using Key = std::tuple<std::string, std::string, std::string, std::string>;
class Audit : public rclcpp::Node {
 public:
  explicit Audit(const std::string & path) : Node("v0603cr3_tf_gid_audit"), path_(path) {
    dynamic_ = create_subscription<TF>("/tf", rclcpp::QoS(200).best_effort(),
      [this](TF::ConstSharedPtr msg, const rclcpp::MessageInfo & info) { observe("/tf", *msg, info); });
    static_ = create_subscription<TF>("/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](TF::ConstSharedPtr msg, const rclcpp::MessageInfo & info) { observe("/tf_static", *msg, info); });
    timer_ = create_wall_timer(200ms, [this] { save(); });
  }
 private:
  void observe(const std::string & topic, const TF & msg, const rclcpp::MessageInfo & info) {
    const auto & gid = info.get_rmw_message_info().publisher_gid;
    std::ostringstream id;
    bool nonzero = false;
    for (auto b : gid.data) { nonzero |= b != 0; id << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned>(b); }
    const auto key = nonzero ? id.str() : "unavailable";
    for (const auto & tr : msg.transforms) {
      ++counts_[{topic, tr.header.frame_id, tr.child_frame_id, key}];
    }
  }
  void save() {
    const auto temp = path_ + ".tmp";
    std::ofstream out(temp, std::ios::trunc);
    out << "topic\tparent\tchild\tgid\tcount\n";
    for (const auto & item : counts_) {
      const auto & [topic, parent, child, gid] = item.first;
      out << topic << '\t' << parent << '\t' << child << '\t' << gid << '\t' << item.second << '\n';
    }
    out.close();
    if (!out || std::rename(temp.c_str(), path_.c_str()) != 0) {
      throw std::runtime_error("TF audit snapshot write failed");
    }
  }
  std::string path_;
  std::map<Key, unsigned long long> counts_;
  rclcpp::Subscription<TF>::SharedPtr dynamic_, static_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char ** argv) {
  if (argc != 2) { std::cerr << "usage: tf_gid_audit OUTPUT.tsv\n"; return 2; }
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<Audit>(argv[1])); }
  catch (const std::exception & e) { std::cerr << e.what() << '\n'; rclcpp::shutdown(); return 1; }
  rclcpp::shutdown(); return 0;
}
