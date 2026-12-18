#pragma once
// Small rclcpp-backed transport adapter for the upstream procedural algorithms.
// No ROS1 runtime or bridge is used.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <better_fastlio2/msg/pose6_d.hpp>
#include <better_fastlio2/srv/save_map.hpp>
#include <better_fastlio2/srv/save_pose.hpp>
#include <algorithm>
#include <cassert>
#include <functional>
#include <typeindex>
namespace humble {
inline rclcpp::Node::SharedPtr& node() { static rclcpp::Node::SharedPtr n; return n; }
inline void init(int argc, char** argv, std::string name) {
  rclcpp::init(argc, argv); std::replace(name.begin(), name.end(), '-', '_');
  node() = std::make_shared<rclcpp::Node>(name);
  node()->declare_parameter<bool>("common.reliable_lidar_qos", false);
}
inline bool ok() { return rclcpp::ok(); }
inline void shutdown() { rclcpp::shutdown(); }
// spin_some is intentionally owned by the main thread only.
inline void spinOnce() { rclcpp::spin_some(node()); }
inline void spin() { rclcpp::spin(node()); }
using Rate = rclcpp::WallRate;
struct Time {
  rclcpp::Time value{0,0,RCL_ROS_TIME};
  Time() = default;
  Time(const builtin_interfaces::msg::Time& t): value(t) {}
  Time& fromSec(double t) { value=rclcpp::Time(static_cast<int64_t>(t*1e9),RCL_ROS_TIME); return *this; }
  Time& fromNSec(uint64_t t) { value=rclcpp::Time(static_cast<int64_t>(t),RCL_ROS_TIME); return *this; }
  double toSec() const { return value.seconds(); }
  static Time now() { Time t; t.value=node()->now(); return t; }
  operator builtin_interfaces::msg::Time() const { return value; }
};
class Publisher {
  rclcpp::PublisherBase::SharedPtr pub_;
public:
  Publisher() = default;
  template<class T> explicit Publisher(std::shared_ptr<rclcpp::Publisher<T>> p):pub_(p) {}
  template<class T> void publish(const T& msg) const {
    auto p=std::dynamic_pointer_cast<rclcpp::Publisher<T>>(pub_);
    if (!p) throw std::runtime_error("Publisher type mismatch");
    p->publish(msg);
  }
  template<class T> void publish(const std::shared_ptr<T>& msg) const { publish(*msg); }
  size_t getNumSubscribers() const { return pub_ ? pub_->get_subscription_count() : 0; }
};
using Subscriber = rclcpp::SubscriptionBase::SharedPtr;
using ServiceServer = rclcpp::ServiceBase::SharedPtr;
struct NodeHandle {
  template<class T> void param(std::string key, T& out, const T& fallback) {
    std::replace(key.begin(),key.end(),'/','.');
    if constexpr(std::is_same_v<T,float>) out=static_cast<float>(node()->declare_parameter<double>(key,fallback));
    else out=node()->declare_parameter<T>(key,fallback);
  }
  template<class T> Publisher advertise(const std::string& topic, double depth) {
    return Publisher(node()->create_publisher<T>(topic,rclcpp::QoS(std::min<size_t>(static_cast<size_t>(depth),10))));
  }
  template<class T, class F> Subscriber subscribe(const std::string& topic, size_t, F cb) {
    auto qos = rclcpp::QoS(rclcpp::SensorDataQoS()).keep_last(200);
    if constexpr (std::is_same_v<T, sensor_msgs::msg::PointCloud2>) {
      if (node()->get_parameter("common.reliable_lidar_qos").as_bool()) qos.reliable();
    }
    return node()->create_subscription<T>(topic,qos,cb);
  }
  template<class T> Subscriber subscribe(const std::string& topic,size_t depth,void(*cb)(const std::shared_ptr<const T>&)) {
    return subscribe<T,decltype(cb)>(topic,depth,cb);
  }
  template<class T,class C> Subscriber subscribe(const std::string& topic,size_t depth,void(C::*cb)(const std::shared_ptr<const T>&),C* obj) {
    return subscribe<T>(topic,depth,[obj,cb](std::shared_ptr<const T> msg){(obj->*cb)(msg);});
  }
  template<class S, class F> ServiceServer advertiseService(const std::string& name,F cb) {
    return node()->create_service<S>(name,[cb](const std::shared_ptr<typename S::Request> req,std::shared_ptr<typename S::Response> res){
      try { cb(*req,*res); }
      catch (const std::exception& error) {
        RCLCPP_ERROR(node()->get_logger(),"Service failed: %s",error.what());
        res->success=false;
      }
    });
  }
};
}
#define ROS_INFO(...) RCLCPP_INFO(rclcpp::get_logger("better_fastlio2"),__VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(rclcpp::get_logger("better_fastlio2"),__VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("better_fastlio2"),__VA_ARGS__)
#define ROS_DEBUG(...) RCLCPP_DEBUG(rclcpp::get_logger("better_fastlio2"),__VA_ARGS__)
#define ROS_INFO_STREAM(x) RCLCPP_INFO_STREAM(rclcpp::get_logger("better_fastlio2"),x)
#define ROS_ASSERT(x) assert(x)
