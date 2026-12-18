// Reproduce the pinned official Livox driver's IMU transport semantics.
#include <gazebo/gazebo.hh>
#include <gazebo/sensors/ImuSensor.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <stdexcept>

namespace gazebo {
class Mid360ImuPlugin : public SensorPlugin {
 public:
  ~Mid360ImuPlugin() override { connection_.reset(); }
  void Load(sensors::SensorPtr parent, sdf::ElementPtr sdf) override {
    sensor_ = std::dynamic_pointer_cast<sensors::ImuSensor>(parent);
    if (!sensor_) throw std::runtime_error("MID360 IMU plugin requires an IMU sensor");
    node_ = gazebo_ros::Node::Get(sdf);
    frame_ = sdf->Get<std::string>("frame_name");
    si_frame_ = sdf->Get<std::string>("si_frame_name");
    raw_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(sdf->Get<std::string>("topic"), 10);
    si_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(sdf->Get<std::string>("si_topic"), 10);
    connection_ = sensor_->ConnectUpdated([this]() { Publish(); });
    sensor_->SetActive(true);
  }
 private:
  void Publish() {
    if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) return;
    const auto stamp = sensor_->LastUpdateTime();
    const auto gyro = sensor_->AngularVelocity();
    const auto acc = sensor_->LinearAcceleration();
    sensor_msgs::msg::Imu si;
    si.header.stamp = rclcpp::Time(stamp.sec*1000000000LL+stamp.nsec);
    si.header.frame_id = si_frame_;
    // Raw chip has no attitude solution; do not leak Gazebo ground truth.
    si.orientation_covariance[0] = -1;
    si.angular_velocity.x=gyro.X(); si.angular_velocity.y=gyro.Y(); si.angular_velocity.z=gyro.Z();
    si.linear_acceleration.x=acc.X(); si.linear_acceleration.y=acc.Y(); si.linear_acceleration.z=acc.Z();
    // Zero gyro/accel covariance means unknown, like the official driver.
    si_pub_->publish(si);
    auto raw = si;
    raw.header.frame_id = frame_;  // driver's label, despite physical chip offset
    raw.orientation_covariance[0] = 0;  // official message leaves all covariance arrays zero
    raw.linear_acceleration.x /= standard_gravity_;
    raw.linear_acceleration.y /= standard_gravity_;
    raw.linear_acceleration.z /= standard_gravity_;
    raw_pub_->publish(raw);
  }
  const double standard_gravity_=9.80665;
  sensors::ImuSensorPtr sensor_;
  gazebo_ros::Node::SharedPtr node_;
  event::ConnectionPtr connection_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr raw_pub_,si_pub_;
  std::string frame_,si_frame_;
};
GZ_REGISTER_SENSOR_PLUGIN(Mid360ImuPlugin)
}  // namespace gazebo
