// Gazebo Classic MID-360 approximation. Interface reference: Livox driver 2
// 21445540f0d100dc86a7e6df312dd70bbdb4afdf, src/lddc.cpp.
#include "mid360_model.hpp"
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>

namespace gazebo {
class Mid360Plugin : public ModelPlugin {
 public:
  ~Mid360Plugin() override { connection_.reset(); }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node_ = gazebo_ros::Node::Get(sdf);
    link_ = model->GetLink(sdf->Get<std::string>("link_name"));
    world_ = model->GetWorld();
    if (!link_ || world_->Physics()->GetType() != "ode") {
      gzerr << "MID360 requires the optical link and ODE physics\n";
      return;
    }
    std::ifstream file(sdf->Get<std::string>("pattern_file"));
    std::string line;
    std::getline(file, line);
    while (std::getline(file, line)) {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream row(line);
      double index, azimuth, zenith;
      if (!(row >> index >> azimuth >> zenith) || !std::isfinite(index) ||
          !std::isfinite(azimuth) || !std::isfinite(zenith)) continue;
      pattern_.push_back({azimuth * M_PI / 180.0, (90.0 - zenith) * M_PI / 180.0});
    }
    if (pattern_.empty()) { gzerr << "MID360: empty or missing scan table\n"; return; }
    min_ = sdf->Get<double>("min_range");
    max_ = sdf->Get<double>("max_range");
    rate_ = sdf->Get<double>("point_rate");
    frame_rate_ = sdf->Get<double>("frame_rate");
    range_noise_ = sdf->Get<double>("range_noise_stddev");
    angular_noise_ = sdf->Get<double>("angular_noise_stddev_deg") * M_PI / 180.0;
    reflectivity_ = sdf->Get<double>("default_reflectivity");
    format_ = sdf->Get<int>("xfer_format");
    for (double value : {min_, max_, rate_, frame_rate_, range_noise_, angular_noise_, reflectivity_}) {
      if (!std::isfinite(value)) throw std::runtime_error("MID360: nonfinite parameter");
    }
    if (min_ < 0 || max_ <= min_ || rate_ <= 0 || frame_rate_ <= 0 ||
        range_noise_ < 0 || angular_noise_ < 0 || reflectivity_ < 0 || reflectivity_ > 1 ||
        (format_ != 0 && format_ != 1) || 1e9 / frame_rate_ > UINT32_MAX) {
      throw std::runtime_error("MID360: invalid range/rate/noise/format configuration");
    }
    rays_per_frame_ = static_cast<uint64_t>(std::llround(rate_ / frame_rate_));
    if (!rays_per_frame_ || std::abs(rate_ / frame_rate_ - rays_per_frame_) > 1e-6)
      throw std::runtime_error("MID360: point_rate/frame_rate must be an integer");
    frame_ = sdf->Get<std::string>("frame_name");
    legacy_frame_ = sdf->Get<std::string>("legacy_frame_name");
    // These frames must be coincident; URDF supplies an identity fixed joint.
    const auto topic = sdf->Get<std::string>("topic");
    // Match the official ROS2 driver's reliable publisher, not sensor best effort.
    if (format_ == 1)
      custom_pub_ = node_->create_publisher<livox_ros_driver2::msg::CustomMsg>(topic, 10);
    else
      cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(topic, 10);
    legacy_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      sdf->Get<std::string>("legacy_topic"), rclcpp::SensorDataQoS());
    ray_ = boost::dynamic_pointer_cast<physics::RayShape>(
      world_->Physics()->CreateShape("ray", physics::CollisionPtr()));
    if (!ray_) throw std::runtime_error("MID360: cannot create collision ray");
    epoch_ns_ = world_->SimTime().sec * 1000000000LL + world_->SimTime().nsec;
    last_ns_ = epoch_ns_;
    connection_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo &) { Update(); });
    RCLCPP_INFO(node_->get_logger(), "MID360: %zu directions, %.0f firings/s, %.0f Hz, xfer_format=%d",
      pattern_.size(), rate_, frame_rate_, format_);
  }

 private:
  struct Direction { double azimuth, elevation; };
  struct Point {
    float x, y, z;
    uint8_t reflectivity, line;
    uint16_t ring;
    uint32_t offset_ns;
  };
  static ignition::math::Vector3d Axis(double azimuth, double elevation) {
    return {std::cos(elevation)*std::cos(azimuth),
            std::cos(elevation)*std::sin(azimuth), std::sin(elevation)};
  }
  void Publish(int64_t start_ns) {
    // Native headers/timebase represent the first retained point. Legacy
    // headers retain fixed frame-start semantics for existing consumers.
    if (!points_.empty()) {
      const uint32_t first_offset = points_.front().offset_ns;
      const uint64_t base = start_ns + first_offset;
      if (custom_pub_) {
        livox_ros_driver2::msg::CustomMsg msg;
        msg.header.stamp = rclcpp::Time(base);
        msg.header.frame_id = frame_;
        msg.timebase = base;
        msg.point_num = points_.size();
        msg.lidar_id = 0;  // simulated single device handle
        msg.points.reserve(points_.size());
        for (const auto &p : points_) {
          livox_ros_driver2::msg::CustomPoint point;
          point.x = p.x; point.y = p.y; point.z = p.z;
          point.reflectivity = p.reflectivity;
          point.tag = 0;  // first return, normal confidence; no packet noise model
          point.line = p.line;
          point.offset_time = p.offset_ns - first_offset;
          msg.points.push_back(point);
        }
        custom_pub_->publish(msg);
      } else {
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = rclcpp::Time(base);
        msg.header.frame_id = frame_;
        sensor_msgs::PointCloud2Modifier modifier(msg);
        // Exact packed official PointXYZRTLT layout: 26 bytes. The driver's
        // timestamp field is FLOAT64 absolute nanoseconds, not seconds.
        modifier.setPointCloud2Fields(7,
          "x",1,sensor_msgs::msg::PointField::FLOAT32,
          "y",1,sensor_msgs::msg::PointField::FLOAT32,
          "z",1,sensor_msgs::msg::PointField::FLOAT32,
          "intensity",1,sensor_msgs::msg::PointField::FLOAT32,
          "tag",1,sensor_msgs::msg::PointField::UINT8,
          "line",1,sensor_msgs::msg::PointField::UINT8,
          "timestamp",1,sensor_msgs::msg::PointField::FLOAT64);
        modifier.resize(points_.size());
        for (size_t n = 0; n < points_.size(); ++n) {
          const auto &p = points_[n]; auto *out = msg.data.data() + n*msg.point_step;
          const float intensity = p.reflectivity;
          const uint8_t tag = 0;
          const double timestamp = static_cast<double>(start_ns + p.offset_ns);
          // memcpy avoids unaligned FLOAT64 access at byte offset 18.
          std::memcpy(out, &p.x, 4); std::memcpy(out+4, &p.y, 4); std::memcpy(out+8, &p.z, 4);
          std::memcpy(out+12, &intensity, 4); std::memcpy(out+16, &tag, 1);
          std::memcpy(out+17, &p.line, 1); std::memcpy(out+18, &timestamp, 8);
        }
        msg.is_dense = true;
        cloud_pub_->publish(msg);
      }
    }
    sensor_msgs::msg::PointCloud2 legacy;
    legacy.header.stamp = rclcpp::Time(start_ns);
    legacy.header.frame_id = legacy_frame_;
    sensor_msgs::PointCloud2Modifier modifier(legacy);
    modifier.setPointCloud2Fields(6,
      "x",1,sensor_msgs::msg::PointField::FLOAT32,
      "y",1,sensor_msgs::msg::PointField::FLOAT32,
      "z",1,sensor_msgs::msg::PointField::FLOAT32,
      "intensity",1,sensor_msgs::msg::PointField::FLOAT32,
      "ring",1,sensor_msgs::msg::PointField::UINT16,
      "time",1,sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points_.size());
    if (!points_.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(legacy,"x"), y(legacy,"y"), z(legacy,"z"),
        intensity(legacy,"intensity"), time(legacy,"time");
      sensor_msgs::PointCloud2Iterator<uint16_t> ring(legacy,"ring");
      for (const auto &p : points_) {
        *x=p.x; *y=p.y; *z=p.z; *intensity=p.reflectivity; *ring=p.ring; *time=p.offset_ns*1e-9f;
        ++x; ++y; ++z; ++intensity; ++ring; ++time;
      }
    }
    legacy.is_dense = true;
    legacy_pub_->publish(legacy);
    points_.clear();
  }
  void Update() {
    if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) return;
    const auto sim = world_->SimTime();
    const int64_t now = sim.sec * 1000000000LL + sim.nsec;
    if (now < last_ns_) { epoch_ns_=now; emitted_=0; points_.clear(); rng_.seed(360); normal_.reset(); }
    last_ns_=now;
    const uint64_t target = static_cast<uint64_t>(std::floor((now-epoch_ns_)*1e-9*rate_ + 1e-7));
    const auto pose = link_->WorldPose();
    while (emitted_ < target) {
      const auto &d = pattern_[emitted_ % pattern_.size()];
      const auto offset = emitted_ % rays_per_frame_;
      if (d.elevation >= min_elevation_ && d.elevation <= max_elevation_) {
        const auto nominal_axis = Axis(d.azimuth, d.elevation);
        const auto world_axis = pose.Rot().RotateVector(nominal_axis);
        ray_->SetPoints(pose.Pos(), pose.Pos()+max_*world_axis);
        double distance; std::string entity;
        ray_->GetIntersection(distance, entity);
        // Default material reflectivity is a configurable approximation.
        // Positive Gazebo laser_retro overrides it on a 0..255 scale.
        double reflectivity = reflectivity_;
        auto collision = boost::dynamic_pointer_cast<physics::Collision>(world_->EntityByName(entity));
        if (collision && collision->GetLaserRetro() > 0)
          reflectivity = std::clamp(collision->GetLaserRetro()/255.0, 0.0, 1.0);
        // Anchor at official 40m/10% and 70m/80% specs; interpolation is an
        // explicit simulation assumption, not a manufacturer response curve.
        const double detection_range = mid360::DetectionRange(reflectivity, max_);
        if (!entity.empty() && std::isfinite(distance) && distance >= min_ && distance < detection_range) {
          // Approximate the 3cm@0.2m / 2cm@10m precision anchors.
          distance += mid360::RangeStddev(distance, range_noise_)*normal_(rng_);
          if (distance >= min_ && distance < detection_range) {
            const double a = d.azimuth + angular_noise_*normal_(rng_);
            const double e = std::clamp(d.elevation + angular_noise_*normal_(rng_),
                                        min_elevation_, max_elevation_);
            const auto p = distance*Axis(a,e);
            const auto ring = static_cast<uint16_t>(std::min(63, static_cast<int>((e-min_elevation_)*64/(max_elevation_-min_elevation_))));
            points_.push_back({static_cast<float>(p.X()),static_cast<float>(p.Y()),static_cast<float>(p.Z()),
              static_cast<uint8_t>(std::lround(reflectivity*255)),static_cast<uint8_t>(emitted_%4),ring,
              static_cast<uint32_t>(std::llround(offset*1e9/rate_))});
          }
        }
      }
      ++emitted_;
      if (emitted_%rays_per_frame_ == 0) {
        const int64_t start = epoch_ns_ + std::llround((emitted_-rays_per_frame_)*1e9/rate_);
        Publish(start);
      }
    }
  }
  gazebo_ros::Node::SharedPtr node_;
  physics::LinkPtr link_; physics::WorldPtr world_; physics::RayShapePtr ray_;
  event::ConnectionPtr connection_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr custom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_, legacy_pub_;
  std::vector<Direction> pattern_; std::vector<Point> points_;
  std::mt19937 rng_{360}; std::normal_distribution<double> normal_{0,1};
  std::string frame_,legacy_frame_;
  uint64_t emitted_=0, rays_per_frame_=20000;
  int64_t epoch_ns_=0,last_ns_=0;
  int format_=1;
  double min_=0.1,max_=70,rate_=200000,frame_rate_=10,range_noise_=0.02,
    angular_noise_=0,reflectivity_=0.8;
  const double min_elevation_=-7*M_PI/180, max_elevation_=52*M_PI/180;
};
GZ_REGISTER_MODEL_PLUGIN(Mid360Plugin)
}  // namespace gazebo
