#pragma once
#include <chrono>
#include "common_lib.h"
#include "ros2_support.hpp"
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

// Bootstrap a fixed-map FAST-LIO2 filter with coarse/fine ICP as in
// liangheming/FASTLIO2_ROS2 localizer. No mapping backend in this mode.
class FixedMap {
    using Cloud = pcl::PointCloud<PointType>;
    using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
    using Scan = sensor_msgs::msg::PointCloud2;
    rclcpp::Subscription<Pose>::SharedPtr seed_sub;
    rclcpp::Publisher<Scan>::SharedPtr map_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr base_pub;
    Eigen::Affine3d seed = Eigen::Affine3d::Identity();
    using Clock = std::chrono::steady_clock;
    Clock::time_point seed_time;
    // The target is immutable for the lifetime of this fixed map.
    pcl::search::KdTree<PointType>::Ptr target_tree{new pcl::search::KdTree<PointType>};
    bool pending = false;
public:
    Cloud::Ptr prior{new Cloud};
    bool tracking = false;
    bool restart = false;
    bool reuse_imu = false;
    bool waiting() const { return !tracking && !pending; }

    explicit FixedMap(const std::string &path) {
        auto node = humble::node();
        pcl::PointCloud<pcl::PointXYZ> xyz;
        if (path.empty() || pcl::io::loadPCDFile(path, xyz) < 0)
            throw std::runtime_error("Cannot load fixed PCD: " + path);
        for (const auto &v : xyz) {
            if (!v.getVector3fMap().allFinite()) continue;
            PointType p{};
            p.getVector3fMap() = v.getVector3fMap();
            prior->push_back(p);
        }
        if (prior->size() < 1000) throw std::runtime_error("Too few finite map points");
        const auto build_start = Clock::now();
        target_tree->setInputCloud(prior);
        RCLCPP_INFO(node->get_logger(), "Startup ICP target tree: %.1f ms (%zu points)",
                    std::chrono::duration<double, std::milli>(Clock::now() - build_start).count(),
                    prior->size());
        map_pub = node->create_publisher<Scan>("/fastlio2/global_map", rclcpp::QoS(1).transient_local());
        Scan msg;
        pcl::toROSMsg(xyz, msg);
        msg.header.frame_id = "map";
        msg.header.stamp = node->now();
        map_pub->publish(msg);
        odom_pub = node->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        base_pub = node->create_publisher<nav_msgs::msg::Odometry>("/fastlio2/base_odom", 10);
        seed_sub = node->create_subscription<Pose>("/initialpose", 1, [this](Pose::ConstSharedPtr msg) {
            const auto &p = msg->pose.pose;
            Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
            Eigen::Vector3d t(p.position.x,p.position.y,p.position.z);
            if (msg->header.frame_id != "map" || !t.allFinite() || !(std::abs(q.norm()-1)<.05)) return;
            seed.linear() = q.normalized().toRotationMatrix();
            seed.translation() = t;
            seed_time = Clock::now();
            reuse_imu = tracking;
            pending = restart = true;
            tracking = false;
        });
        RCLCPP_INFO(node->get_logger(), "Fixed PCD ready. Waiting for an initial pose on /initialpose");
    }

    bool initialize(const Cloud::Ptr &scan, const Eigen::Affine3d &base_from_imu, state_ikfom &s) {
        if (tracking) return true;
        if (!pending || scan->size() < 100) return false;
        const auto ready = Clock::now();
        pending = false;
        Eigen::Affine3d imu_from_lidar = Eigen::Affine3d::Identity();
        imu_from_lidar.linear() = s.offset_R_L_I.toRotationMatrix();
        imu_from_lidar.translation() = s.offset_T_L_I;
        Eigen::Matrix4f guess = (seed * base_from_imu * imu_from_lidar).matrix().cast<float>();
        pcl::IterativeClosestPoint<PointType,PointType> icp;
        icp.setInputTarget(prior);
        icp.setInputSource(scan);
        // force_no_recompute also prevents correspondence estimation from rebuilding it.
        icp.setSearchMethodTarget(target_tree, true);
        icp.setMaximumIterations(25);
        icp.setTransformationEpsilon(1e-7);
        Cloud aligned;
        const auto begin = Clock::now();
        auto coarse = begin;
        for (double radius : {1.0, .3}) {
            icp.setMaxCorrespondenceDistance(radius);
            icp.align(aligned, guess);
            if (radius == 1.0) coarse = Clock::now();
            if (!icp.hasConverged()) {
                RCLCPP_WARN(humble::node()->get_logger(), "ICP failed, send a new initial pose");
                return false;
            }
            guess = icp.getFinalTransformation();
        }
        const auto fine = Clock::now();
        size_t inliers = 0;
        std::vector<int> index(1);
        std::vector<float> dist(1);
        for (auto &p : aligned)
            if (icp.getSearchMethodTarget()->nearestKSearch(p,1,index,dist) && dist[0]<.04) ++inliers;
        const auto checked = Clock::now();
        auto ms = [](Clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); };
        RCLCPP_INFO(humble::node()->get_logger(),
            "Relocalization ms: seed_to_scan=%.1f coarse=%.1f fine=%.1f check=%.1f total=%.1f",
            ms(ready-seed_time), ms(coarse-begin), ms(fine-coarse),
            ms(checked-fine), ms(checked-seed_time));
        const Eigen::Affine3d pose = Eigen::Affine3d(guess.cast<double>()) * imu_from_lidar.inverse();
        if (inliers < aligned.size() * .6 || !pose.matrix().allFinite() ||
            (pose.translation() - (seed * base_from_imu).translation()).norm() > 1.5) {
            RCLCPP_WARN(humble::node()->get_logger(), "ICP rejected, send a new initial pose");
            return false;
        }
        // Preserve body-frame velocity when ICP corrects the map orientation.
        if (reuse_imu)
            s.vel = (pose.linear() * s.rot.toRotationMatrix().transpose() * s.vel).eval();
        else
            s.vel.setZero();
        s.pos = pose.translation();
        s.rot = SO3(pose.rotation());
        tracking = true;
        RCLCPP_INFO(humble::node()->get_logger(), "Fixed-map ICP initialized (%zu/%zu)", inliers, aligned.size());
        return true;
    }

    void publish(const geometry_msgs::msg::TransformStamped &tf) {
        nav_msgs::msg::Odometry odom;
        odom.header = tf.header;
        odom.child_frame_id = tf.child_frame_id;
        odom.pose.pose.orientation = tf.transform.rotation;
        const auto &t = tf.transform.translation;
        odom.pose.pose.position.x = t.x;
        odom.pose.pose.position.y = t.y;
        odom.pose.pose.position.z = t.z;
        odom_pub->publish(odom);
        base_pub->publish(odom);
    }
};
