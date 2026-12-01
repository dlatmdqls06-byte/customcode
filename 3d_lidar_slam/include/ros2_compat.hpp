// ROS 2 transport adapter for the original BSD-licensed A-LOAM sources.
// Estimation, curvature features and Ceres factors stay in upstream sources.
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <algorithm>
#include <type_traits>
#include <cmath>
namespace sensor_msgs {
using PointCloud2 = msg::PointCloud2;
using PointCloud2ConstPtr = msg::PointCloud2::ConstSharedPtr;
using Imu = msg::Imu;
}
namespace nav_msgs {
using Odometry = msg::Odometry;
using OdometryConstPtr = msg::Odometry::ConstSharedPtr;
using Path = msg::Path;
}
namespace geometry_msgs { using PoseStamped = msg::PoseStamped; }
namespace lab {
inline rclcpp::Node::SharedPtr node;
using PublisherHolder = std::shared_ptr<rclcpp::PublisherBase>;
inline std::vector<std::weak_ptr<PublisherHolder>> publisher_handles;
inline void cleanup() {
  for (auto& handle : publisher_handles) if (auto p = handle.lock()) p->reset();
  publisher_handles.clear();
  node.reset();
}
inline builtin_interfaces::msg::Time stamp(double t) {
  return rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
}
inline double seconds(const builtin_interfaces::msg::Time& t) { return rclcpp::Time(t).seconds(); }
}
namespace ros {
inline void init(int argc, char **argv, const char *name) {
  rclcpp::init(argc, argv);
  lab::node = std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
}
inline bool ok() { return rclcpp::ok(); }
inline void spinOnce() { rclcpp::spin_some(lab::node); }
inline void spin() { rclcpp::spin(lab::node); }
using Rate = rclcpp::WallRate;
using Subscriber = rclcpp::SubscriptionBase::SharedPtr;
struct Publisher {
  std::shared_ptr<lab::PublisherHolder> impl;
  template<class M> void publish(const M& msg) const {
    if (rclcpp::ok() && impl && *impl)
      std::static_pointer_cast<rclcpp::Publisher<M>>(*impl)->publish(msg);
  }
};
struct NodeHandle {
  template<class T> void param(const std::string& name, T& out, const T& fallback) {
    using P = std::conditional_t<std::is_floating_point_v<T>, double,
              std::conditional_t<std::is_integral_v<T>, int64_t, T>>;
    if (!lab::node->has_parameter(name)) lab::node->declare_parameter<P>(name, fallback);
    out = static_cast<T>(lab::node->get_parameter(name).get_value<P>());
  }
  template<class M, class F> Subscriber subscribe(const std::string& topic, int, F callback) {
    auto qos = topic == "/velodyne_points" ? rclcpp::QoS(rclcpp::SensorDataQoS()) : rclcpp::QoS(100);
    return lab::node->create_subscription<M>(topic, qos, callback);
  }
  template<class M> Publisher advertise(const std::string& topic, int) {
    auto handle = std::make_shared<lab::PublisherHolder>(lab::node->create_publisher<M>(topic, rclcpp::QoS(100)));
    lab::publisher_handles.push_back(handle);
    return {handle};
  }
};
}
namespace tf {
using Transform = tf2::Transform;
using Quaternion = tf2::Quaternion;
using Vector3 = tf2::Vector3;
struct StampedTransform {
  Transform transform;
  builtin_interfaces::msg::Time time;
  std::string parent, child;
  StampedTransform(const Transform& t, const builtin_interfaces::msg::Time& s, std::string p, std::string c)
      : transform(t), time(s), parent(p), child(c) {}
};
struct TransformBroadcaster {
  tf2_ros::TransformBroadcaster impl{lab::node};
  void sendTransform(const StampedTransform& t) {
    if (!rclcpp::ok()) return;
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = t.time; msg.header.frame_id = t.parent; msg.child_frame_id = t.child;
    msg.transform = tf2::toMsg(t.transform); impl.sendTransform(msg);
  }
};
}
#define ROS_WARN(...) RCLCPP_WARN(lab::node->get_logger(), __VA_ARGS__)
#define ROS_BREAK() throw std::runtime_error("A-LOAM input invariant failed")
