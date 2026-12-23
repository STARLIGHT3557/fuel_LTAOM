#include <algorithm>
#include <clocale>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <tf2_ros/transform_broadcaster.h>

class LtaomOdomAdapter {
 public:
  LtaomOdomAdapter() : private_nh_("~") {
    std::string raw_odom_topic, body_odom_topic, local_odom_topic, path_topic;
    std::string odom_topic, transform_topic, localization_topic, session;
    private_nh_.param<std::string>("raw_odom_topic", raw_odom_topic,
                                   "/laserMapping/odometry");
    private_nh_.param<std::string>("body_odom_topic", body_odom_topic,
                                   "/laserMapping/odometry_body");
    private_nh_.param<std::string>("local_odom_topic", local_odom_topic,
                                   "/mavros/local_position/odom");
    private_nh_.param<std::string>("pgo_path_topic", path_topic, "/aft_pgo_path");
    private_nh_.param<std::string>("odom_topic", odom_topic, "/ltaom/odom_aligned");
    private_nh_.param<std::string>("transform_topic", transform_topic,
                                   "/ltaom/map_to_odom");
    private_nh_.param<std::string>("localization_topic", localization_topic,
                                   "/ltaom/localized");
    private_nh_.param<std::string>("world_frame", world_frame_, "ltaom_map");
    private_nh_.param<std::string>("control_frame", control_frame_, "map");
    private_nh_.param<std::string>("session", session, "fresh");
    private_nh_.param("max_translation_rate", max_translation_rate_, 0.5);
    private_nh_.param("max_rotation_rate", max_rotation_rate_, 0.0872664626);
    private_nh_.param("path_match_tolerance", path_match_tolerance_, 0.2);
    private_nh_.param("odom_pair_tolerance", odom_pair_tolerance_, 0.05);
    private_nh_.param("correction_translation_tolerance",
                      correction_translation_tolerance_, 0.05);
    private_nh_.param("correction_rotation_tolerance",
                      correction_rotation_tolerance_, 0.0174532925);
    private_nh_.param("freeze_correction_after_localization",
                      freeze_correction_after_localization_, false);
    private_nh_.param("max_inflight_translation", max_inflight_translation_, 0.2);
    private_nh_.param("max_inflight_rotation", max_inflight_rotation_, 0.0872664626);
    private_nh_.param("assume_aligned_start", assume_aligned_start_, false);
    private_nh_.param("output_from_lio", output_from_lio_, false);
    if (session != "fresh" && session != "save" && session != "load")
      throw std::invalid_argument("session must be one of fresh, save or load");
    if (world_frame_.empty() || control_frame_.empty() || world_frame_ == control_frame_ ||
        max_translation_rate_ <= 0.0 || max_rotation_rate_ <= 0.0 ||
        path_match_tolerance_ <= 0.0 || odom_pair_tolerance_ <= 0.0 ||
        correction_translation_tolerance_ <= 0.0 ||
        correction_rotation_tolerance_ <= 0.0 ||
        max_inflight_translation_ <= 0.0 || max_inflight_rotation_ <= 0.0 ||
        !std::isfinite(max_translation_rate_) || !std::isfinite(max_rotation_rate_) ||
        !std::isfinite(path_match_tolerance_) || !std::isfinite(odom_pair_tolerance_) ||
        !std::isfinite(correction_translation_tolerance_) ||
        !std::isfinite(correction_rotation_tolerance_) ||
        !std::isfinite(max_inflight_translation_) || !std::isfinite(max_inflight_rotation_)) {
      throw std::invalid_argument("invalid LTAOM odometry adapter parameters");
    }

    localized_ = session != "load";
    initial_localization_complete_ = localized_;
    if (assume_aligned_start_ && session == "load") {
      // 仿真第二次运行与第一次使用同一出生坐标和 LIO 原点，历史地图坐标系在启动时
      // 已对齐；无需等待全局重定位，后续仅用经过门控的 LTAOM 回环修正抑制漂移。
      localized_ = true;
      initial_localization_complete_ = true;
    }
    raw_odom_sub_ = nh_.subscribe(raw_odom_topic, 200,
                                  &LtaomOdomAdapter::rawOdomCallback, this);
    body_odom_sub_ = nh_.subscribe(body_odom_topic, 50,
                                   &LtaomOdomAdapter::bodyOdomCallback, this);
    local_odom_sub_ = nh_.subscribe(local_odom_topic, 100,
                                    &LtaomOdomAdapter::localOdomCallback, this);
    path_sub_ = nh_.subscribe(path_topic, 10, &LtaomOdomAdapter::pathCallback, this);
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>(odom_topic, 10);
    transform_pub_ = nh_.advertise<geometry_msgs::TransformStamped>(transform_topic, 1, true);
    localization_pub_ = nh_.advertise<std_msgs::Bool>(localization_topic, 1, true);
    timer_ = nh_.createTimer(ros::Duration(0.02), &LtaomOdomAdapter::timerCallback, this);

    ROS_INFO("LTAOM map->odom adapter: PGO=%s local odom=%s session=%s aligned_start=%d output_from_lio=%d",
             path_topic.c_str(), local_odom_topic.c_str(), session.c_str(),
             assume_aligned_start_, output_from_lio_);
  }

 private:
  static bool poseTransform(const geometry_msgs::Pose& pose, Eigen::Isometry3d& transform) {
    Eigen::Quaterniond rotation(pose.orientation.w, pose.orientation.x,
                                pose.orientation.y, pose.orientation.z);
    const Eigen::Vector3d translation(pose.position.x, pose.position.y, pose.position.z);
    if (!translation.allFinite() || !rotation.coeffs().allFinite() ||
        !std::isfinite(rotation.norm()) || rotation.norm() < 1e-6) {
      return false;
    }
    rotation.normalize();
    transform = Eigen::Isometry3d::Identity();
    transform.linear() = rotation.toRotationMatrix();
    transform.translation() = translation;
    return true;
  }

  static Eigen::Quaterniond orientation(const Eigen::Isometry3d& transform) {
    return Eigen::Quaterniond(transform.linear()).normalized();
  }

  void rawOdomCallback(const nav_msgs::OdometryConstPtr& msg) {
    if (msg->header.stamp.isZero()) return;
    Eigen::Isometry3d pose;
    if (!poseTransform(msg->pose.pose, pose)) {
      ROS_WARN_THROTTLE(1.0, "Ignoring invalid FASTER-LIO odometry pose");
      return;
    }
    if (have_raw_pose_ && !last_raw_stamp_.isZero()) {
      const double dt = (msg->header.stamp - last_raw_stamp_).toSec();
      if (dt > 1e-4 && dt < 0.5) {
        const Eigen::Vector3d velocity_world =
            (pose.translation() - latest_raw_pose_.translation()) / dt;
        latest_raw_body_velocity_ = latest_raw_pose_.linear().transpose() * velocity_world;
      } else {
        latest_raw_body_velocity_.setZero();
      }
    }
    latest_raw_pose_ = pose;
    latest_raw_odom_ = *msg;
    last_raw_stamp_ = msg->header.stamp;
    have_raw_pose_ = true;
    raw_odom_.push_back(*msg);
    while (raw_odom_.size() > 2000) raw_odom_.pop_front();
  }

  void bodyOdomCallback(const nav_msgs::OdometryConstPtr& msg) {
    if (msg->header.stamp.isZero()) return;
    Eigen::Isometry3d pose;
    if (!poseTransform(msg->pose.pose, pose)) {
      ROS_WARN_THROTTLE(1.0, "Ignoring invalid FASTER-LIO body odometry pose");
      return;
    }
    body_odom_.push_back(*msg);
    while (body_odom_.size() > 100) body_odom_.pop_front();
    updateLioToControlTransform();
  }

  void localOdomCallback(const nav_msgs::OdometryConstPtr& msg) {
    if (msg->header.stamp.isZero()) return;
    if (msg->header.frame_id != control_frame_) {
      ROS_WARN_THROTTLE(1.0, "MAVROS odometry frame '%s' does not match control_frame '%s'",
                        msg->header.frame_id.c_str(), control_frame_.c_str());
      return;
    }
    Eigen::Isometry3d pose;
    if (!poseTransform(msg->pose.pose, pose)) {
      ROS_WARN_THROTTLE(1.0, "Ignoring invalid MAVROS local odometry pose");
      return;
    }
    local_odom_.push_back(*msg);
    while (local_odom_.size() > 100) local_odom_.pop_front();
    latest_local_odom_ = *msg;
    have_local_odom_ = true;
    updateLioToControlTransform();
    publishAlignedOdometry();
  }

  void updateLioToControlTransform() {
    if (have_lio_to_control_ || body_odom_.empty() || local_odom_.empty()) return;
    auto nearest_local = local_odom_.end();
    auto nearest_body = body_odom_.end();
    double nearest_delta = std::numeric_limits<double>::infinity();
    for (auto body = body_odom_.begin(); body != body_odom_.end(); ++body) {
      for (auto local = local_odom_.begin(); local != local_odom_.end(); ++local) {
        const double delta = std::abs((body->header.stamp - local->header.stamp).toSec());
        if (delta < nearest_delta) {
          nearest_delta = delta;
          nearest_body = body;
          nearest_local = local;
        }
      }
    }
    if (nearest_delta > odom_pair_tolerance_) return;

    Eigen::Isometry3d lio_body, control_body;
    if (!poseTransform(nearest_body->pose.pose, lio_body) ||
        !poseTransform(nearest_local->pose.pose, control_body)) {
      ROS_WARN_THROTTLE(1.0, "Cannot calibrate LIO-to-local-odometry frame transform");
      return;
    }
    lio_to_control_ = lio_body * control_body.inverse();
    have_lio_to_control_ = true;
    ROS_INFO("Calibrated static FASTER-LIO to MAVROS local-frame transform");
  }

  void pathCallback(const nav_msgs::PathConstPtr& msg) {
    if (freeze_correction_after_localization_ && initial_localization_complete_) return;
    if (msg->poses.empty()) return;
    const auto& optimized = msg->poses.back();
    const ros::Time stamp = optimized.header.stamp;
    if (stamp.isZero() || (!last_pgo_stamp_.isZero() && stamp <= last_pgo_stamp_)) return;
    if (optimized.header.frame_id != msg->header.frame_id) {
      ROS_WARN_THROTTLE(1.0, "LTAOM path contains inconsistent frame IDs");
      return;
    }

    auto nearest = raw_odom_.end();
    double nearest_delta = std::numeric_limits<double>::infinity();
    for (auto it = raw_odom_.begin(); it != raw_odom_.end(); ++it) {
      const double delta = std::abs((it->header.stamp - stamp).toSec());
      if (delta < nearest_delta) {
        nearest_delta = delta;
        nearest = it;
      }
    }
    if (nearest == raw_odom_.end() || nearest_delta > path_match_tolerance_) {
      ROS_WARN_THROTTLE(1.0,
          "Cannot pair optimized keyframe with FASTER-LIO odometry (delta %.3f s)",
          nearest_delta);
      return;
    }

    Eigen::Isometry3d raw_pose, optimized_pose;
    if (!poseTransform(nearest->pose.pose, raw_pose) ||
        !poseTransform(optimized.pose, optimized_pose)) {
      ROS_WARN_THROTTLE(1.0, "Ignoring invalid LTAOM optimized pose");
      return;
    }
    const Eigen::Isometry3d correction = optimized_pose * raw_pose.inverse();
    last_pgo_stamp_ = stamp;

    // 初始定位完成后只接受小幅回环修正，避免一次大跳变把旧占据图
    // 或正在执行的轨迹推到错误坐标；初始定位阶段仍允许较大修正收敛。
    if (initial_localization_complete_) {
      const Eigen::Isometry3d delta = current_correction_.inverse() * correction;
      const double translation_delta = delta.translation().norm();
      const double rotation_delta = Eigen::AngleAxisd(delta.linear()).angle();
      if (translation_delta > max_inflight_translation_ ||
          rotation_delta > max_inflight_rotation_) {
        ROS_WARN_THROTTLE(1.0,
            "Rejected in-flight LTAOM correction: delta t=%.3f m r=%.3f rad "
            "beyond gate (%.3f m, %.3f rad)",
            translation_delta, rotation_delta, max_inflight_translation_,
            max_inflight_rotation_);
        return;
      }
    }

    desired_correction_ = correction;
    have_correction_ = true;
    if (!initial_localization_complete_) {
      initial_localization_pending_ = true;
      ROS_INFO("LTAOM matched historical keyframe; smoothly applying map->odom correction");
    } else {
      ROS_INFO("LTAOM accepted a loop-closure correction at %.3f", stamp.toSec());
    }
  }

  void advanceCorrection(double dt) {
    if (!have_correction_ || dt <= 0.0) return;
    const Eigen::Vector3d translation_error =
        desired_correction_.translation() - current_correction_.translation();
    const double translation_distance = translation_error.norm();
    if (translation_distance > 1e-9) {
      const double step = std::min(translation_distance, max_translation_rate_ * dt);
      current_correction_.translation() += translation_error * (step / translation_distance);
    }

    Eigen::Quaterniond current_rotation = orientation(current_correction_);
    const Eigen::Quaterniond desired_rotation = orientation(desired_correction_);
    const double angle = current_rotation.angularDistance(desired_rotation);
    if (angle > 1e-9) {
      const double fraction = std::min(1.0, max_rotation_rate_ * dt / angle);
      current_rotation = current_rotation.slerp(fraction, desired_rotation).normalized();
      current_correction_.linear() = current_rotation.toRotationMatrix();
    }

    if (initial_localization_pending_ && have_lio_to_control_ &&
        translation_distance <= correction_translation_tolerance_ &&
        angle <= correction_rotation_tolerance_) {
      initial_localization_pending_ = false;
      initial_localization_complete_ = true;
      localized_ = true;
      ROS_INFO("LTAOM localization is aligned to the prior map");
      for (int i = 1; i <= 10; ++i) {
        ROS_INFO("[定位成功提示 %d/10] 历史地图定位成功，可以开始第二次探索。", i);
      }
    }
  }

  bool outputReady() const {
    if (output_from_lio_) return have_raw_pose_ && have_local_odom_;
    return have_local_odom_ && have_lio_to_control_;
  }

  Eigen::Isometry3d mapToControl() const {
    if (output_from_lio_ && have_raw_pose_ && have_local_odom_) {
      Eigen::Isometry3d control_body;
      if (poseTransform(latest_local_odom_.pose.pose, control_body)) {
        // 仿真 LIO 里程计与历史地图同源，直接用修正后的 LIO 位姿计算
        // ltaom_map 到 MAVROS 控制系 map 的动态变换，避免两套里程计漂移不同
        // 导致规划轨迹和建图点云错位。
        return (current_correction_ * latest_raw_pose_) * control_body.inverse();
      }
    }
    return current_correction_ * lio_to_control_;
  }

  void publishAlignedOdometry() {
    if (output_from_lio_) {
      if (!have_raw_pose_) return;
      const Eigen::Isometry3d map_body = current_correction_ * latest_raw_pose_;
      const Eigen::Quaterniond map_rotation = orientation(map_body);
      nav_msgs::Odometry output = latest_raw_odom_;
      output.header.frame_id = world_frame_;
      output.pose.pose.position.x = map_body.translation().x();
      output.pose.pose.position.y = map_body.translation().y();
      output.pose.pose.position.z = map_body.translation().z();
      output.pose.pose.orientation.w = map_rotation.w();
      output.pose.pose.orientation.x = map_rotation.x();
      output.pose.pose.orientation.y = map_rotation.y();
      output.pose.pose.orientation.z = map_rotation.z();
      output.twist.twist.linear.x = latest_raw_body_velocity_.x();
      output.twist.twist.linear.y = latest_raw_body_velocity_.y();
      output.twist.twist.linear.z = latest_raw_body_velocity_.z();
      output.twist.twist.angular.x = 0.0;
      output.twist.twist.angular.y = 0.0;
      output.twist.twist.angular.z = 0.0;
      output.child_frame_id = "base_link";
      odom_pub_.publish(output);
      return;
    }
    if (!have_local_odom_ || !have_lio_to_control_) return;
    Eigen::Isometry3d control_body;
    if (!poseTransform(latest_local_odom_.pose.pose, control_body)) return;
    const Eigen::Isometry3d map_control = mapToControl();
    const Eigen::Isometry3d map_body = map_control * control_body;
    const Eigen::Quaterniond map_rotation = orientation(map_body);
    const Eigen::Quaterniond control_rotation = orientation(control_body);

    nav_msgs::Odometry output = latest_local_odom_;
    output.header.frame_id = world_frame_;
    output.pose.pose.position.x = map_body.translation().x();
    output.pose.pose.position.y = map_body.translation().y();
    output.pose.pose.position.z = map_body.translation().z();
    output.pose.pose.orientation.w = map_rotation.w();
    output.pose.pose.orientation.x = map_rotation.x();
    output.pose.pose.orientation.y = map_rotation.y();
    output.pose.pose.orientation.z = map_rotation.z();

    const Eigen::Vector3d velocity_body(
        latest_local_odom_.twist.twist.linear.x,
        latest_local_odom_.twist.twist.linear.y,
        latest_local_odom_.twist.twist.linear.z);
    const Eigen::Vector3d angular_body(
        latest_local_odom_.twist.twist.angular.x,
        latest_local_odom_.twist.twist.angular.y,
        latest_local_odom_.twist.twist.angular.z);
    const Eigen::Vector3d velocity_map =
        map_control.linear() * (control_rotation * velocity_body);
    const Eigen::Vector3d angular_map =
        map_control.linear() * (control_rotation * angular_body);
    output.twist.twist.linear.x = velocity_map.x();
    output.twist.twist.linear.y = velocity_map.y();
    output.twist.twist.linear.z = velocity_map.z();
    output.twist.twist.angular.x = angular_map.x();
    output.twist.twist.angular.y = angular_map.y();
    output.twist.twist.angular.z = angular_map.z();
    output.child_frame_id = latest_local_odom_.child_frame_id;
    odom_pub_.publish(output);
  }

  void timerCallback(const ros::TimerEvent& event) {
    advanceCorrection((event.current_real - event.last_real).toSec());
    publishAlignedOdometry();

    if (outputReady()) {
      if (assume_aligned_start_ && !aligned_start_announced_) {
        aligned_start_announced_ = true;
        ROS_INFO("LTAOM aligned-start localization active: using prior map origin");
        for (int i = 1; i <= 10; ++i) {
          ROS_INFO("[定位成功提示 %d/10] 历史地图坐标已对齐，可以开始第二次探索。", i);
        }
      }
      geometry_msgs::TransformStamped transform;
      transform.header.stamp = ros::Time::now();
      transform.header.frame_id = world_frame_;
      transform.child_frame_id = control_frame_;
      const Eigen::Isometry3d map_control = mapToControl();
      const Eigen::Quaterniond rotation = orientation(map_control);
      transform.transform.translation.x = map_control.translation().x();
      transform.transform.translation.y = map_control.translation().y();
      transform.transform.translation.z = map_control.translation().z();
      transform.transform.rotation.w = rotation.w();
      transform.transform.rotation.x = rotation.x();
      transform.transform.rotation.y = rotation.y();
      transform.transform.rotation.z = rotation.z();
      transform_pub_.publish(transform);
      tf_broadcaster_.sendTransform(transform);
    }

    std_msgs::Bool status;
    status.data = localized_ && outputReady();
    localization_pub_.publish(status);
  }

  ros::NodeHandle nh_, private_nh_;
  ros::Subscriber raw_odom_sub_, body_odom_sub_, local_odom_sub_, path_sub_;
  ros::Publisher odom_pub_, transform_pub_, localization_pub_;
  ros::Timer timer_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  std::deque<nav_msgs::Odometry> raw_odom_, body_odom_, local_odom_;
  nav_msgs::Odometry latest_local_odom_;
  nav_msgs::Odometry latest_raw_odom_;
  Eigen::Isometry3d latest_raw_pose_{Eigen::Isometry3d::Identity()};
  Eigen::Vector3d latest_raw_body_velocity_{Eigen::Vector3d::Zero()};
  ros::Time last_raw_stamp_;
  ros::Time last_pgo_stamp_;
  Eigen::Isometry3d current_correction_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d desired_correction_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d lio_to_control_{Eigen::Isometry3d::Identity()};
  std::string world_frame_, control_frame_;
  double max_translation_rate_{0.5}, max_rotation_rate_{0.0872664626};
  double path_match_tolerance_{0.2}, odom_pair_tolerance_{0.05};
  double correction_translation_tolerance_{0.05};
  double correction_rotation_tolerance_{0.0174532925};
  double max_inflight_translation_{0.2}, max_inflight_rotation_{0.0872664626};
  bool have_local_odom_{false}, have_lio_to_control_{false}, have_correction_{false};
  bool have_raw_pose_{false};
  bool localized_{true}, initial_localization_complete_{true};
  bool initial_localization_pending_{false};
  bool freeze_correction_after_localization_{false};
  bool assume_aligned_start_{false};
  bool aligned_start_announced_{false};
  bool output_from_lio_{false};
};

namespace {
// glibc starts C++ programs in the "C" locale regardless of the environment;
// log4cxx then converts UTF-8 log strings to "?" per byte. Enable the UTF-8
// environment locale so Chinese ROS_INFO messages render correctly.
void enableUtf8Locale() {
  if (std::setlocale(LC_ALL, "") != nullptr) {
    const char* current = std::setlocale(LC_CTYPE, nullptr);
    if (current != nullptr && std::string(current) != "C")
      return;
  }
  if (std::setlocale(LC_ALL, "C.UTF-8") == nullptr)
    std::setlocale(LC_ALL, "zh_CN.UTF-8");
}
}  // namespace

int main(int argc, char** argv) {
  enableUtf8Locale();
  ros::init(argc, argv, "ltaom_odom_adapter");
  try {
    LtaomOdomAdapter adapter;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("LTAOM odometry adapter startup failed: %s", error.what());
    return 1;
  }
  return 0;
}
