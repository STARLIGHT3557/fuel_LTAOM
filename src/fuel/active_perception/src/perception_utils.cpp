#include <active_perception/perception_utils.h>

#include <cmath>
#include <pcl/filters/voxel_grid.h>

namespace fast_planner {
PerceptionUtils::PerceptionUtils(ros::NodeHandle& nh) {
  nh.param("perception_utils/lidar_360", lidar_360_, false);
  nh.param("perception_utils/lidar_pitch", lidar_pitch_, 0.0);
  double roll, yaw;
  nh.param("perception_utils/lidar_roll", roll, 0.0);
  nh.param("perception_utils/lidar_yaw", yaw, 0.0);
  lidar_rotation_ = (Eigen::AngleAxisd(yaw, Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(lidar_pitch_, Vector3d::UnitY()) *
                     Eigen::AngleAxisd(roll, Vector3d::UnitX())).toRotationMatrix();
  nh.param("perception_utils/lidar_x", lidar_translation_.x(), 0.0);
  nh.param("perception_utils/lidar_y", lidar_translation_.y(), 0.0);
  nh.param("perception_utils/lidar_z", lidar_translation_.z(), 0.0);
  nh.param("perception_utils/lidar_min_elevation", lidar_min_elevation_, -0.122173);
  nh.param("perception_utils/lidar_max_elevation", lidar_max_elevation_, 0.925025);
  nh.param("perception_utils/top_angle", top_angle_, -1.0);
  nh.param("perception_utils/left_angle", left_angle_, -1.0);
  nh.param("perception_utils/right_angle", right_angle_, -1.0);
  nh.param("perception_utils/max_dist", max_dist_, -1.0);
  nh.param("perception_utils/vis_dist", vis_dist_, -1.0);
  // 相机视野裁剪（view_crop.yaml，与 fuel_bridge 共用）：候选视点只计算机头两侧
  // horizontal_fov_deg/2 以内能看到的前沿；竖直方向仍按雷达自身视场判断。
  double crop_horizontal_deg;
  nh.param("view_crop/enabled", view_crop_, false);
  nh.param("view_crop/horizontal_fov_deg", crop_horizontal_deg, 360.0);
  crop_half_horizontal_ = 0.5 * crop_horizontal_deg * M_PI / 180.0;

  n_top_ << 0.0, sin(M_PI_2 - top_angle_), cos(M_PI_2 - top_angle_);
  n_bottom_ << 0.0, -sin(M_PI_2 - top_angle_), cos(M_PI_2 - top_angle_);

  n_left_ << sin(M_PI_2 - left_angle_), 0.0, cos(M_PI_2 - left_angle_);
  n_right_ << -sin(M_PI_2 - right_angle_), 0.0, cos(M_PI_2 - right_angle_);
  T_cb_ << 0, -1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1;
  T_bc_ = T_cb_.inverse();

  // FOV vertices in body frame, for FOV visualization
  double hor = vis_dist_ * tan(left_angle_);
  double vert = vis_dist_ * tan(top_angle_);
  Vector3d origin(0, 0, 0);
  Vector3d left_up(vis_dist_, hor, vert);
  Vector3d left_down(vis_dist_, hor, -vert);
  Vector3d right_up(vis_dist_, -hor, vert);
  Vector3d right_down(vis_dist_, -hor, -vert);

  cam_vertices1_.push_back(origin);
  cam_vertices2_.push_back(left_up);
  cam_vertices1_.push_back(origin);
  cam_vertices2_.push_back(left_down);
  cam_vertices1_.push_back(origin);
  cam_vertices2_.push_back(right_up);
  cam_vertices1_.push_back(origin);
  cam_vertices2_.push_back(right_down);

  cam_vertices1_.push_back(left_up);
  cam_vertices2_.push_back(right_up);
  cam_vertices1_.push_back(right_up);
  cam_vertices2_.push_back(right_down);
  cam_vertices1_.push_back(right_down);
  cam_vertices2_.push_back(left_down);
  cam_vertices1_.push_back(left_down);
  cam_vertices2_.push_back(left_up);
}

void PerceptionUtils::setPose(const Vector3d& pos, const double& yaw) {
  pos_ = pos;
  yaw_ = yaw;

  // Transform the normals of camera FOV
  Eigen::Matrix3d R_wb;
  R_wb << cos(yaw_), -sin(yaw_), 0.0, sin(yaw_), cos(yaw_), 0.0, 0.0, 0.0, 1.0;
  sensor_pos_ = pos_;
  if (lidar_360_) sensor_pos_ += R_wb * lidar_translation_;
  Vector3d pc = pos_;

  Eigen::Matrix4d T_wb = Eigen::Matrix4d::Identity();
  T_wb.block<3, 3>(0, 0) = R_wb;
  T_wb.block<3, 1>(0, 3) = pc;
  Eigen::Matrix4d T_wc = T_wb * T_bc_;
  Eigen::Matrix3d R_wc = T_wc.block<3, 3>(0, 0);
  // Vector3d t_wc = T_wc.block<3, 1>(0, 3);
  normals_ = { n_top_, n_bottom_, n_left_, n_right_ };
  for (auto& n : normals_)
    n = R_wc * n;
}

void PerceptionUtils::getFOV(vector<Vector3d>& list1, vector<Vector3d>& list2) {
  list1.clear();
  list2.clear();

  if (lidar_360_) {
    for (int i = 0; i < 36; ++i) {
      double a = i * 2.0 * M_PI / 36.0, b = (i + 1) * 2.0 * M_PI / 36.0;
      for (double elev : {lidar_min_elevation_, lidar_max_elevation_}) {
        Vector3d p1(cos(elev) * cos(a), cos(elev) * sin(a), sin(elev));
        Vector3d p2(cos(elev) * cos(b), cos(elev) * sin(b), sin(elev));
        const Eigen::Matrix3d rotation =
            Eigen::AngleAxisd(yaw_, Vector3d::UnitZ()).toRotationMatrix() * lidar_rotation_;
        p1 = rotation * p1;
        p2 = rotation * p2;
        if (view_crop_ && (!insideViewCrop(p1) || !insideViewCrop(p2))) continue;
        list1.push_back(sensor_pos_ + vis_dist_ * p1);
        list2.push_back(sensor_pos_ + vis_dist_ * p2);
      }
    }
    if (view_crop_) {
      // Side edges of the camera crop sector.
      for (double side : {-crop_half_horizontal_, crop_half_horizontal_}) {
        const Vector3d edge(cos(yaw_ + side), sin(yaw_ + side), 0.0);
        list1.push_back(sensor_pos_);
        list2.push_back(sensor_pos_ + vis_dist_ * edge);
      }
    }
    return;
  }
  // Get info for visualizing FOV at (pos, yaw)
  Eigen::Matrix3d Rwb;
  Rwb << cos(yaw_), -sin(yaw_), 0, sin(yaw_), cos(yaw_), 0, 0, 0, 1;
  for (int i = 0; i < cam_vertices1_.size(); ++i) {
    auto p1 = Rwb * cam_vertices1_[i] + pos_;
    auto p2 = Rwb * cam_vertices2_[i] + pos_;
    list1.push_back(p1);
    list2.push_back(p2);
  }
}

bool PerceptionUtils::insideFOV(const Vector3d& point) {
  Eigen::Vector3d dir = point - sensor_pos_;
  if (dir.norm() > max_dist_) return false;
  if (view_crop_ && !insideViewCrop(dir)) return false;

  if (lidar_360_) {
    // Test elevation in the mounted lidar frame, not the level body frame.
    dir = lidar_rotation_.transpose() * (Eigen::AngleAxisd(-yaw_, Vector3d::UnitZ()) * dir);
    double elevation = atan2(dir.z(), hypot(dir.x(), dir.y()));
    return elevation >= lidar_min_elevation_ && elevation <= lidar_max_elevation_;
  }
  dir.normalize();
  for (auto n : normals_) {
    if (dir.dot(n) < 0.0) return false;
  }
  return true;
}

bool PerceptionUtils::insideViewCrop(const Vector3d& dir) const {
  // Azimuth relative to the heading of a gimbal that follows yaw.
  const double forward = cos(yaw_) * dir.x() + sin(yaw_) * dir.y();
  const double left = -sin(yaw_) * dir.x() + cos(yaw_) * dir.y();
  return fabs(atan2(left, forward)) <= crop_half_horizontal_;
}

void PerceptionUtils::getFOVBoundingBox(Vector3d& bmin, Vector3d& bmax) {
  if (lidar_360_) {
    bmin = sensor_pos_ - Vector3d::Constant(max_dist_);
    bmax = sensor_pos_ + Vector3d::Constant(max_dist_);
    return;
  }
  double left = yaw_ + left_angle_;
  double right = yaw_ - right_angle_;
  Vector3d left_pt = pos_ + max_dist_ * Vector3d(cos(left), sin(left), 0);
  Vector3d right_pt = pos_ + max_dist_ * Vector3d(cos(right), sin(right), 0);
  vector<Vector3d> points = { left_pt, right_pt };
  if (left > 0 && right < 0)
    points.push_back(pos_ + max_dist_ * Vector3d(1, 0, 0));
  else if (left > M_PI_2 && right < M_PI_2)
    points.push_back(pos_ + max_dist_ * Vector3d(0, 1, 0));
  else if (left > -M_PI_2 && right < -M_PI_2)
    points.push_back(pos_ + max_dist_ * Vector3d(0, -1, 0));
  else if ((left > M_PI && right < M_PI) || (left > -M_PI && right < -M_PI))
    points.push_back(pos_ + max_dist_ * Vector3d(-1, 0, 0));

  bmax = bmin = pos_;
  for (auto p : points) {
    bmax = bmax.array().max(p.array());
    bmin = bmin.array().min(p.array());
  }
}

}  // namespace fast_planner
