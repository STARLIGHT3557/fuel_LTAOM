// MID360 CSV ray traversal using the Livox ODE multiray implementation.
// A cloud is an instantaneous scan in the sensor frame, containing hits only.
#include <gazebo/plugins/RayPlugin.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/Sensor.hh>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <fstream>
#include <sstream>
#include <cmath>
#include <stdexcept>
#include "livox_laser_simulation/livox_ode_multiray_shape.h"

namespace gazebo {
class FuelMid360Plugin : public RayPlugin {
 public:
  void Load(sensors::SensorPtr parent, sdf::ElementPtr sdf) override {
    std::ifstream file(sdf->Get<std::string>("csv_file_name"));
    if (!file) throw std::runtime_error("Cannot open MID360 scan CSV");
    std::string line;
    std::getline(file, line);  // Time/s,Azimuth/deg,Zenith/deg
    while (std::getline(file, line)) {
      std::istringstream row(line);
      std::string t, azimuth, zenith;
      if (!std::getline(row, t, ',') || !std::getline(row, azimuth, ',') ||
          !std::getline(row, zenith, ',')) continue;
      const double yaw = std::stod(azimuth) * M_PI / 180.0;
      const double elevation = M_PI_2 - std::stod(zenith) * M_PI / 180.0;
      // CSV azimuth/elevation are sensor-local; mounting is applied by physics.
      directions_.emplace_back(std::cos(elevation) * std::cos(yaw),
                               std::cos(elevation) * std::sin(yaw), std::sin(elevation));
    }
    if (directions_.empty()) throw std::runtime_error("Empty MID360 scan CSV");
    samples_ = sdf->Get<int>("samples");
    stride_ = sdf->Get<int>("downsample");
    minimum_ = sdf->GetElement("ray")->GetElement("range")->Get<double>("min");
    maximum_ = sdf->GetElement("ray")->GetElement("range")->Get<double>("max");
    min_elevation_ = sdf->Get<double>("min_elevation");
    max_elevation_ = sdf->Get<double>("max_elevation");
    if (samples_ <= 0 || stride_ <= 0 || minimum_ < 0 || maximum_ <= minimum_)
      throw std::runtime_error("Invalid MID360 scan parameters");
    frame_ = sdf->Get<std::string>("frameName");
    int argc = 0;
    char** argv = nullptr;
    if (!ros::isInitialized()) ros::init(argc, argv, "fuel_mid360", ros::init_options::NoSigintHandler);
    node_.reset(new ros::NodeHandle);
    publisher_ = node_->advertise<sensor_msgs::PointCloud2>(sdf->Get<std::string>("ros_topic"), 2);
    RayPlugin::Load(parent, sdf);
    // The sensor itself has identity pose in the mounted link. This keeps ray
    // coordinates identical to the published cloud frame, without a second tilt.
    auto collision = world->Physics()->CreateCollision("multiray", parent->ParentName());
    collision->SetName("fuel_mid360_rays");
    collision->SetRelativePose(parent->Pose());
    collision->SetInitialRelativePose(parent->Pose());
    rays_.reset(new physics::LivoxOdeMultiRayShape(collision));
    collision->SetShape(rays_);
    rays_->Load(sdf);
    rays_->Init();
    for (int i = 0; i < samples_; i += stride_)
      rays_->AddRay(ignition::math::Vector3d::Zero, maximum_ * directions_[i % directions_.size()]);
    ROS_INFO("MID360: %zu CSV directions, %zu rays/scan; hits only, frame=%s",
             directions_.size(), rays_->RayShapes().size(), frame_.c_str());
  }

 protected:
  void OnNewLaserScans() override {
    if (!rays_) return;
    const auto& rays = rays_->RayShapes();
    size_t ray = 0;
    for (int i = 0; i < samples_; i += stride_, ++ray) {
      const auto& direction = directions_[(cursor_ + i) % directions_.size()];
      rays[ray]->SetPoints(ignition::math::Vector3d::Zero, maximum_ * direction);
    }
    rays_->Update();
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(rays.size());
    ray = 0;
    for (int i = 0; i < samples_; i += stride_, ++ray) {
      const auto& direction = directions_[(cursor_ + i) % directions_.size()];
      const double elevation = std::asin(direction.Z());
      if (elevation < min_elevation_ || elevation > max_elevation_) continue;
      const double range = rays_->GetRange(ray);
      // Never encode a miss as a max-range endpoint or as a zero-valued hit.
      if (!std::isfinite(range) || range <= minimum_ || range >= maximum_ - 1e-6) continue;
      const auto point = range * direction;
      cloud.emplace_back(point.X(), point.Y(), point.Z());
    }
    cursor_ = (cursor_ + samples_) % directions_.size();
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    const auto stamp = world->SimTime();
    msg.header.stamp = ros::Time(stamp.sec, stamp.nsec);
    msg.header.frame_id = frame_;
    publisher_.publish(msg);
  }

 private:
  std::unique_ptr<ros::NodeHandle> node_;
  ros::Publisher publisher_;
  boost::shared_ptr<physics::LivoxOdeMultiRayShape> rays_;
  std::vector<ignition::math::Vector3d> directions_;
  std::string frame_;
  size_t cursor_{0};
  int samples_{0}, stride_{1};
  double minimum_{0.4}, maximum_{40.0}, min_elevation_{0}, max_elevation_{0};
};
GZ_REGISTER_SENSOR_PLUGIN(FuelMid360Plugin)
}  // namespace gazebo
