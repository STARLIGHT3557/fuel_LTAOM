#include <gtest/gtest.h>
#include <ros/ros.h>
#include <active_perception/frontier_finder.h>
#include <active_perception/perception_utils.h>
#include <plan_env/edt_environment.h>
#include <plan_env/sdf_map.h>

using namespace fast_planner;

class FrontierBoundaryTest : public testing::Test {
protected:
  ros::NodeHandle nh_{"~"};
  SDFMap::Ptr map_;
  std::unique_ptr<FrontierFinder> finder_;

  void SetUp() override {
    nh_.setParam("sdf_map/resolution", 0.2);
    nh_.setParam("sdf_map/map_size_x", 4.0);
    nh_.setParam("sdf_map/map_size_y", 4.0);
    nh_.setParam("sdf_map/map_size_z", 4.0);
    nh_.setParam("sdf_map/ground_height", 0.0);
    nh_.setParam("sdf_map/obstacles_inflation", 0.0);
    nh_.setParam("sdf_map/max_ray_length", 5.0);
    nh_.setParam("sdf_map/box_min_x", -1.0);
    nh_.setParam("sdf_map/box_max_x", 1.0);
    nh_.setParam("sdf_map/box_min_y", -1.0);
    nh_.setParam("sdf_map/box_max_y", 1.0);
    nh_.setParam("sdf_map/box_min_z", 1.0);
    nh_.setParam("sdf_map/box_max_z", 3.0);
    nh_.setParam("frontier/cluster_min", 0);
    nh_.setParam("frontier/cluster_size_xy", 2.0);
    nh_.setParam("frontier/cluster_size_z", 10.0);
    nh_.setParam("frontier/min_candidate_dist", 0.2);
    nh_.setParam("frontier/min_candidate_clearance", 0.2);
    nh_.setParam("frontier/candidate_rmin", 0.4);
    nh_.setParam("frontier/candidate_rmax", 0.8);
    nh_.setParam("frontier/candidate_rnum", 2);
    nh_.setParam("frontier/candidate_dphi", 0.5);
    nh_.setParam("frontier/down_sample", 1);
    nh_.setParam("frontier/min_visib_num", 0);
    nh_.setParam("frontier/min_view_finish_fraction", 0.2);
    nh_.setParam("perception_utils/lidar_360", true);
    nh_.setParam("perception_utils/max_dist", 5.0);
    map_ = std::make_shared<SDFMap>();
    map_->initMap(nh_);
    auto env = std::make_shared<EDTEnvironment>();
    env->setMap(map_);
    finder_.reset(new FrontierFinder(env, nh_));
  }

  // Synthetic parallel rays clear complete voxel columns inside the box.
  // Endpoints lie outside the box; unscanned exterior voxels remain unknown.
  void scan(double sensor_x) {
    for (int y = 0; y < 10; ++y)
      for (int z = 0; z < 10; ++z) {
        const double py = -0.9 + 0.2 * y, pz = 1.1 + 0.2 * z;
        pcl::PointCloud<pcl::PointXYZ> cloud;
        cloud.push_back(pcl::PointXYZ(-1.3, py, pz));
        map_->inputPointCloud(cloud, 1, Eigen::Vector3d(sensor_x, py, pz));
      }
  }

  std::vector<std::vector<Eigen::Vector3d>> frontiers() {
    finder_->searchFrontiers();
    finder_->computeFrontiersToVisit();
    std::vector<std::vector<Eigen::Vector3d>> active, dormant;
    finder_->getFrontiers(active);
    finder_->getDormantFrontiers(dormant);
    active.insert(active.end(), dormant.begin(), dormant.end());
    return active;
  }
};

TEST_F(FrontierBoundaryTest, ObservedBoxDoesNotExploreUnknownExterior) {
  scan(1.3);
  for (int x = 0; x < 10; ++x)
    for (int y = 0; y < 10; ++y)
      for (int z = 0; z < 10; ++z)
        ASSERT_EQ(SDFMap::FREE, map_->getOccupancy(
            Eigen::Vector3d(-0.9 + 0.2*x, -0.9 + 0.2*y, 1.1 + 0.2*z)));
  ASSERT_EQ(SDFMap::UNKNOWN, map_->getOccupancy(Eigen::Vector3d(0.1, 1.1, 2.1)));
  EXPECT_TRUE(frontiers().empty());
}

TEST_F(FrontierBoundaryTest, InteriorUnknownIsExploredThenRemovedWhenObserved) {
  scan(0.3);
  ASSERT_EQ(SDFMap::UNKNOWN, map_->getOccupancy(Eigen::Vector3d(0.7, 0.1, 2.1)));
  const auto remaining = frontiers();
  ASSERT_FALSE(remaining.empty());
  for (const auto& cluster : remaining)
    for (const auto& point : cluster)
      EXPECT_TRUE(map_->isInBox(point));
  scan(1.3);
  EXPECT_TRUE(frontiers().empty());
}

TEST_F(FrontierBoundaryTest, MaxRangeRayClearsSpaceWithoutCreatingObstacle) {
  nh_.setParam("sdf_map/max_ray_length", 1.0);
  auto map = std::make_shared<SDFMap>();
  map->initMap(nh_);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.push_back(pcl::PointXYZ(40.1, 0.1, 2.1));
  map->inputPointCloud(cloud, 1, Eigen::Vector3d(0.1, 0.1, 2.1));
  EXPECT_EQ(SDFMap::FREE, map->getOccupancy(Eigen::Vector3d(0.7, 0.1, 2.1)));
  EXPECT_EQ(SDFMap::FREE, map->getOccupancy(Eigen::Vector3d(1.1, 0.1, 2.1)));
  EXPECT_EQ(SDFMap::UNKNOWN, map->getOccupancy(Eigen::Vector3d(1.5, 0.1, 2.1)));
}

TEST_F(FrontierBoundaryTest, OccupiedVoxelNeedsRepeatedFreeRaysToClear) {
  const Eigen::Vector3d wall(0.9, 0.1, 1.5);
  pcl::PointCloud<pcl::PointXYZ> hit;
  hit.push_back(pcl::PointXYZ(0.9f, 0.1f, 1.5f));
  pcl::PointCloud<pcl::PointXYZ> beyond;
  beyond.push_back(pcl::PointXYZ(0.1f, 0.1f, 1.5f));

  nh_.setParam("sdf_map/p_hit", 0.65);
  nh_.setParam("sdf_map/p_miss", 0.35);
  nh_.setParam("sdf_map/p_occ", 0.80);
  nh_.setParam("sdf_map/p_max", 0.90);
  nh_.setParam("sdf_map/clear_miss_threshold", 3);
  auto map = std::make_shared<SDFMap>();
  map->initMap(nh_);
  map->inputPointCloud(hit, 1, Eigen::Vector3d(0.1, 0.1, 1.5));
  ASSERT_EQ(SDFMap::OCCUPIED, map->getOccupancy(wall));
  // Individual free rays from the opposite side must not carve the wall.
  for (int i = 0; i < 2; ++i) {
    map->inputPointCloud(beyond, 1, Eigen::Vector3d(1.7, 0.1, 1.5));
    EXPECT_EQ(SDFMap::OCCUPIED, map->getOccupancy(wall));
  }
  // The third consecutive free ray opens the gate and applies one original
  // log-odds decrement; with p_hit=0.65/p_miss=0.35 one more miss is needed
  // to fall below the occupancy threshold.
  map->inputPointCloud(beyond, 1, Eigen::Vector3d(1.7, 0.1, 1.5));
  EXPECT_EQ(SDFMap::OCCUPIED, map->getOccupancy(wall));
  map->inputPointCloud(beyond, 1, Eigen::Vector3d(1.7, 0.1, 1.5));
  EXPECT_EQ(SDFMap::FREE, map->getOccupancy(wall));
  nh_.setParam("sdf_map/clear_miss_threshold", 1);
  nh_.setParam("sdf_map/p_hit", 0.70);
  nh_.setParam("sdf_map/p_miss", 0.35);
  nh_.setParam("sdf_map/p_occ", 0.80);
  nh_.setParam("sdf_map/p_max", 0.97);
}

TEST_F(FrontierBoundaryTest, HitResetsFreeRayStreakOnOccupiedVoxel) {
  const Eigen::Vector3d wall(0.9, 0.1, 1.5);
  pcl::PointCloud<pcl::PointXYZ> hit;
  hit.push_back(pcl::PointXYZ(0.9f, 0.1f, 1.5f));
  pcl::PointCloud<pcl::PointXYZ> beyond;
  beyond.push_back(pcl::PointXYZ(0.1f, 0.1f, 1.5f));

  nh_.setParam("sdf_map/p_hit", 0.65);
  nh_.setParam("sdf_map/p_miss", 0.35);
  nh_.setParam("sdf_map/p_occ", 0.80);
  nh_.setParam("sdf_map/p_max", 0.90);
  nh_.setParam("sdf_map/clear_miss_threshold", 2);
  auto map = std::make_shared<SDFMap>();
  map->initMap(nh_);
  map->inputPointCloud(hit, 1, Eigen::Vector3d(0.1, 0.1, 1.5));
  ASSERT_EQ(SDFMap::OCCUPIED, map->getOccupancy(wall));
  map->inputPointCloud(beyond, 1, Eigen::Vector3d(1.7, 0.1, 1.5));
  map->inputPointCloud(hit, 1, Eigen::Vector3d(0.1, 0.1, 1.5));
  map->inputPointCloud(beyond, 1, Eigen::Vector3d(1.7, 0.1, 1.5));
  EXPECT_EQ(SDFMap::OCCUPIED, map->getOccupancy(wall));
  nh_.setParam("sdf_map/clear_miss_threshold", 1);
  nh_.setParam("sdf_map/p_hit", 0.70);
  nh_.setParam("sdf_map/p_miss", 0.35);
  nh_.setParam("sdf_map/p_occ", 0.80);
  nh_.setParam("sdf_map/p_max", 0.97);
}

TEST_F(FrontierBoundaryTest, FrameUnknownGateSkipsOnlyKnownRegion) {
  const Eigen::Vector3d sensor(0.1, 0.1, 1.5);
  const Eigen::Vector3d wall(0.9, 0.1, 1.5);
  pcl::PointCloud<pcl::PointXYZ> hit;
  hit.push_back(pcl::PointXYZ(0.9f, 0.1f, 1.5f));
  pcl::PointCloud<pcl::PointXYZ> unseen;
  unseen.push_back(pcl::PointXYZ(0.9f, 0.9f, 1.5f));

  EXPECT_TRUE(map_->frameHasUnknown(hit, 1, sensor));
  EXPECT_TRUE(map_->frameHasUnknown(unseen, 1, sensor));

  map_->inputPointCloud(hit, 1, sensor);
  EXPECT_FALSE(map_->frameHasUnknown(hit, 1, sensor));
  EXPECT_TRUE(map_->frameHasUnknown(unseen, 1, sensor));

  // A known endpoint whose ray passes through unknown space must still map.
  auto partial = std::make_shared<SDFMap>();
  partial->initMap(nh_);
  partial->inputPointCloud(hit, 1, Eigen::Vector3d(0.7, 0.1, 1.5));
  EXPECT_FALSE(partial->frameHasUnknown(hit, 1, Eigen::Vector3d(0.7, 0.1, 1.5)));
  EXPECT_TRUE(partial->frameHasUnknown(hit, 1, Eigen::Vector3d(-1.5, 0.1, 1.5)));
}

TEST_F(FrontierBoundaryTest, VisibilityUsesMountedSensorInsteadOfBodyCenter) {
  nh_.setParam("perception_utils/lidar_x", 0.1471448904);
  nh_.setParam("perception_utils/lidar_z", 0.2769686356);
  nh_.setParam("perception_utils/lidar_pitch", 0.0);
  PerceptionUtils sensor(nh_);
  const Eigen::Vector3d body(0, 0, 1.5);
  sensor.setPose(body, M_PI_2);
  EXPECT_NEAR(sensor.getSensorPosition().x(), 0.0, 1e-6);
  EXPECT_NEAR(sensor.getSensorPosition().y(), 0.1471448904, 1e-6);
  EXPECT_NEAR(sensor.getSensorPosition().z(), 1.7769686356, 1e-6);
  // Body-level cells can be below the actual LiDAR's -7 degree lower FOV.
  EXPECT_FALSE(sensor.insideFOV(Eigen::Vector3d(0, 1, 1.5)));
  EXPECT_TRUE(sensor.insideFOV(Eigen::Vector3d(0, 1, 1.9)));
}

TEST_F(FrontierBoundaryTest, VisibilityUsesFullMountRotation) {
  nh_.setParam("perception_utils/lidar_roll", 0.4);
  nh_.setParam("perception_utils/lidar_pitch", 0.3);
  nh_.setParam("perception_utils/lidar_yaw", -0.5);
  nh_.setParam("perception_utils/lidar_min_elevation", -0.1);
  nh_.setParam("perception_utils/lidar_max_elevation", 0.2);
  PerceptionUtils sensor(nh_);
  sensor.setPose(Eigen::Vector3d(0, 0, 1), 0.6);
  const Eigen::Matrix3d rotation =
      (Eigen::AngleAxisd(0.6 - 0.5, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX())).toRotationMatrix();
  EXPECT_TRUE(sensor.insideFOV(sensor.getSensorPosition() + rotation * Eigen::Vector3d(1, 0, 0)));
  EXPECT_FALSE(sensor.insideFOV(sensor.getSensorPosition() + rotation * Eigen::Vector3d(1, 0, 1)));
}

TEST_F(FrontierBoundaryTest, VisibilityFollowsCameraViewCrop) {
  // Earlier tests leave mount parameters on the server; use a level mount.
  for (const char* name : {"lidar_x", "lidar_y", "lidar_z", "lidar_roll", "lidar_pitch", "lidar_yaw"})
    nh_.setParam(std::string("perception_utils/") + name, 0.0);
  nh_.setParam("perception_utils/lidar_min_elevation", -0.5);
  nh_.setParam("perception_utils/lidar_max_elevation", 0.9);
  nh_.setParam("view_crop/enabled", true);
  nh_.setParam("view_crop/horizontal_fov_deg", 80.0);
  PerceptionUtils sensor(nh_);
  nh_.deleteParam("view_crop");
  const Eigen::Vector3d body(0, 0, 1.5);
  sensor.setPose(body, M_PI_2);  // Nose toward +y.
  EXPECT_TRUE(sensor.insideFOV(body + Eigen::Vector3d(0.5, 2, 0)));    // 14 deg off the nose
  EXPECT_FALSE(sensor.insideFOV(body + Eigen::Vector3d(-2, 0.5, 0)));  // left side
  EXPECT_FALSE(sensor.insideFOV(body + Eigen::Vector3d(0, -2, 0)));    // behind
  // Elevation is not cropped: only the LiDAR's own -0.5..0.9 rad applies.
  EXPECT_TRUE(sensor.insideFOV(body + Eigen::Vector3d(0, 2, 1)));      // 27 deg up
  EXPECT_FALSE(sensor.insideFOV(body + Eigen::Vector3d(0, 1, 2)));     // 63 deg up
}

TEST_F(FrontierBoundaryTest, NegativeHeightRaysClearFreeSpaceAfterClipping) {
  nh_.setParam("sdf_map/ground_height", -4.0);
  nh_.setParam("sdf_map/box_min_z", -4.0);
  nh_.setParam("sdf_map/box_max_z", 0.0);
  nh_.setParam("sdf_map/max_ray_length", 1.0);
  // Exercise both clipping branches: an in-map distant return and an out-of-map return.
  for (float end_x : {1.5f, 5.0f}) {
    auto map = std::make_shared<SDFMap>();
    map->initMap(nh_);
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.push_back(pcl::PointXYZ(end_x, 0.1f, -1.9f));
    map->inputPointCloud(cloud, 1, Eigen::Vector3d(0.1, 0.1, -1.9));
    EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(0.7, 0.1, -1.9)), SDFMap::FREE);
    EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(1.1, 0.1, -1.9)), SDFMap::FREE);
    EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(1.5, 0.1, -1.9)), SDFMap::UNKNOWN);
  }

  auto map = std::make_shared<SDFMap>();
  map->initMap(nh_);
  pcl::PointCloud<pcl::PointXYZ> near_return;
  near_return.push_back(pcl::PointXYZ(0.5f, 0.1f, -1.9f));
  map->inputPointCloud(near_return, 1, Eigen::Vector3d(0.1, 0.1, -1.9));
  EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(0.5, 0.1, -1.9)), SDFMap::OCCUPIED);

  pcl::PointCloud<pcl::PointXYZ> below_map;
  below_map.push_back(pcl::PointXYZ(0.1f, 0.1f, -6.0f));
  map->inputPointCloud(below_map, 1, Eigen::Vector3d(0.1, 0.1, -3.5));
  EXPECT_EQ(map->getOccupancy(Eigen::Vector3d(0.1, 0.1, -3.9)), SDFMap::FREE);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "fuel_frontier_boundary");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
