#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace
{
Eigen::Isometry3d tfToEigen(const geometry_msgs::msg::Transform & tf)
{
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.translation() = Eigen::Vector3d(tf.translation.x, tf.translation.y, tf.translation.z);
  Eigen::Quaterniond q(tf.rotation.w, tf.rotation.x, tf.rotation.y, tf.rotation.z);
  iso.linear() = q.normalized().toRotationMatrix();
  return iso;
}

geometry_msgs::msg::Transform eigenToTf(const Eigen::Isometry3d & iso)
{
  geometry_msgs::msg::Transform tf;
  tf.translation.x = iso.translation().x();
  tf.translation.y = iso.translation().y();
  tf.translation.z = iso.translation().z();
  Eigen::Quaterniond q(iso.linear());
  q.normalize();
  tf.rotation.x = q.x();
  tf.rotation.y = q.y();
  tf.rotation.z = q.z();
  tf.rotation.w = q.w();
  return tf;
}

Eigen::Isometry3d projectPlanar(const Eigen::Isometry3d & pose)
{
  const Eigen::Matrix3d R = pose.linear();
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = Eigen::Vector3d(pose.translation().x(), pose.translation().y(), 0.0);
  out.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return out;
}
}  // namespace

class Pcl3dLocalizer : public rclcpp::Node
{
public:
  Pcl3dLocalizer()
  : Node("pcl_3d_localizer"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    this->declare_parameter<std::string>(
      "pcd_path", "/home/jetson/rama_nav_ws/src/rama_navigation/maps/ramabot_fastlio_3d.pcd");
    this->declare_parameter<std::string>("map_frame", "map");
    this->declare_parameter<std::string>("odom_frame", "odom");
    this->declare_parameter<std::string>("base_frame", "base_footprint");
    this->declare_parameter<double>("floor_z_offset", 0.0);
    this->declare_parameter<double>("obs_z_min", 0.22);
    this->declare_parameter<double>("obs_z_max", 1.40);
    this->declare_parameter<double>("map_voxel_leaf", 0.15);
    this->declare_parameter<double>("scan_voxel_leaf", 0.15);
    this->declare_parameter<double>("icp_max_corr_dist", 0.60);
    this->declare_parameter<double>("icp_max_fitness", 0.20);
    this->declare_parameter<double>("init_x", 0.0);
    this->declare_parameter<double>("init_y", 0.0);
    this->declare_parameter<double>("init_yaw", 0.0);

    pcd_path_ = this->get_parameter("pcd_path").as_string();
    map_frame_ = this->get_parameter("map_frame").as_string();
    odom_frame_ = this->get_parameter("odom_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    floor_z_offset_ = this->get_parameter("floor_z_offset").as_double();
    obs_z_min_ = this->get_parameter("obs_z_min").as_double();
    obs_z_max_ = this->get_parameter("obs_z_max").as_double();
    map_voxel_leaf_ = static_cast<float>(this->get_parameter("map_voxel_leaf").as_double());
    scan_voxel_leaf_ = static_cast<float>(this->get_parameter("scan_voxel_leaf").as_double());
    icp_max_corr_dist_ = this->get_parameter("icp_max_corr_dist").as_double();
    icp_max_fitness_ = this->get_parameter("icp_max_fitness").as_double();

    const double init_x = this->get_parameter("init_x").as_double();
    const double init_y = this->get_parameter("init_y").as_double();
    const double init_yaw = this->get_parameter("init_yaw").as_double();
    T_map_odom_ = Eigen::Isometry3d::Identity();
    T_map_odom_.translation() = Eigen::Vector3d(init_x, init_y, 0.0);
    T_map_odom_.linear() = Eigen::AngleAxisd(init_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    if (!loadAndPrepareMap()) {
      RCLCPP_FATAL(this->get_logger(), "Gagal memuat peta 3D dari: %s", pcd_path_.c_str());
      throw std::runtime_error("PCD load failure");
    }

    // Inisialisasi ICP sekali di awal agar KD-Tree target tidak dibangun ulang tiap frame
    icp_.setInputTarget(map_icp_cloud_);
    icp_.setMaxCorrespondenceDistance(icp_max_corr_dist_);
    icp_.setMaximumIterations(18);
    icp_.setTransformationEpsilon(1e-4);
    icp_.setEuclideanFitnessEpsilon(1e-3);

    tf_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    icp_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_3d_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/map_3d", latched_qos);
    map_obs_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/map_3d_obstacles", latched_qos);
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose", 10);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = icp_cb_group_;
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/unilidar/cloud_filtered", rclcpp::QoS(1).best_effort(),
      std::bind(&Pcl3dLocalizer::cloudCb, this, std::placeholders::_1), sub_opts);

    init_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&Pcl3dLocalizer::initialPoseCb, this, std::placeholders::_1));

    tf_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&Pcl3dLocalizer::broadcastTf, this),
      tf_cb_group_);
    obs_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&Pcl3dLocalizer::publishStaticObstacles, this),
      tf_cb_group_);

    last_icp_time_ = this->now();
    publishFullMap3d();
    publishStaticObstacles();
  }

private:
  bool loadAndPrepareMap()
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path_, *raw_cloud) < 0 || raw_cloud->empty()) {
      return false;
    }

    if (std::abs(floor_z_offset_) > 1e-4) {
      for (auto & pt : raw_cloud->points) {
        pt.z += static_cast<float>(floor_z_offset_);
      }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr vis_clipped(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass_vis;
    pass_vis.setInputCloud(raw_cloud);
    pass_vis.setFilterFieldName("z");
    pass_vis.setFilterLimits(-0.05f, 2.50f);
    pass_vis.filter(*vis_clipped);

    map_vis_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg_vis;
    vg_vis.setInputCloud(vis_clipped);
    vg_vis.setLeafSize(0.12f, 0.12f, 0.12f);
    vg_vis.filter(*map_vis_cloud_);

    pcl::PointCloud<pcl::PointXYZ>::Ptr obs_clipped(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass_obs;
    pass_obs.setInputCloud(raw_cloud);
    pass_obs.setFilterFieldName("z");
    pass_obs.setFilterLimits(static_cast<float>(obs_z_min_), static_cast<float>(obs_z_max_));
    pass_obs.filter(*obs_clipped);

    map_icp_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg_icp;
    vg_icp.setInputCloud(obs_clipped);
    vg_icp.setLeafSize(map_voxel_leaf_, map_voxel_leaf_, map_voxel_leaf_);
    vg_icp.filter(*map_icp_cloud_);

    RCLCPP_INFO(
      this->get_logger(),
      "Peta 3D siap: mentah=%zu | vis_3d=%zu | icp_obs_3d=%zu titik (Z_offset=+%.3f m)",
      raw_cloud->size(), map_vis_cloud_->size(), map_icp_cloud_->size(), floor_z_offset_);
    return !map_icp_cloud_->empty();
  }

  void publishFullMap3d()
  {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*map_vis_cloud_, msg);
    msg.header.frame_id = map_frame_;
    msg.header.stamp = this->now();
    map_3d_pub_->publish(msg);
  }

  void publishStaticObstacles()
  {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*map_icp_cloud_, msg);
    msg.header.frame_id = map_frame_;
    msg.header.stamp = this->now();
    map_obs_pub_->publish(msg);
  }

  void initialPoseCb(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    Eigen::Isometry3d T_map_base = Eigen::Isometry3d::Identity();
    T_map_base.translation() = Eigen::Vector3d(
      msg->pose.pose.position.x, msg->pose.pose.position.y, 0.0);
    Eigen::Quaterniond q(
      msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    T_map_base.linear() = q.normalized().toRotationMatrix();
    T_map_base = projectPlanar(T_map_base);

    try {
      const auto tf_odom_base = tf_buffer_.lookupTransform(
        odom_frame_, base_frame_, tf2::TimePointZero);
      const Eigen::Isometry3d T_odom_base = tfToEigen(tf_odom_base.transform);
      std::lock_guard<std::mutex> lock(tf_mutex_);
      T_map_odom_ = T_map_base * T_odom_base.inverse();
      RCLCPP_INFO(
        this->get_logger(), "Pose awal 3D disetel ke (x=%.2f, y=%.2f)",
        T_map_base.translation().x(), T_map_base.translation().y());
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "Menunggu TF odom->base saat initialpose: %s", ex.what());
    }
  }

  void cloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const auto now_t = this->now();
    if ((now_t - last_icp_time_).seconds() < 0.20) {
      return;
    }
    if (msg->width * msg->height < 30) {
      return;
    }

    if (!has_sensor_tf_) {
      try {
        const auto tf_base_sensor = tf_buffer_.lookupTransform(
          base_frame_, msg->header.frame_id, tf2::TimePointZero);
        T_base_sensor_ = tfToEigen(tf_base_sensor.transform).cast<float>();
        has_sensor_tf_ = true;
      } catch (const tf2::TransformException &) {
        return;
      }
    }

    Eigen::Isometry3d T_odom_base;
    try {
      const auto tf_odom_base = tf_buffer_.lookupTransform(
        odom_frame_, base_frame_, tf2::TimePointZero);
      T_odom_base = tfToEigen(tf_odom_base.transform);
    } catch (const tf2::TransformException &) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_scan(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *raw_scan);

    pcl::PointCloud<pcl::PointXYZ>::Ptr base_scan(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*raw_scan, *base_scan, T_base_sensor_);

    pcl::PointCloud<pcl::PointXYZ>::Ptr down_scan(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(base_scan);
    vg.setLeafSize(scan_voxel_leaf_, scan_voxel_leaf_, scan_voxel_leaf_);
    vg.filter(*down_scan);

    if (down_scan->size() < 25) {
      return;
    }

    Eigen::Isometry3d T_map_odom_curr;
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      T_map_odom_curr = T_map_odom_;
    }

    const Eigen::Isometry3d T_map_base_guess = T_map_odom_curr * T_odom_base;

    icp_.setInputSource(down_scan);
    pcl::PointCloud<pcl::PointXYZ> aligned;
    icp_.align(aligned, T_map_base_guess.matrix().cast<float>());
    last_icp_time_ = this->now();

    if (icp_.hasConverged() && icp_.getFitnessScore() <= icp_max_fitness_) {
      Eigen::Isometry3d T_map_base_est(icp_.getFinalTransformation().cast<double>());
      T_map_base_est = projectPlanar(T_map_base_est);

      std::lock_guard<std::mutex> lock(tf_mutex_);
      T_map_odom_ = T_map_base_est * T_odom_base.inverse();

      geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
      pose_msg.header.stamp = msg->header.stamp;
      pose_msg.header.frame_id = map_frame_;
      const auto tf_pose = eigenToTf(T_map_base_est);
      pose_msg.pose.pose.position.x = tf_pose.translation.x;
      pose_msg.pose.pose.position.y = tf_pose.translation.y;
      pose_msg.pose.pose.position.z = 0.0;
      pose_msg.pose.pose.orientation = tf_pose.rotation;
      pose_pub_->publish(pose_msg);
    }
  }

  void broadcastTf()
  {
    Eigen::Isometry3d T_copy;
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      T_copy = T_map_odom_;
    }
    geometry_msgs::msg::TransformStamped ts;
    ts.header.stamp = this->now() + rclcpp::Duration::from_seconds(0.05);
    ts.header.frame_id = map_frame_;
    ts.child_frame_id = odom_frame_;
    ts.transform = eigenToTf(T_copy);
    tf_broadcaster_->sendTransform(ts);
  }

  std::string pcd_path_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  double floor_z_offset_{0.0};
  double obs_z_min_{0.22};
  double obs_z_max_{1.40};
  float map_voxel_leaf_{0.15f};
  float scan_voxel_leaf_{0.15f};
  double icp_max_corr_dist_{0.60};
  double icp_max_fitness_{0.20};

  pcl::PointCloud<pcl::PointXYZ>::Ptr map_vis_cloud_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr map_icp_cloud_;
  pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::CallbackGroup::SharedPtr tf_cb_group_;
  rclcpp::CallbackGroup::SharedPtr icp_cb_group_;
  rclcpp::Time last_icp_time_;

  std::mutex tf_mutex_;
  Eigen::Isometry3d T_map_odom_{Eigen::Isometry3d::Identity()};
  Eigen::Affine3f T_base_sensor_{Eigen::Affine3f::Identity()};
  bool has_sensor_tf_{false};

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_3d_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_obs_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr obs_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Pcl3dLocalizer>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
