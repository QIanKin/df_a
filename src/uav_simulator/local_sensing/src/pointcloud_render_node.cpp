#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Image.h>
#include <geometry_msgs/PoseStamped.h>
#include <sstream>
#include <stdexcept>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <pcl/search/impl/kdtree.hpp>
#include <vector>
#include <plan_manage/panoramic_ray_grid.hpp>

using namespace std;
using namespace Eigen;

ros::Publisher pub_cloud;
ros::Publisher pub_depth;
ros::Publisher pub_camera_pose;
ros::Publisher pub_ray_cloud;
ros::Publisher pub_first_return_cloud;

sensor_msgs::PointCloud2 local_map_pcl;
sensor_msgs::PointCloud2 local_depth_pcl;

ros::Subscriber odom_sub;
ros::Subscriber global_map_sub, local_map_sub;

ros::Timer local_sensing_timer;

bool has_global_map(false);
bool has_local_map(false);
bool has_odom(false);

nav_msgs::Odometry _odom;

double sensing_horizon, sensing_rate, estimation_rate;
int camera_width = 640, camera_height = 480;
double camera_fx = 387.229248046875, camera_fy = 387.229248046875;
double camera_cx = 321.04638671875, camera_cy = 243.44969177246094;
double depth_surface_radius = 0.07;
bool mapless_pointcloud_mode = false;
int ray_pixel_stride = 4;
double panoramic_horizontal_fov_deg = 0.0;
double panoramic_vertical_fov_deg = diff_planner::PanoramicRayGrid::nominal_vertical_deg;

ros::Time last_odom_stamp = ros::TIME_MAX;

void rcvOdometryCallbck(const nav_msgs::Odometry& odom) {
  /*if(!has_global_map)
    return;*/
  has_odom = true;
  _odom = odom;
}

pcl::PointCloud<pcl::PointXYZ> _cloud_all_map, _local_map;
pcl::VoxelGrid<pcl::PointXYZ> _voxel_sampler;
sensor_msgs::PointCloud2 _local_map_pcd;

pcl::search::KdTree<pcl::PointXYZ> _kdtreeLocalMap;
vector<int> _pointIdxRadiusSearch;
vector<float> _pointRadiusSquaredDistance;

void rcvGlobalPointCloudCallBack(
    const sensor_msgs::PointCloud2& pointcloud_map) {
  if (has_global_map) return;

  ROS_WARN("Global Pointcloud received..");

  pcl::PointCloud<pcl::PointXYZ> cloud_input;
  pcl::fromROSMsg(pointcloud_map, cloud_input);

  // This is simulator-only sensor rendering input. Keep the original scene
  // cloud; the planner never receives or queries this global cloud directly.
  _cloud_all_map.swap(cloud_input);

  _kdtreeLocalMap.setInputCloud(_cloud_all_map.makeShared());

  has_global_map = true;
}


void publishPanoramicCloud(const Eigen::Vector3d &position, const Eigen::Quaterniond &orientation,
                           bool record_first_returns)
{
  const int stride = std::max(1, ray_pixel_stride);
  const diff_planner::PanoramicRayGrid grid(panoramic_horizontal_fov_deg,
      (camera_width + stride - 1) / stride, (camera_height + stride - 1) / stride, panoramic_vertical_fov_deg);
  const auto count = static_cast<std::size_t>(grid.width) * grid.height;
  static const auto directions = [&]() {
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> beams;
    beams.reserve(count);
    for (int y = 0; y < grid.height; ++y)
      for (int x = 0; x < grid.width; ++x)
        beams.push_back(grid.direction(x, y));
    return beams;
  }();

  const Eigen::Quaterniond world_to_camera = orientation.conjugate();
  std::vector<double> depths(count, sensing_horizon);
  std::vector<bool> hit(count, false);
  const double radius_squared = depth_surface_radius * depth_surface_radius;
  for (const auto &p : _cloud_all_map.points)
  {
    const Eigen::Vector3d point = world_to_camera * (Eigen::Vector3d(p.x, p.y, p.z) - position);
    const double distance = point.norm();
    if (!point.allFinite() || distance <= 1e-8 || distance > sensing_horizon + depth_surface_radius)
      continue;
    const Eigen::Vector2d pixel = grid.project(point);
    const double footprint = std::asin(std::min(1.0, depth_surface_radius / distance));
    const double elevation = std::abs(std::atan2(point.y(), std::hypot(point.x(), point.z())));
    const double min_cos = std::max(0.1, std::cos(std::min(1.56, elevation + footprint)));
    const int dx = distance > depth_surface_radius
        ? static_cast<int>(std::ceil(footprint / (min_cos * grid.horizontal_step))) + 1 : grid.width * 4;
    const int dy = distance > depth_surface_radius
        ? static_cast<int>(std::ceil(footprint / grid.vertical_step)) + 1 : grid.height * 4;
    const int center_x = static_cast<int>(std::lround(pixel.x()));
    const int center_y = static_cast<int>(std::lround(pixel.y()));
    for (int y = std::max(0, center_y - dy); y <= std::min(grid.height - 1, center_y + dy); ++y)
    {
      for (int x = std::max(0, center_x - dx); x <= std::min(grid.width - 1, center_x + dx); ++x)
      {
        const auto index = static_cast<std::size_t>(y) * grid.width + x;
        const double along = directions[index].dot(point);
        const double discriminant = radius_squared - std::max(0.0, distance * distance - along * along);
        if (discriminant < 0.0)
          continue;
        const double radius_along_ray = std::sqrt(discriminant);
        if (along + radius_along_ray < 0.0)
          continue;
        const double nearest = std::max(0.01, along - radius_along_ray);
        if (nearest < depths[index])
        {
          depths[index] = nearest;
          hit[index] = true;
        }
      }
    }
  }

  pcl::PointCloud<pcl::PointXYZI> rays;
  rays.width = grid.width;
  rays.height = grid.height;
  rays.is_dense = true;
  rays.points.resize(count);
  pcl::PointCloud<pcl::PointXYZ> returns;
  returns.height = 1;
  returns.is_dense = true;
  for (std::size_t i = 0; i < count; ++i)
  {
    const Eigen::Vector3d point = position + orientation * (depths[i] * directions[i]);
    auto &ray = rays.points[i];
    ray.x = point.x();
    ray.y = point.y();
    ray.z = point.z();
    ray.intensity = hit[i] ? 1.0f : 0.0f;
    if (hit[i])
      returns.points.emplace_back(ray.x, ray.y, ray.z);
  }
  sensor_msgs::PointCloud2 ray_msg, returns_msg;
  pcl::toROSMsg(rays, ray_msg);
  returns.width = returns.points.size();
  pcl::toROSMsg(returns, returns_msg);
  ray_msg.header = returns_msg.header = _odom.header;
  pub_ray_cloud.publish(ray_msg);
  pub_cloud.publish(returns_msg);
  if (record_first_returns)
    pub_first_return_cloud.publish(returns_msg);
}

void renderSensedPoints(const ros::TimerEvent& event) {
  if (!has_global_map || !has_odom) return;

  Eigen::Quaterniond q;
  q.x() = _odom.pose.pose.orientation.x;
  q.y() = _odom.pose.pose.orientation.y;
  q.z() = _odom.pose.pose.orientation.z;
  q.w() = _odom.pose.pose.orientation.w;

  Eigen::Matrix3d rot;
  rot = q;
  Eigen::Vector3d yaw_vec = rot.col(0);

  _local_map.points.clear();
  pcl::PointXYZ searchPoint(_odom.pose.pose.position.x,
                            _odom.pose.pose.position.y,
                            _odom.pose.pose.position.z);
  _pointIdxRadiusSearch.clear();
  _pointRadiusSquaredDistance.clear();

  pcl::PointXYZ pt;
  if (_kdtreeLocalMap.radiusSearch(searchPoint, sensing_horizon,
                                   _pointIdxRadiusSearch,
                                   _pointRadiusSquaredDistance) > 0) {
    for (size_t i = 0; i < _pointIdxRadiusSearch.size(); ++i) {
      pt = _cloud_all_map.points[_pointIdxRadiusSearch[i]];

      // if ((fabs(pt.z - _odom.pose.pose.position.z) / (pt.x - _odom.pose.pose.position.x)) >
      //     tan(M_PI / 12.0))
      //   continue;
      if ((fabs(pt.z - _odom.pose.pose.position.z) / sensing_horizon) >
          tan(M_PI / 6.0))
        continue; 

      Vector3d pt_vec(pt.x - _odom.pose.pose.position.x,
                      pt.y - _odom.pose.pose.position.y,
                      pt.z - _odom.pose.pose.position.z);

      if (pt_vec.normalized().dot(yaw_vec) < 0) continue; 

      _local_map.points.push_back(pt);
    }
  }

  _local_map.width = _local_map.points.size();
  _local_map.height = 1;
  _local_map.is_dense = true;

  pcl::toROSMsg(_local_map, _local_map_pcd);
  _local_map_pcd.header.frame_id = _odom.header.frame_id;
  // The cloud is rendered using this odometry pose; preserve its source time.
  _local_map_pcd.header.stamp = _odom.header.stamp;

  // The original map-based planner keeps its ideal local point set. Mapless
  // mode publishes first-return points after the sensor raycast below.
  if (!mapless_pointcloud_mode)
    pub_cloud.publish(_local_map_pcd);
  // CPU equivalent of the CUDA camera outputs: a first-return z-buffer and
  // camera pose, synthesized from simulator truth solely as sensor messages.
  // Occupancy/map data is not published to or queried by the planner.
  Eigen::Quaterniond body_q(_odom.pose.pose.orientation.w,
                            _odom.pose.pose.orientation.x,
                            _odom.pose.pose.orientation.y,
                            _odom.pose.pose.orientation.z);
  if (!std::isfinite(body_q.norm()) || body_q.norm() < 1e-8)
    return;
  body_q.normalize();
  Eigen::Matrix3d camera_to_body;
  camera_to_body << 0.0, 0.0, 1.0,
                   -1.0, 0.0, 0.0,
                    0.0,-1.0, 0.0;
  const Eigen::Quaterniond camera_q(body_q.toRotationMatrix() * camera_to_body);
  const Eigen::Vector3d camera_position(_odom.pose.pose.position.x,
                                        _odom.pose.pose.position.y,
                                        _odom.pose.pose.position.z);
  geometry_msgs::PoseStamped pose_msg;
  pose_msg.header = _odom.header;
  pose_msg.pose.position.x = camera_position.x();
  pose_msg.pose.position.y = camera_position.y();
  pose_msg.pose.position.z = camera_position.z();
  pose_msg.pose.orientation.x = camera_q.x();
  pose_msg.pose.orientation.y = camera_q.y();
  pose_msg.pose.orientation.z = camera_q.z();
  pose_msg.pose.orientation.w = camera_q.w();
  pub_camera_pose.publish(pose_msg);

  if (camera_width <= 0 || camera_height <= 0 || camera_fx <= 0.0 || camera_fy <= 0.0)
    return;
  std::vector<float> depth_buffer(static_cast<size_t>(camera_width) * camera_height, 0.0f);
  const Eigen::Quaterniond world_to_camera = camera_q.conjugate();
  // Use the complete simulator truth cloud for the depth raster. The map query
  // remains confined to this sensor node; depth is the only message exposed
  // to the planner, and the optical-z range matches the simulated camera.
  for (const pcl::PointXYZ &world_point : _cloud_all_map.points)
  {
    const Eigen::Vector3d point_world(world_point.x, world_point.y, world_point.z);
    const Eigen::Vector3d point_camera = world_to_camera * (point_world - camera_position);
    if (!point_camera.allFinite() || point_camera.z() <= 0.05 || point_camera.z() > sensing_horizon)
      continue;
    const int u = static_cast<int>(std::lround(camera_fx * point_camera.x() / point_camera.z() + camera_cx));
    const int v = static_cast<int>(std::lround(camera_fy * point_camera.y() / point_camera.z() + camera_cy));
    const int local_radius = std::max(1, static_cast<int>(std::ceil(
        std::max(camera_fx, camera_fy) * depth_surface_radius / point_camera.z())));
    const int radius = std::min(local_radius, 64);
    for (int dv = -radius; dv <= radius; ++dv)
    {
      const int py = v + dv;
      if (py < 0 || py >= camera_height) continue;
      for (int du = -radius; du <= radius; ++du)
      {
        if (du * du + dv * dv > radius * radius) continue;
        const int px = u + du;
        if (px < 0 || px >= camera_width) continue;
        float &pixel = depth_buffer[static_cast<size_t>(py) * camera_width + px];
        if (pixel == 0.0f || point_camera.z() < pixel)
          pixel = static_cast<float>(point_camera.z());
      }
    }
  }
  const bool record_first_returns = pub_first_return_cloud.getNumSubscribers() > 0;
  if (mapless_pointcloud_mode && panoramic_horizontal_fov_deg > 0.0)
    publishPanoramicCloud(camera_position, camera_q, record_first_returns);
  else if (mapless_pointcloud_mode || record_first_returns)
  {
    // Publish an organized, downsampled ray cloud for the mapless verifier.
    // intensity=1 denotes a first hit; intensity=0 denotes a valid no-return
    // ray through sensing_horizon. The regular planner cloud contains hit
    // endpoints only, so max-range rays are not fed to the learned network.
    const int stride = std::max(1, ray_pixel_stride);
    const int ray_width = (camera_width + stride - 1) / stride;
    const int ray_height = (camera_height + stride - 1) / stride;
    pcl::PointCloud<pcl::PointXYZI> ray_cloud;
    ray_cloud.width = static_cast<uint32_t>(ray_width);
    ray_cloud.height = static_cast<uint32_t>(ray_height);
    ray_cloud.is_dense = true;
    ray_cloud.points.resize(static_cast<size_t>(ray_width) * ray_height);

    pcl::PointCloud<pcl::PointXYZ> first_return_cloud;
    first_return_cloud.height = 1;
    first_return_cloud.is_dense = true;
    first_return_cloud.points.reserve(ray_cloud.points.size());

    size_t ray_index = 0;
    for (int v = 0; v < camera_height; v += stride)
    {
      for (int u = 0; u < camera_width; u += stride, ++ray_index)
      {
        float z = depth_buffer[static_cast<size_t>(v) * camera_width + u];
        const bool has_hit = std::isfinite(z) && z > 0.05f && z <= sensing_horizon;
        if (!has_hit)
          z = static_cast<float>(sensing_horizon);

        const Eigen::Vector3d point_camera((u - camera_cx) * z / camera_fx,
                                           (v - camera_cy) * z / camera_fy,
                                           z);
        const Eigen::Vector3d point_world = camera_position + camera_q * point_camera;
        pcl::PointXYZI &ray = ray_cloud.points[ray_index];
        ray.x = static_cast<float>(point_world.x());
        ray.y = static_cast<float>(point_world.y());
        ray.z = static_cast<float>(point_world.z());
        ray.intensity = has_hit ? 1.0f : 0.0f;

        if (has_hit)
        {
          pcl::PointXYZ hit;
          hit.x = ray.x;
          hit.y = ray.y;
          hit.z = ray.z;
          first_return_cloud.points.push_back(hit);
        }
      }
    }

    sensor_msgs::PointCloud2 ray_msg;
    pcl::toROSMsg(ray_cloud, ray_msg);
    ray_msg.header = _odom.header;
    pub_ray_cloud.publish(ray_msg);

    first_return_cloud.width = static_cast<uint32_t>(first_return_cloud.points.size());
    sensor_msgs::PointCloud2 hits_msg;
    pcl::toROSMsg(first_return_cloud, hits_msg);
    hits_msg.header = _odom.header;
    if (mapless_pointcloud_mode)
      pub_cloud.publish(hits_msg);
    if (record_first_returns)
      pub_first_return_cloud.publish(hits_msg);
  }

  sensor_msgs::Image depth_msg;
  depth_msg.header = _odom.header;
  depth_msg.header.frame_id = "camera";
  depth_msg.height = static_cast<uint32_t>(camera_height);
  depth_msg.width = static_cast<uint32_t>(camera_width);
  depth_msg.encoding = "32FC1";
  depth_msg.is_bigendian = false;
  depth_msg.step = static_cast<uint32_t>(camera_width * sizeof(float));
  depth_msg.data.resize(static_cast<size_t>(depth_msg.step) * camera_height);
  std::memcpy(depth_msg.data.data(), depth_buffer.data(), depth_msg.data.size());
  pub_depth.publish(depth_msg);
}

void rcvLocalPointCloudCallBack(
    const sensor_msgs::PointCloud2& pointcloud_map) {
  // do nothing, fix later
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "pcl_render");
  ros::NodeHandle nh("~");

  nh.getParam("sensing_horizon", sensing_horizon);
  nh.getParam("sensing_rate", sensing_rate);
  nh.getParam("estimation_rate", estimation_rate);

  nh.param("cam_width", camera_width, camera_width);
  nh.param("cam_height", camera_height, camera_height);
  nh.param("cam_fx", camera_fx, camera_fx);
  nh.param("cam_fy", camera_fy, camera_fy);
  nh.param("cam_cx", camera_cx, camera_cx);
  nh.param("cam_cy", camera_cy, camera_cy);
  nh.param("depth_surface_radius", depth_surface_radius, depth_surface_radius);
  nh.param("mapless_pointcloud", mapless_pointcloud_mode, mapless_pointcloud_mode);
  nh.param("ray_pixel_stride", ray_pixel_stride, ray_pixel_stride);
  nh.param("experimental_horizontal_fov_deg", panoramic_horizontal_fov_deg, 0.0);
  nh.param("experimental_vertical_fov_deg", panoramic_vertical_fov_deg, panoramic_vertical_fov_deg);
  if (!std::isfinite(panoramic_vertical_fov_deg) || panoramic_vertical_fov_deg < 1.0 ||
      panoramic_vertical_fov_deg >= 180.0)
    throw std::invalid_argument("Invalid experimental vertical ray field of view");
  if (!std::isfinite(panoramic_horizontal_fov_deg) || panoramic_horizontal_fov_deg < 0.0 ||
      panoramic_horizontal_fov_deg > 180.0)
    throw std::invalid_argument("experimental_horizontal_fov_deg must be between 0 and 180");


  // subscribe point cloud
  global_map_sub = nh.subscribe("global_map", 1, rcvGlobalPointCloudCallBack);
  local_map_sub = nh.subscribe("local_map", 1, rcvLocalPointCloudCallBack);
  odom_sub = nh.subscribe("odometry", 50, rcvOdometryCallbck);

  // publisher depth image and color image
  pub_cloud =
      nh.advertise<sensor_msgs::PointCloud2>("pcl_render_node/cloud", 10);
  pub_ray_cloud = nh.advertise<sensor_msgs::PointCloud2>("pcl_render_node/rays", 2);
  pub_first_return_cloud = nh.advertise<sensor_msgs::PointCloud2>("pcl_render_node/first_return_cloud", 2);
  pub_depth = nh.advertise<sensor_msgs::Image>("depth", 10);
  pub_camera_pose = nh.advertise<geometry_msgs::PoseStamped>("camera_pose", 10);

  double sensing_duration = 1.0 / sensing_rate * 2.5;

  local_sensing_timer =
      nh.createTimer(ros::Duration(sensing_duration), renderSensedPoints);

  ros::Rate rate(100);
  bool status = ros::ok();
  while (status) {
    ros::spinOnce();
    status = ros::ok();
    rate.sleep();
  }
}
