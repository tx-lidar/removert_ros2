#pragma once
#ifndef _UTILITY_REMOVERT_H_
#define _UTILITY_REMOVERT_H_

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

#include <Eigen/Dense>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>

#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/octree/octree_pointcloud_voxelcentroid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/range_image/range_image.h>
#include <pcl/registration/icp.h>
#include <pcl/search/impl/search.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <mutex>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include <filesystem>

namespace fs = std::filesystem;
using std::cerr;
using std::cout;
using std::endl;
using std::ios;

using PointType = pcl::PointXYZI;
using PointCloud2Msg = sensor_msgs::msg::PointCloud2;
using ImageMsg = sensor_msgs::msg::Image;

struct SphericalPoint {
  float az;
  float el;
  float r;
};

inline float rad2deg(float radians);
inline float deg2rad(float degrees);

void readBin(std::string _bin_path, pcl::PointCloud<PointType>::Ptr _pcd_ptr);

std::vector<double> splitPoseLine(std::string _str_line, char _delimiter);

SphericalPoint cart2sph(const PointType &_cp);

std::pair<int, int> resetRimgSize(const std::pair<float, float> _fov,
                                  const float _resize_ratio);

template <typename T>
cv::Mat convertColorMappedImg(const cv::Mat &_src, std::pair<T, T> _caxis) {
  T min_color_val = _caxis.first;
  T max_color_val = _caxis.second;

  cv::Mat image_dst;
  image_dst = 255 * (_src - min_color_val) / (max_color_val - min_color_val);
  image_dst.convertTo(image_dst, CV_8UC1);

  cv::applyColorMap(image_dst, image_dst, cv::COLORMAP_JET);

  return image_dst;
}

std::set<int> convertIntVecToSet(const std::vector<int> &v);

template <typename T> std::vector<T> linspace(T a, T b, size_t N) {
  T h = (b - a) / static_cast<T>(N - 1);
  std::vector<T> xs(N);
  typename std::vector<T>::iterator x;
  T val;
  for (x = xs.begin(), val = a; x != xs.end(); ++x, val += h)
    *x = val;
  return xs;
}

ImageMsg::SharedPtr cvmat2msg(const cv::Mat &_img);

void pubRangeImg(cv::Mat &_rimg, ImageMsg::SharedPtr &_msg,
                 image_transport::Publisher &_publiser,
                 std::pair<float, float> _caxis);
void publishPointcloud2FromPCLptr(
    rclcpp::Node &node,
    const rclcpp::Publisher<PointCloud2Msg>::SharedPtr &_scan_publisher,
    const pcl::PointCloud<PointType>::Ptr _scan);
PointCloud2Msg publishCloud(
    const rclcpp::Publisher<PointCloud2Msg>::SharedPtr &thisPub,
    pcl::PointCloud<PointType>::Ptr thisCloud,
    rclcpp::Time thisStamp,
    std::string thisFrame);

template <typename T> double ROS_TIME(T msg) {
  return rclcpp::Time(msg->header.stamp).seconds();
}

float pointDistance(PointType p);
float pointDistance(PointType p1, PointType p2);

#endif
