#pragma once

#include "removert/utility.h"

class RosNodeHandle : public rclcpp::Node
{
public:
    RosNodeHandle();
};

class RosParamServer: public RosNodeHandle
{
public:
    rclcpp::Node & nh;

    std::string pointcloud_topic;

    float kVFOV;
    float kHFOV;
    std::pair<float, float> kFOV;

    std::vector<double> kVecExtrinsicLiDARtoPoseBase;
    Eigen::Matrix4d kSE3MatExtrinsicLiDARtoPoseBase;
    Eigen::Matrix4d kSE3MatExtrinsicPoseBasetoLiDAR;

    bool isScanFileKITTIFormat_;

    std::string sequence_scan_dir_;
    std::vector<std::string> sequence_scan_names_;
    std::vector<std::string> sequence_scan_paths_;
    int num_total_scans_of_sequence_;
    float kDownsampleVoxelSize;

    std::string sequence_pose_path_;
    std::vector<Eigen::Matrix4d> sequence_scan_poses_;
    std::vector<Eigen::Matrix4d> sequence_scan_inverse_poses_;

    int start_idx_;
    int end_idx_;

    bool use_keyframe_gap_;
    bool use_keyframe_meter_;
    int keyframe_gap_;
    float keyframe_gap_meter_;

    std::vector<double> remove_resolution_list_;
    std::vector<double> revert_resolution_list_;

    int kNumOmpCores;

    pcl::PointCloud<PointType>::Ptr single_scan;
    pcl::PointCloud<PointType>::Ptr projected_scan;

    rclcpp::Publisher<PointCloud2Msg>::SharedPtr scan_publisher_;
    rclcpp::Publisher<PointCloud2Msg>::SharedPtr global_scan_publisher_;

    rclcpp::Publisher<PointCloud2Msg>::SharedPtr original_map_local_publisher_;

    rclcpp::Publisher<PointCloud2Msg>::SharedPtr curr_map_local_publisher_;
    rclcpp::Publisher<PointCloud2Msg>::SharedPtr static_map_local_publisher_;
    rclcpp::Publisher<PointCloud2Msg>::SharedPtr dynamic_map_local_publisher_;

    rclcpp::Publisher<PointCloud2Msg>::SharedPtr static_curr_scan_publisher_;
    rclcpp::Publisher<PointCloud2Msg>::SharedPtr dynamic_curr_scan_publisher_;

    float rimg_color_min_;
    float rimg_color_max_;
    std::pair<float, float> kRangeColorAxis;
    std::pair<float, float> kRangeColorAxisForDiff;

    image_transport::Publisher scan_rimg_msg_publisher_;
    image_transport::Publisher map_rimg_msg_publisher_;
    image_transport::Publisher diff_rimg_msg_publisher_;
    image_transport::Publisher map_rimg_ptidx_msg_publisher_;

    ImageMsg::SharedPtr scan_rimg_msg_;
    ImageMsg::SharedPtr map_rimg_msg_;
    ImageMsg::SharedPtr diff_rimg_msg_;
    ImageMsg::SharedPtr map_rimg_ptidx_msg_;

    bool kFlagSaveMapPointcloud;
    bool kFlagSaveCleanScans;
    std::string save_pcd_directory_;

public:
    RosParamServer();

private:
    float declare_float_param(const std::string & name, double default_value);
};
