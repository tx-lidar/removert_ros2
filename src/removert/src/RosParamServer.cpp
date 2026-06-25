#include "removert/RosParamServer.h"

RosNodeHandle::RosNodeHandle()
: rclcpp::Node("removert")
{
}

float RosParamServer::declare_float_param(const std::string & name, double default_value)
{
    return static_cast<float>(this->declare_parameter<double>(name, default_value));
}

RosParamServer::RosParamServer()
: nh(*this)
{
    pointcloud_topic = this->declare_parameter<std::string>("pointcloud_topic", "/os1_points");
    isScanFileKITTIFormat_ = this->declare_parameter<bool>("isScanFileKITTIFormat", true);

    scan_rimg_msg_publisher_ = image_transport::create_publisher(this, "/scan_rimg_single");
    map_rimg_msg_publisher_ = image_transport::create_publisher(this, "/map_rimg_single");
    diff_rimg_msg_publisher_ = image_transport::create_publisher(this, "/diff_rimg_single");
    map_rimg_ptidx_msg_publisher_ = image_transport::create_publisher(this, "/map_rimg_ptidx_single");

    rimg_color_min_ = declare_float_param("rimg_color_min", 0.0);
    rimg_color_max_ = declare_float_param("rimg_color_max", 10.0);
    kRangeColorAxis = std::pair<float, float> {rimg_color_min_, rimg_color_max_};
    kRangeColorAxisForDiff = std::pair<float, float>{0.0, 0.5};

    kVFOV = declare_float_param("sequence_vfov", 50.0);
    kHFOV = declare_float_param("sequence_hfov", 360.0);
    kFOV = std::pair<float, float>(kVFOV, kHFOV);

    remove_resolution_list_ = this->declare_parameter<std::vector<double>>("remove_resolution_list", std::vector<double>{});
    revert_resolution_list_ = this->declare_parameter<std::vector<double>>("revert_resolution_list", std::vector<double>{});

    kVecExtrinsicLiDARtoPoseBase =
        this->declare_parameter<std::vector<double>>("ExtrinsicLiDARtoPoseBase", std::vector<double>{});
    kSE3MatExtrinsicLiDARtoPoseBase =
        Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(
            kVecExtrinsicLiDARtoPoseBase.data(), 4, 4);
    kSE3MatExtrinsicPoseBasetoLiDAR = kSE3MatExtrinsicLiDARtoPoseBase.inverse();

    sequence_scan_dir_ = this->declare_parameter<std::string>(
        "sequence_scan_dir", "/use/your/directory/having/*.bin");
    for (auto& _entry : fs::directory_iterator(sequence_scan_dir_)) {
        sequence_scan_names_.emplace_back(_entry.path().filename());
        sequence_scan_paths_.emplace_back(_entry.path());
    }
    std::sort(sequence_scan_names_.begin(), sequence_scan_names_.end());
    std::sort(sequence_scan_paths_.begin(), sequence_scan_paths_.end());

    num_total_scans_of_sequence_ = sequence_scan_paths_.size();
    RCLCPP_INFO_STREAM(this->get_logger(),
        "\033[1;32m Total : " << num_total_scans_of_sequence_ << " scans in the directory.\033[0m");

    kDownsampleVoxelSize = declare_float_param("downsample_voxel_size", 0.05);

    sequence_pose_path_ = this->declare_parameter<std::string>(
        "sequence_pose_path", "/use/your/path/having/pose.txt");
    std::ifstream pose_file_handle(sequence_pose_path_);
    int num_poses {0};
    std::string strOneLine;
    while (getline(pose_file_handle, strOneLine))
    {
        std::vector<double> ith_pose_vec = splitPoseLine(strOneLine, ' ');
        if (ith_pose_vec.size() == 12) {
            ith_pose_vec.emplace_back(double(0.0));
            ith_pose_vec.emplace_back(double(0.0));
            ith_pose_vec.emplace_back(double(0.0));
            ith_pose_vec.emplace_back(double(1.0));
        }

        Eigen::Matrix4d ith_pose = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(
            ith_pose_vec.data(), 4, 4);
        Eigen::Matrix4d ith_pose_inverse = ith_pose.inverse();

        sequence_scan_poses_.emplace_back(ith_pose);
        sequence_scan_inverse_poses_.emplace_back(ith_pose_inverse);
        num_poses++;
    }
    assert(sequence_scan_paths_.size() == sequence_scan_poses_.size());

    start_idx_ = this->declare_parameter<int>("start_idx", 1);
    end_idx_ = this->declare_parameter<int>("end_idx", 100);

    use_keyframe_gap_ = this->declare_parameter<bool>("use_keyframe_gap", true);
    use_keyframe_meter_ = this->declare_parameter<bool>("use_keyframe_meter", false);
    keyframe_gap_ = this->declare_parameter<int>("keyframe_gap", 10);
    keyframe_gap_meter_ = declare_float_param("keyframe_meter", 2.0);

    kNumOmpCores = this->declare_parameter<int>("num_omp_cores", 4);

    kFlagSaveMapPointcloud = this->declare_parameter<bool>("saveMapPCD", false);
    kFlagSaveCleanScans = this->declare_parameter<bool>("saveCleanScansPCD", false);
    save_pcd_directory_ = this->declare_parameter<std::string>("save_pcd_directory", "/");

    usleep(100);
}
