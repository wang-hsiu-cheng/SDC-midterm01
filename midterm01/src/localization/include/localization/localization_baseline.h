#ifndef LOCALIZATION_LOCALIZATION_BASELINE_H_
#define LOCALIZATION_LOCALIZATION_BASELINE_H_

#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "localization/baseline_matchers.h"

namespace localization {

struct PlyFrameInfo {
    std::int64_t timestamp_ns = 0;
    std::string path;
};

// 乾淨的 scan matching 基準：每幀只用「上一幀位姿」當初值，對地圖子圖做配準。
// 不使用 IMU / GNSS、不做初始位姿搜尋、不做濾波或後處理；演算法以參數 matcher 選擇。
class BaselineLocalizationApp {
public:
    int Start(int argc, char** argv);

private:
    bool LoadParameters();
    void SetupRosInterfaces();
    bool LoadMap();
    bool IndexPlyFiles(const std::string& directory_path);
    bool LoadPlyFrame(const PlyFrameInfo& frame, baseline::Cloud::Ptr& cloud) const;
    bool LoadInitialPose(Eigen::Matrix4f& pose) const;

    baseline::Cloud::Ptr ScaleAndFilter(const baseline::Cloud::ConstPtr& input) const;
    baseline::Cloud::Ptr CropSubmap(const Eigen::Matrix4f& center_pose) const;

    bool RunLocalization();

    void PublishGlobalMap();
    void PublishFrame(const baseline::Cloud::ConstPtr& input, const baseline::Cloud::ConstPtr& submap,
                      const Eigen::Matrix4f& pose, std::int64_t timestamp_ns);
    void WritePose(const Eigen::Matrix4f& pose);
    geometry_msgs::msg::TransformStamped ToTransformStamped(const Eigen::Matrix4f& matrix, std::int64_t timestamp_ns) const;
    static bool TimestampNsFromPlyFilename(const boost::filesystem::path& file, std::int64_t& timestamp_ns);
    void Shutdown();

    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr input_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr submap_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    nav_msgs::msg::Path path_;

    std::string map_path_;
    std::string map_file_;
    std::string map_cache_file_;
    std::string ply_path_;
    std::string init_guess_file_;
    std::string save_path_;
    std::string save_file_;

    double map_voxel_leaf_size_ = 1.0;
    double input_voxel_leaf_size_ = 0.5;
    int min_input_points_ = 10;
    double submap_half_size_ = 50.0;
    double submap_half_height_ = 15.0;
    double ply_scale_ = 8.5;

    baseline::MatcherParams matcher_params_;
    std::unique_ptr<baseline::ScanMatcher> matcher_;

    bool publish_frames_ = true;
    bool publish_global_map_ = false;
    bool keep_alive_ = true;
    int max_frames_ = 0;

    std::ofstream result_file_;
    baseline::Cloud::Ptr map_cloud_;
    std::vector<PlyFrameInfo> ply_frames_;
};

}  // namespace localization

#endif  // LOCALIZATION_LOCALIZATION_BASELINE_H_
