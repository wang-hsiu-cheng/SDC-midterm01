#ifndef LOCALIZATION_LOCALIZATION_H_
#define LOCALIZATION_LOCALIZATION_H_

#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "localization/imu_processor.h"
#include "localization/map_manager.h"
#include "localization/ndt_matcher.h"
#include "localization/state_estimator.h"

namespace localization {

struct PlyFrameInfo {
    std::int64_t timestamp_ns = 0;
    std::string path;
};

// 背景預取的一幀：已縮放、降採樣完成的 NDT 輸入，以及（需要發佈時才有的）原始彩色點雲
struct PreparedFrame {
    pcl::PointCloud<pcl::PointXYZ>::Ptr input;
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr raw_color;
    bool ok = false;
    double load_ms = 0.0;
};

// 各階段耗時累計（ms），用來在結尾印出平均值
struct StageTimes {
    double load = 0.0, wait = 0.0, map = 0.0, ndt = 0.0, estimate = 0.0;
    void Add(double l, double w, double m, double n, double e) { load += l; wait += w; map += m; ndt += n; estimate += e; }
    void Log(const rclcpp::Logger& logger, std::size_t frames) const {
        const double n = frames > 0 ? static_cast<double>(frames) : 1.0;
        RCLCPP_INFO(logger, "Mean ms/frame: load+prep=%.1f (main waited %.1f) submap=%.1f ndt=%.1f estimate-section=%.1f",
                    load / n, wait / n, map / n, ndt / n, estimate / n);
    }
};

// 主節點只做 I/O、流程調度與 publish；演算法在 ImuProcessor / MapManager / NdtMatcher / StateEstimator。
class LocalizationApp {
public:
    int Start(int argc, char** argv);

private:
    bool LoadParameters();
    void SetupRosInterfaces();
    bool LoadMap();
    bool IndexPlyFiles(const std::string& directory_path);
    bool LoadPlyFrame(const PlyFrameInfo& frame, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                      pcl::PointCloud<pcl::PointXYZRGB>::Ptr& color_cloud, bool need_color) const;
    bool LoadInitialPose(Eigen::Matrix4f& pose) const;

    pcl::PointCloud<pcl::PointXYZ>::Ptr ScalePlyPointCloud(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& input, double scale) const;
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr ScalePlyColorCloud(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& input, double scale) const;
    pcl::PointCloud<pcl::PointXYZ>::Ptr FilterInputCloud(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& input) const;
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr FilterColorCloud(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& input) const;

    bool RunLocalization();

    void PublishGlobalMap();
    void PublishFrame(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& input,
                      const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& color,
                      const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& submap,
                      const Eigen::Matrix4f& pose, std::int64_t timestamp_ns);
    void WritePose(const Eigen::Matrix4f& pose);

    geometry_msgs::msg::TransformStamped ToTransformStamped(const Eigen::Matrix4f& matrix,
                                                            const std::string& parent_frame,
                                                            const std::string& child_frame,
                                                            std::int64_t timestamp_ns) const;
    geometry_msgs::msg::PoseStamped ToPoseStamped(const Eigen::Matrix4f& matrix, std::int64_t timestamp_ns) const;
    bool IsFinite(const Eigen::Matrix4f& matrix) const;
    static Eigen::Matrix4f RigidInverse(const Eigen::Matrix4f& T);
    bool TimestampNsFromPlyFilename(const boost::filesystem::path& file, std::int64_t& timestamp_ns);
    void Shutdown();

private:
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
    std::string bag_path_;
    std::string imu_topic_;
    std::string ply_path_;
    std::string init_guess_file_;
    std::string save_path_;
    std::string save_file_;

    double map_voxel_leaf_size_ = 1.0;
    double input_voxel_leaf_size_ = 0.5;
    int min_input_points_ = 10;
    double ply_scale_ = 8.0;

    MapManager::Config map_config_;
    NdtMatcher::Config ndt_config_;
    StateEstimator::Config estimator_config_;

    // 配準品質：fitness 超過 ref 時，量測 R 以 (fitness/ref)^2 放大；0 = 不使用
    double fitness_ref_ = 0.0;
    // NDT 多起點：沿預測的行進方向平移的偏移量（m），含 0；只有 0 = 單起點
    std::vector<double> multi_start_lon_offsets_{0.0};
    // 起步靜止段估計陀螺儀零偏：樣本數與標準差門檻（超過視為車已在動，改由濾波器在線估計）
    int bias_min_samples_ = 50;
    double bias_max_stddev_ = 0.003;
    double bias_prior_sigma_unknown_ = 0.02;

    bool publish_frames_ = true;
    bool publish_global_map_ = false;
    int max_frames_ = 0;
    bool keep_alive_ = true;

    std::ofstream result_file_;
    std::ofstream diag_file_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_;
    std::vector<PlyFrameInfo> ply_frames_;
};

}  // namespace localization

#endif  // LOCALIZATION_LOCALIZATION_H_
