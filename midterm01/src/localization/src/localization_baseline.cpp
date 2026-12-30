#include "localization/localization_baseline.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>

#include <pcl/PCLPointCloud2.h>
#include <pcl/common/point_tests.h>
#include <pcl/conversions.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace localization {

int BaselineLocalizationApp::Start(int argc, char** argv) {
    rclcpp::init(argc, argv);
    node_ = std::make_shared<rclcpp::Node>("image_point_cloud_localizer");

    if (!LoadParameters()) {
        Shutdown();
        return -1;
    }
    SetupRosInterfaces();

    const boost::filesystem::path output_path = boost::filesystem::path(save_path_) / save_file_;
    result_file_.open(output_path.string());
    result_file_.precision(9);
    if (!result_file_.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to open result file: %s", output_path.string().c_str());
        Shutdown();
        return -1;
    }

    if (!IndexPlyFiles(ply_path_) || !LoadMap()) {
        Shutdown();
        return -1;
    }
    if (publish_frames_ && publish_global_map_) PublishGlobalMap();

    const bool success = RunLocalization();
    result_file_.close();

    if (success && keep_alive_ && rclcpp::ok()) {
        RCLCPP_INFO(node_->get_logger(), "Input processing finished. Keeping publishers alive for RViz (Ctrl-C to exit).");
        rclcpp::spin(node_);
    }
    Shutdown();
    return success ? 0 : -1;
}

// ** ================================================================== **
// ** ================ Data loading & Parameter setting ================ **
// ** ================================================================== **
bool BaselineLocalizationApp::LoadParameters() {
    const auto get_string = [this](const std::string& name, const std::string& fallback) {
        node_->declare_parameter<std::string>(name, fallback);
        return node_->get_parameter(name).as_string();
    };
    const auto get_double = [this](const std::string& name, double fallback) {
        node_->declare_parameter<double>(name, fallback);
        return node_->get_parameter(name).as_double();
    };
    const auto get_int = [this](const std::string& name, int fallback) {
        node_->declare_parameter<int>(name, fallback);
        return static_cast<int>(node_->get_parameter(name).as_int());
    };
    const auto get_bool = [this](const std::string& name, bool fallback) {
        node_->declare_parameter<bool>(name, fallback);
        return node_->get_parameter(name).as_bool();
    };

    map_path_ = get_string("map_path", "");
    map_file_ = get_string("map_file", "map.pcd");
    map_cache_file_ = get_string("map_cache_file", "");
    ply_path_ = get_string("ply_path", "");
    init_guess_file_ = get_string("init_guess_file", "");
    save_path_ = get_string("save_path", "");
    save_file_ = get_string("save_file", "track_result.txt");

    map_voxel_leaf_size_ = get_double("map_voxel_leaf_size", map_voxel_leaf_size_);
    input_voxel_leaf_size_ = get_double("input_voxel_leaf_size", input_voxel_leaf_size_);
    min_input_points_ = get_int("min_input_points", min_input_points_);
    submap_half_size_ = get_double("submap_half_size", submap_half_size_);
    submap_half_height_ = get_double("submap_half_height", submap_half_height_);
    ply_scale_ = get_double("ply_scale", ply_scale_);

    baseline::MatcherParams& matcher = matcher_params_;
    matcher.type = get_string("matcher", matcher.type);
    matcher.max_iterations = get_int("max_iterations", matcher.max_iterations);
    matcher.transformation_epsilon = get_double("transformation_epsilon", matcher.transformation_epsilon);
    matcher.max_correspondence_distance = get_double("max_correspondence_distance", matcher.max_correspondence_distance);
    matcher.ndt_resolution = get_double("ndt_resolution", matcher.ndt_resolution);
    matcher.ndt_step_size = get_double("ndt_step_size", matcher.ndt_step_size);
    matcher.ndt_transformation_epsilon = get_double("ndt_transformation_epsilon", matcher.ndt_transformation_epsilon);
    matcher.ndt_max_iterations = get_int("ndt_max_iterations", matcher.ndt_max_iterations);
    node_->declare_parameter<std::vector<double>>("ms_ndt_resolutions", matcher.ms_ndt_resolutions);
    matcher.ms_ndt_resolutions = node_->get_parameter("ms_ndt_resolutions").as_double_array();
    matcher.huber_delta = get_double("huber_delta", matcher.huber_delta);
    matcher.kiss_initial_threshold = get_double("kiss_initial_threshold", matcher.kiss_initial_threshold);
    matcher.kiss_min_motion_threshold = get_double("kiss_min_motion_threshold", matcher.kiss_min_motion_threshold);
    matcher.kiss_max_range = get_double("kiss_max_range", matcher.kiss_max_range);

    publish_frames_ = get_bool("publish_frames", publish_frames_);
    publish_global_map_ = get_bool("publish_global_map", publish_global_map_);
    keep_alive_ = get_bool("keep_alive", keep_alive_);
    max_frames_ = get_int("max_frames", max_frames_);

    if (ply_path_.empty() || map_path_.empty() || save_path_.empty() || save_file_.empty() || init_guess_file_.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "PLY, map, init guess and output paths are required.");
        return false;
    }
    const std::vector<double> positive = {ply_scale_, submap_half_size_, submap_half_height_, matcher.ndt_resolution,
                                          matcher.ndt_step_size, matcher.ndt_transformation_epsilon,
                                          matcher.transformation_epsilon, matcher.max_correspondence_distance,
                                          matcher.huber_delta, matcher.kiss_initial_threshold, matcher.kiss_max_range};
    if (!std::all_of(positive.begin(), positive.end(), [](double value) { return std::isfinite(value) && value > 0.0; }) ||
        map_voxel_leaf_size_ < 0.0 || input_voxel_leaf_size_ < 0.0 || max_frames_ < 0 || min_input_points_ < 1 ||
        matcher.max_iterations < 1 || matcher.ndt_max_iterations < 1) {
        RCLCPP_ERROR(node_->get_logger(), "Invalid filtering or matcher parameters.");
        return false;
    }

    matcher_ = baseline::CreateScanMatcher(matcher);
    if (!matcher_) {
        RCLCPP_ERROR(node_->get_logger(), "Unknown matcher '%s' (icp | gicp | ndt | ms_ndt | robust_icp | kiss_icp).",
                     matcher.type.c_str());
        return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Matcher: %s, ply_scale: %.2f", matcher.type.c_str(), ply_scale_);

    boost::filesystem::create_directories(save_path_);
    return true;
}

void BaselineLocalizationApp::SetupRosInterfaces() {
    if (!publish_frames_) return;
    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    input_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/image_point_cloud", latched);
    submap_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/image_point_cloud_submap", latched);
    map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/map_pc", latched);
    pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/transformed_image_point_cloud_pose", rclcpp::QoS(1));
    path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("/localization_path", rclcpp::QoS(1));
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
}

bool BaselineLocalizationApp::LoadMap() {
    const boost::filesystem::path map_directory(map_path_);
    const boost::filesystem::path source_path = map_directory / map_file_;
    const boost::filesystem::path cache_path = map_cache_file_.empty() ? boost::filesystem::path() : map_directory / map_cache_file_;
    const bool has_cache = !cache_path.empty() && boost::filesystem::exists(cache_path);
    const boost::filesystem::path selected_path = has_cache ? cache_path : source_path;

    map_cloud_ = std::make_shared<baseline::Cloud>();
    RCLCPP_INFO(node_->get_logger(), "Loading map: %s", selected_path.string().c_str());
    if (pcl::io::loadPCDFile(selected_path.string(), *map_cloud_) == -1) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to read map: %s", selected_path.string().c_str());
        return false;
    }

    if (!has_cache && map_voxel_leaf_size_ > 0.0) {
        auto filtered = std::make_shared<baseline::Cloud>();
        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(map_cloud_);
        const float leaf = static_cast<float>(map_voxel_leaf_size_);
        voxel.setLeafSize(leaf, leaf, leaf);
        voxel.filter(*filtered);
        map_cloud_ = filtered;
    }
    RCLCPP_INFO(node_->get_logger(), "Map points: %zu%s.", map_cloud_->size(), has_cache ? " (cache)" : "");
    return !map_cloud_->empty();
}

bool BaselineLocalizationApp::IndexPlyFiles(const std::string& directory_path) {
    ply_frames_.clear();
    const boost::filesystem::path directory(directory_path);
    if (!boost::filesystem::exists(directory) || !boost::filesystem::is_directory(directory)) {
        RCLCPP_ERROR(node_->get_logger(), "Image PLY directory does not exist: %s", directory.string().c_str());
        return false;
    }

    for (const auto& entry : boost::filesystem::directory_iterator(directory)) {
        if (!boost::filesystem::is_regular_file(entry.path())) continue;
        std::string extension = entry.path().extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](const unsigned char value) { return static_cast<char>(std::tolower(value)); });
        if (extension != ".ply") continue;
        std::int64_t timestamp_ns = 0;
        if (!TimestampNsFromPlyFilename(entry.path(), timestamp_ns)) {
            RCLCPP_WARN(node_->get_logger(), "Ignoring PLY without a valid _ts_<nanoseconds> timestamp: %s", entry.path().string().c_str());
            continue;
        }
        ply_frames_.push_back({timestamp_ns, entry.path().string()});
    }
    std::sort(ply_frames_.begin(), ply_frames_.end(),
              [](const PlyFrameInfo& lhs, const PlyFrameInfo& rhs) { return lhs.timestamp_ns < rhs.timestamp_ns; });

    if (ply_frames_.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "No timestamped image point-cloud .ply files found in: %s", directory.string().c_str());
        return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Indexed %zu PLY frames.", ply_frames_.size());
    return true;
}

bool BaselineLocalizationApp::LoadPlyFrame(const PlyFrameInfo& frame, baseline::Cloud::Ptr& cloud) const {
    pcl::PCLPointCloud2 packed_cloud;
    if (pcl::io::loadPLYFile(frame.path, packed_cloud) < 0) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to read image PLY file: %s", frame.path.c_str());
        return false;
    }
    cloud = std::make_shared<baseline::Cloud>();
    pcl::fromPCLPointCloud2(packed_cloud, *cloud);
    if (cloud->empty()) {
        RCLCPP_ERROR(node_->get_logger(), "Image PLY contains no points: %s", frame.path.c_str());
        return false;
    }
    return true;
}

bool BaselineLocalizationApp::LoadInitialPose(Eigen::Matrix4f& pose) const {
    pose = Eigen::Matrix4f::Identity();
    std::ifstream input(init_guess_file_);
    if (!input.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to open init guess: %s", init_guess_file_.c_str());
        return false;
    }
    std::string line;
    for (int row = 0; row < 4; ++row) {
        if (!std::getline(input, line)) {
            RCLCPP_ERROR(node_->get_logger(), "Init guess must contain four rows.");
            return false;
        }
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream values(line);
        for (int column = 0; column < 4; ++column) {
            if (!(values >> pose(row, column))) {
                RCLCPP_ERROR(node_->get_logger(), "Invalid value in init guess row %d.", row + 1);
                return false;
            }
        }
    }
    if (!pose.array().isFinite().all()) {
        RCLCPP_ERROR(node_->get_logger(), "Initial pose contains NaN or Inf.");
        return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Initial pose: x=%.3f, y=%.3f, z=%.3f, yaw=%.6f",
                pose(0, 3), pose(1, 3), pose(2, 3), std::atan2(pose(1, 0), pose(0, 0)));
    return true;
}

// ** ================================================================== **
// ** ==================== input data/map processing =================== **
// ** ================================================================== **
baseline::Cloud::Ptr BaselineLocalizationApp::ScaleAndFilter(const baseline::Cloud::ConstPtr& input) const {
    auto scaled = std::make_shared<baseline::Cloud>();
    scaled->points.reserve(input->size());
    const float factor = static_cast<float>(ply_scale_);
    for (const auto& point : input->points) {
        if (!pcl::isFinite(point)) continue;
        scaled->points.emplace_back(factor * point.x, factor * point.y, factor * point.z);
    }
    scaled->width = static_cast<std::uint32_t>(scaled->size());
    scaled->height = 1;
    scaled->is_dense = true;

    if (input_voxel_leaf_size_ <= 0.0 || scaled->empty()) return scaled;

    auto filtered = std::make_shared<baseline::Cloud>();
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(scaled);
    const float leaf = static_cast<float>(input_voxel_leaf_size_);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*filtered);
    return filtered;
}

baseline::Cloud::Ptr BaselineLocalizationApp::CropSubmap(const Eigen::Matrix4f& center_pose) const {
    auto submap = std::make_shared<baseline::Cloud>();
    const float x = center_pose(0, 3);
    const float y = center_pose(1, 3);
    const float z = center_pose(2, 3);
    const float half_xy = static_cast<float>(submap_half_size_);
    const float half_z = static_cast<float>(submap_half_height_);

    pcl::CropBox<pcl::PointXYZ> crop;
    crop.setInputCloud(map_cloud_);
    crop.setMin(Eigen::Vector4f(x - half_xy, y - half_xy, z - half_z, 1.0f));
    crop.setMax(Eigen::Vector4f(x + half_xy, y + half_xy, z + half_z, 1.0f));
    crop.filter(*submap);
    return submap;
}

// ** ================================================================== **
// ** =========================== Localization ========================= **
// ** ================================================================== **
bool BaselineLocalizationApp::RunLocalization() {
    Eigen::Matrix4f pose;
    if (!LoadInitialPose(pose)) return false;

    std::size_t processed = 0;
    std::size_t failed = 0;
    for (const auto& frame : ply_frames_) {
        if (!rclcpp::ok()) break;
        if (max_frames_ > 0 && processed >= static_cast<std::size_t>(max_frames_)) break;

        baseline::Cloud::Ptr raw_cloud;
        if (!LoadPlyFrame(frame, raw_cloud)) return false;
        const auto input = ScaleAndFilter(raw_cloud);
        const auto submap = CropSubmap(pose);
        if (submap->empty()) {
            RCLCPP_ERROR(node_->get_logger(), "Empty submap at frame %zu.", processed);
            return false;
        }

        // 配準失敗或點數不足時沿用上一幀位姿，維持每幀一行輸出。
        Eigen::Matrix4f candidate = pose;
        double score = std::numeric_limits<double>::infinity();
        const bool converged = static_cast<int>(input->size()) >= min_input_points_ &&
                               matcher_->Align(input, submap, pose, candidate, score);
        if (converged) {
            pose = candidate;
        } else {
            ++failed;
            RCLCPP_WARN(node_->get_logger(), "Alignment failed at frame %zu; keeping previous pose.", processed);
        }

        if (publish_frames_) PublishFrame(input, submap, pose, frame.timestamp_ns);
        WritePose(pose);
        ++processed;
        if (publish_frames_) rclcpp::spin_some(node_);
        if (processed == 1 || processed % 100 == 0) {
            RCLCPP_INFO(node_->get_logger(), "Frame %zu/%zu: %s, score=%.4f, pose=(%.3f, %.3f, %.3f)",
                        processed, ply_frames_.size(), converged ? "converged" : "failed", score, pose(0, 3), pose(1, 3), pose(2, 3));
        }
    }
    RCLCPP_INFO(node_->get_logger(), "Finished: %zu poses, %zu failed alignments.", processed, failed);
    return processed > 0;
}

// ** ================================================================== **
// ** ========================== Rviz $ Record ========================= **
// ** ================================================================== **
void BaselineLocalizationApp::PublishGlobalMap() {
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(*map_cloud_, message);
    message.header.frame_id = "map";
    message.header.stamp = node_->now();
    map_pub_->publish(message);
}

void BaselineLocalizationApp::PublishFrame(const baseline::Cloud::ConstPtr& input, const baseline::Cloud::ConstPtr& submap,
                                           const Eigen::Matrix4f& pose, const std::int64_t timestamp_ns) {
    const rclcpp::Time recorded_time(timestamp_ns);
    sensor_msgs::msg::PointCloud2 input_message;
    pcl::toROSMsg(*input, input_message);
    input_message.header.frame_id = "image_point_cloud";
    input_message.header.stamp = recorded_time;
    input_cloud_pub_->publish(input_message);

    sensor_msgs::msg::PointCloud2 submap_message;
    pcl::toROSMsg(*submap, submap_message);
    submap_message.header.frame_id = "map";
    submap_message.header.stamp = recorded_time;
    submap_pub_->publish(submap_message);

    const auto transform = ToTransformStamped(pose, timestamp_ns);
    tf_broadcaster_->sendTransform(transform);

    geometry_msgs::msg::PoseStamped pose_message;
    pose_message.header = transform.header;
    pose_message.pose.position.x = transform.transform.translation.x;
    pose_message.pose.position.y = transform.transform.translation.y;
    pose_message.pose.position.z = transform.transform.translation.z;
    pose_message.pose.orientation = transform.transform.rotation;
    pose_pub_->publish(pose_message);
    path_.header = pose_message.header;
    path_.poses.push_back(pose_message);
    path_pub_->publish(path_);
}

void BaselineLocalizationApp::WritePose(const Eigen::Matrix4f& pose) {
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 4; ++column) {
            result_file_ << pose(row, column) << ((row == 2 && column == 3) ? '\n' : ' ');
        }
    }
    result_file_.flush();
}

geometry_msgs::msg::TransformStamped BaselineLocalizationApp::ToTransformStamped(const Eigen::Matrix4f& matrix,
                                                                                 const std::int64_t timestamp_ns) const {
    geometry_msgs::msg::TransformStamped message;
    message.header.stamp = rclcpp::Time(timestamp_ns);
    message.header.frame_id = "map";
    message.child_frame_id = "image_point_cloud";
    message.transform.translation.x = matrix(0, 3);
    message.transform.translation.y = matrix(1, 3);
    message.transform.translation.z = matrix(2, 3);

    const tf2::Matrix3x3 rotation(matrix(0, 0), matrix(0, 1), matrix(0, 2),
                                  matrix(1, 0), matrix(1, 1), matrix(1, 2),
                                  matrix(2, 0), matrix(2, 1), matrix(2, 2));
    tf2::Quaternion quaternion;
    rotation.getRotation(quaternion);
    quaternion.normalize();
    message.transform.rotation.x = quaternion.x();
    message.transform.rotation.y = quaternion.y();
    message.transform.rotation.z = quaternion.z();
    message.transform.rotation.w = quaternion.w();
    return message;
}

bool BaselineLocalizationApp::TimestampNsFromPlyFilename(const boost::filesystem::path& file, std::int64_t& timestamp_ns) {
    const std::string stem = file.stem().string();
    const std::string marker = "_ts_";
    const std::size_t marker_position = stem.rfind(marker);
    if (marker_position == std::string::npos) return false;
    try {
        const std::string nanoseconds = stem.substr(marker_position + marker.size());
        std::size_t parsed = 0;
        const auto value = std::stoll(nanoseconds, &parsed);
        if (parsed != nanoseconds.size()) return false;
        timestamp_ns = value;
        return timestamp_ns > 0;
    } catch (const std::exception&) {
        return false;
    }
}

void BaselineLocalizationApp::Shutdown() {
    if (result_file_.is_open()) result_file_.close();
    tf_broadcaster_.reset();
    input_cloud_pub_.reset();
    submap_pub_.reset();
    map_pub_.reset();
    pose_pub_.reset();
    path_pub_.reset();
    node_.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
}

}  // namespace localization

int main(int argc, char** argv) {
    localization::BaselineLocalizationApp app;
    return app.Start(argc, argv);
}
