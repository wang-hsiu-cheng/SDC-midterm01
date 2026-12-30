#ifndef LOCALIZATION_BASELINE_MATCHERS_H_
#define LOCALIZATION_BASELINE_MATCHERS_H_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace localization {
namespace baseline {

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

// 六種配準器共用同一組參數；每種只讀自己用得到的欄位。
struct MatcherParams {
    std::string type = "ndt";  // icp | gicp | ndt | ms_ndt | robust_icp | kiss_icp

    // 迭代式配準（icp / gicp / robust_icp / kiss_icp）
    int max_iterations = 50;
    double transformation_epsilon = 1e-6;
    double max_correspondence_distance = 3.0;  // m；kiss_icp 改用自適應門檻

    // ndt / ms_ndt
    double ndt_resolution = 3.0;
    double ndt_step_size = 0.2;
    double ndt_transformation_epsilon = 0.01;
    int ndt_max_iterations = 35;
    std::vector<double> ms_ndt_resolutions = {6.0, 4.0, 3.0};  // 由粗到細

    // robust_icp：Huber 核，殘差超過此值的對應權重隨距離反比衰減
    double huber_delta = 1.0;

    // kiss_icp：自適應門檻與 Geman-McClure 核
    double kiss_initial_threshold = 2.0;
    double kiss_min_motion_threshold = 0.1;
    double kiss_max_range = 30.0;  // 把旋轉誤差換算成弧長用
};

// 輸出的 pose 是 source（點雲座標系）到 target（map）的 4x4 轉換。
class ScanMatcher {
public:
    virtual ~ScanMatcher() = default;
    virtual bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target,
                       const Eigen::Matrix4f& initial_guess, Eigen::Matrix4f& pose, double& score) = 0;
};

// 不認得的 type 回傳 nullptr。
std::unique_ptr<ScanMatcher> CreateScanMatcher(const MatcherParams& params);

}  // namespace baseline
}  // namespace localization

#endif  // LOCALIZATION_BASELINE_MATCHERS_H_
