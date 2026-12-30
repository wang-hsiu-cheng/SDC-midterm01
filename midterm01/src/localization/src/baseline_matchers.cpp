#include "localization/baseline_matchers.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

namespace localization {
namespace baseline {
namespace {

bool IsFinite(const Eigen::Matrix4f& matrix) { return matrix.array().isFinite().all(); }

// ---------------------------------------------------------------- ICP / G-ICP
template <typename Registration>
bool AlignWithPclIcp(Registration& icp, const MatcherParams& params, const Cloud::ConstPtr& source,
                     const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
                     Eigen::Matrix4f& pose, double& score) {
    icp.setMaximumIterations(params.max_iterations);
    icp.setTransformationEpsilon(params.transformation_epsilon);
    icp.setMaxCorrespondenceDistance(params.max_correspondence_distance);
    icp.setInputSource(source);
    icp.setInputTarget(target);

    Cloud aligned;
    icp.align(aligned, initial_guess);
    if (!icp.hasConverged()) return false;
    pose = icp.getFinalTransformation();
    score = icp.getFitnessScore();
    return IsFinite(pose) && std::isfinite(score);
}

class IcpMatcher : public ScanMatcher {
public:
    explicit IcpMatcher(const MatcherParams& params) : params_(params) {}
    bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               Eigen::Matrix4f& pose, double& score) override {
        pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        return AlignWithPclIcp(icp, params_, source, target, initial_guess, pose, score);
    }

private:
    MatcherParams params_;
};

class GicpMatcher : public ScanMatcher {
public:
    explicit GicpMatcher(const MatcherParams& params) : params_(params) {}
    bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               Eigen::Matrix4f& pose, double& score) override {
        pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
        return AlignWithPclIcp(gicp, params_, source, target, initial_guess, pose, score);
    }

private:
    MatcherParams params_;
};

// ------------------------------------------------------------- NDT / MS-NDT
class NdtMatcher : public ScanMatcher {
public:
    explicit NdtMatcher(const MatcherParams& params) : params_(params) {}
    bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               Eigen::Matrix4f& pose, double& score) override {
        pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
        ndt.setResolution(params_.ndt_resolution);
        ndt.setStepSize(params_.ndt_step_size);
        ndt.setTransformationEpsilon(params_.ndt_transformation_epsilon);
        ndt.setMaximumIterations(params_.ndt_max_iterations);
        ndt.setInputSource(source);
        ndt.setInputTarget(target);

        Cloud aligned;
        ndt.align(aligned, initial_guess);
        if (!ndt.hasConverged()) return false;
        pose = ndt.getFinalTransformation();
        score = ndt.getFitnessScore();
        return IsFinite(pose) && std::isfinite(score);
    }

private:
    MatcherParams params_;
};

// 由粗到細：上一層的結果當下一層的初值；只有最後一層的結果決定成敗。
class MultiScaleNdtMatcher : public ScanMatcher {
public:
    explicit MultiScaleNdtMatcher(const MatcherParams& params) : params_(params) {}
    bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               Eigen::Matrix4f& pose, double& score) override {
        if (params_.ms_ndt_resolutions.empty()) return false;
        Eigen::Matrix4f guess = initial_guess;
        bool converged = false;
        for (const double resolution : params_.ms_ndt_resolutions) {
            pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
            ndt.setResolution(resolution);
            ndt.setStepSize(params_.ndt_step_size);
            ndt.setTransformationEpsilon(params_.ndt_transformation_epsilon);
            ndt.setMaximumIterations(params_.ndt_max_iterations);
            ndt.setInputSource(source);
            ndt.setInputTarget(target);

            Cloud aligned;
            ndt.align(aligned, guess);
            converged = ndt.hasConverged();
            guess = ndt.getFinalTransformation();
            score = ndt.getFitnessScore();
        }
        pose = guess;
        return converged && IsFinite(pose) && std::isfinite(score);
    }

private:
    MatcherParams params_;
};

// ---------------------------------------------- Robust ICP / KISS-ICP 共用核心
// 點對點 ICP，每次迭代以 IRLS 解加權剛體對齊（Kabsch）。weight(r) 決定核函數。
using WeightFunction = std::function<double(double)>;

bool AlignIrls(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               double max_distance, const WeightFunction& weight, int max_iterations, double epsilon,
               Eigen::Matrix4f& pose, double& score) {
    constexpr std::size_t kMinCorrespondences = 10;

    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(target);

    Eigen::Matrix4d transform = initial_guess.cast<double>();
    std::vector<int> index(1);
    std::vector<float> squared_distance(1);
    std::vector<Eigen::Vector3d> moved, matched;
    std::vector<double> weights;

    double mean_squared_error = std::numeric_limits<double>::infinity();
    for (int iteration = 0; iteration < max_iterations; ++iteration) {
        moved.clear();
        matched.clear();
        weights.clear();
        double squared_sum = 0.0;
        for (const auto& point : source->points) {
            const Eigen::Vector3d p = (transform.topLeftCorner<3, 3>() * point.getVector3fMap().cast<double>() +
                                       transform.topRightCorner<3, 1>());
            const pcl::PointXYZ query(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
            if (tree.nearestKSearch(query, 1, index, squared_distance) < 1) continue;
            const double distance = std::sqrt(static_cast<double>(squared_distance[0]));
            if (distance > max_distance) continue;
            moved.push_back(p);
            matched.push_back(target->points[index[0]].getVector3fMap().cast<double>());
            weights.push_back(weight(distance));
            squared_sum += squared_distance[0];
        }
        if (moved.size() < kMinCorrespondences) return false;
        mean_squared_error = squared_sum / static_cast<double>(moved.size());

        const double weight_sum = std::accumulate(weights.begin(), weights.end(), 0.0);
        if (!(weight_sum > 0.0)) return false;
        Eigen::Vector3d moved_center = Eigen::Vector3d::Zero();
        Eigen::Vector3d matched_center = Eigen::Vector3d::Zero();
        for (std::size_t i = 0; i < moved.size(); ++i) {
            moved_center += weights[i] * moved[i];
            matched_center += weights[i] * matched[i];
        }
        moved_center /= weight_sum;
        matched_center /= weight_sum;

        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        for (std::size_t i = 0; i < moved.size(); ++i) {
            covariance += weights[i] * (moved[i] - moved_center) * (matched[i] - matched_center).transpose();
        }
        const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d reflection = Eigen::Matrix3d::Identity();
        reflection(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
        const Eigen::Matrix3d rotation = svd.matrixV() * reflection * svd.matrixU().transpose();

        Eigen::Matrix4d delta = Eigen::Matrix4d::Identity();
        delta.topLeftCorner<3, 3>() = rotation;
        delta.topRightCorner<3, 1>() = matched_center - rotation * moved_center;
        transform = delta * transform;

        const double angle = Eigen::AngleAxisd(rotation).angle();
        if (delta.topRightCorner<3, 1>().norm() + std::abs(angle) < epsilon) break;
    }

    pose = transform.cast<float>();
    score = mean_squared_error;
    return IsFinite(pose) && std::isfinite(score);
}

class RobustIcpMatcher : public ScanMatcher {
public:
    explicit RobustIcpMatcher(const MatcherParams& params) : params_(params) {}
    bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               Eigen::Matrix4f& pose, double& score) override {
        const double delta = params_.huber_delta;
        const auto huber = [delta](double residual) { return residual <= delta ? 1.0 : delta / residual; };
        return AlignIrls(source, target, initial_guess, params_.max_correspondence_distance, huber,
                         params_.max_iterations, params_.transformation_epsilon, pose, score);
    }

private:
    MatcherParams params_;
};

// KISS-ICP 的三個核心：等速度預測、依歷史模型偏差自適應的對應門檻、Geman-McClure 核。
// 原版是無地圖的里程計；這裡把它的局部地圖換成預建 LiDAR 地圖（submap）。
class KissIcpMatcher : public ScanMatcher {
public:
    explicit KissIcpMatcher(const MatcherParams& params) : params_(params) {}

    bool Align(const Cloud::ConstPtr& source, const Cloud::ConstPtr& target, const Eigen::Matrix4f& initial_guess,
               Eigen::Matrix4f& pose, double& score) override {
        const Eigen::Matrix4f prediction = initial_guess * last_delta_;
        const double threshold = ComputeThreshold();
        const double sigma = threshold / 3.0;
        const auto geman_mcclure = [sigma](double residual) {
            const double sigma_squared = sigma * sigma;
            const double denominator = sigma_squared + residual * residual;
            return sigma_squared * sigma_squared / (denominator * denominator);
        };
        if (!AlignIrls(source, target, prediction, threshold, geman_mcclure, params_.max_iterations,
                       params_.transformation_epsilon, pose, score)) {
            return false;
        }
        UpdateModelDeviation(prediction.inverse() * pose);
        last_delta_ = initial_guess.inverse() * pose;
        return true;
    }

private:
    double ComputeThreshold() {
        const double error = ModelError(model_deviation_);
        if (error > params_.kiss_min_motion_threshold) {
            squared_error_sum_ += error * error;
            ++num_samples_;
        }
        if (num_samples_ < 1) return params_.kiss_initial_threshold;
        return std::sqrt(squared_error_sum_ / num_samples_);
    }

    void UpdateModelDeviation(const Eigen::Matrix4f& deviation) { model_deviation_ = deviation; }

    // 平移誤差加上旋轉誤差在 max_range 處的弧長。
    double ModelError(const Eigen::Matrix4f& deviation) const {
        const double cosine = std::clamp(0.5 * (deviation.topLeftCorner<3, 3>().trace() - 1.0), -1.0, 1.0);
        const double theta = std::acos(cosine);
        return deviation.topRightCorner<3, 1>().norm() + 2.0 * params_.kiss_max_range * std::sin(0.5 * theta);
    }

    MatcherParams params_;
    Eigen::Matrix4f last_delta_ = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f model_deviation_ = Eigen::Matrix4f::Identity();
    double squared_error_sum_ = 0.0;
    int num_samples_ = 0;
};

}  // namespace

std::unique_ptr<ScanMatcher> CreateScanMatcher(const MatcherParams& params) {
    if (params.type == "icp") return std::make_unique<IcpMatcher>(params);
    if (params.type == "gicp") return std::make_unique<GicpMatcher>(params);
    if (params.type == "ndt") return std::make_unique<NdtMatcher>(params);
    if (params.type == "ms_ndt") return std::make_unique<MultiScaleNdtMatcher>(params);
    if (params.type == "robust_icp") return std::make_unique<RobustIcpMatcher>(params);
    if (params.type == "kiss_icp") return std::make_unique<KissIcpMatcher>(params);
    return nullptr;
}

}  // namespace baseline
}  // namespace localization
