#ifndef LOCALIZATION_NDT_MATCHER_H_
#define LOCALIZATION_NDT_MATCHER_H_

#include <memory>
#include <vector>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>

#include "localization/ordered_parallel_ndt.h"

namespace localization {

class NdtMatcher {
public:
    struct Config {
        double resolution = 2.0;
        double step_size = 0.2;
        double transformation_epsilon = 0.01;
        int max_iterations = 35;
        // 多起點平行的執行緒數；0 = 每個起點一條（上限為核心數）
        int num_threads = 0;
        // 單次 align 內逐點導數的執行緒數；0 = 自動（核心數 - 2），1 = 序列。大於 1 時多起點改為序列
        // （避免執行緒過度訂閱）。結果與 PCL 逐位元相同，與此值無關（見 OrderedParallelNdt）
        int point_threads = 0;
    };

    using Cloud = pcl::PointCloud<pcl::PointXYZ>;

    // 最近一次 AlignMultiStart 每個起點的迭代數與耗時，只用於量測延遲，不影響結果
    struct StartStats {
        std::vector<int> iterations;
        std::vector<double> ms;
        int best = -1;
    };
    const StartStats& last_stats() const { return stats_; }

    explicit NdtMatcher(const Config& config);

    void SetTarget(Cloud::ConstPtr target);

    // T_map_body = Align(source, guess)；fitness 為對應點平均平方距離，僅作配準品質參考；
    // probability 為 NDT 的轉換機率（同一幀不同起點之間可比較，越大越好）
    bool Align(Cloud::ConstPtr source, const Eigen::Matrix4f& guess, Eigen::Matrix4f& T_map_body, double& fitness,
               double& probability);

    // 從多個起點各跑一次，取機率最高者。NDT 在縱向（退化方向）的收斂域很窄，
    // 預測偏離超過 1–2 m 就拉不回來，多起點用來擴大收斂域。
    bool AlignMultiStart(Cloud::ConstPtr source, const std::vector<Eigen::Matrix4f>& guesses,
                         Eigen::Matrix4f& T_map_body, double& fitness);

private:
    using Ndt = OrderedParallelNdt;

    // PCL 的 NDT 把迭代狀態存在物件內，不能多執行緒共用同一個；每個起點各用一個實例，
    // 每個實例的計算與單執行緒逐起點跑完全相同，所以結果不因平行而改變。
    Ndt& Instance(std::size_t index);

    Config config_;
    Cloud::ConstPtr target_;
    std::vector<std::unique_ptr<Ndt>> ndts_;
    StartStats stats_;
};

}  // namespace localization

#endif  // LOCALIZATION_NDT_MATCHER_H_
