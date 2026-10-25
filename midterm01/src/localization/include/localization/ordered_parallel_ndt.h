#ifndef LOCALIZATION_ORDERED_PARALLEL_NDT_H_
#define LOCALIZATION_ORDERED_PARALLEL_NDT_H_

#include <vector>

#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>

namespace localization {

// PCL 1.14 的 NDT，只把「逐點導數」平行化：每個（點，鄰居）的 score / gradient / hessian 項各自算好、
// 依點的順序存進緩衝，再由單一執行緒依原本順序逐項加進累加器。浮點加法的順序與 PCL 完全相同，
// 所以結果與 PCL 逐位元一致，也與執行緒數無關（換成 ndt_omp 這類另一份實作時，第 0 幀就差了 1.4 m）。
//
// 單次迭代約 10 ms，其中大半是逐點的鄰域搜尋與導數；起點數（5）少於核心數時，只靠多起點平行會被
// 迭代數最多的起點拖住，單次 align 內部平行才能用滿核心。
class OrderedParallelNdt : public pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> {
public:
    using Base = pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>;

    // 逐點導數使用的執行緒數；1 = 序列
    void SetPointThreads(int threads) { point_threads_ = threads > 0 ? threads : 1; }

protected:
    using Base::computeTransformation;

    // 以下四個函式是 PCL 同名函式的複本（數學逐行保留），因為 PCL 的 computeDerivatives 不是虛擬函式，
    // 呼叫它的 computeTransformation / computeStepLengthMT 也必須一併覆寫。
    void computeTransformation(PointCloudSource& output, const Matrix4& guess) override;
    double computeDerivatives(Eigen::Matrix<double, 6, 1>& score_gradient, Eigen::Matrix<double, 6, 6>& hessian,
                              const PointCloudSource& trans_cloud, const Eigen::Matrix<double, 6, 1>& transform,
                              bool compute_hessian = true);
    void computeHessian(Eigen::Matrix<double, 6, 6>& hessian, const PointCloudSource& trans_cloud);
    double computeStepLengthMT(const Eigen::Matrix<double, 6, 1>& transform, Eigen::Matrix<double, 6, 1>& step_dir,
                               double step_init, double step_max, double step_min, double& score,
                               Eigen::Matrix<double, 6, 1>& score_gradient, Eigen::Matrix<double, 6, 6>& hessian,
                               PointCloudSource& trans_cloud);

private:
    // 單一（點，鄰居）對導數的貢獻
    struct Term {
        double score = 0.0;
        bool valid = false;
        double gradient[6] = {};
        double hessian[36] = {};
    };

    // 平行算出所有 Term，再依點的順序累加到 score / gradient / hessian（任一指標可為空表示不需要）
    double Accumulate(const PointCloudSource& trans_cloud, Eigen::Matrix<double, 6, 1>* gradient,
                      Eigen::Matrix<double, 6, 6>* hessian);

    int point_threads_ = 1;
    std::vector<std::vector<Term>> buffers_;
};

}  // namespace localization

#endif  // LOCALIZATION_ORDERED_PARALLEL_NDT_H_
