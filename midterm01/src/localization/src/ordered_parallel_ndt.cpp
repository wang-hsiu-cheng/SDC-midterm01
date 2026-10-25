#include "localization/ordered_parallel_ndt.h"

#include <algorithm>
#include <cmath>

#include <omp.h>

#include <pcl/common/transforms.h>

namespace localization {

namespace {
// 以下兩個函式與 PCL 的 computePointDerivatives 相同，但寫進呼叫端的區域矩陣：
// PCL 把它存在成員變數，多執行緒共用會互相覆寫。
void ComputePointDerivatives(const Eigen::Matrix<double, 8, 4>& angular_jacobian,
                             const Eigen::Matrix<double, 15, 4>& angular_hessian, const Eigen::Vector3d& x,
                             Eigen::Matrix<double, 3, 6>& point_jacobian, Eigen::Matrix<double, 18, 6>& point_hessian,
                             const bool compute_hessian) {
    Eigen::Matrix<double, 8, 1> point_angular_jacobian = angular_jacobian * Eigen::Vector4d(x[0], x[1], x[2], 0.0);
    point_jacobian(1, 3) = point_angular_jacobian[0];
    point_jacobian(2, 3) = point_angular_jacobian[1];
    point_jacobian(0, 4) = point_angular_jacobian[2];
    point_jacobian(1, 4) = point_angular_jacobian[3];
    point_jacobian(2, 4) = point_angular_jacobian[4];
    point_jacobian(0, 5) = point_angular_jacobian[5];
    point_jacobian(1, 5) = point_angular_jacobian[6];
    point_jacobian(2, 5) = point_angular_jacobian[7];

    if (compute_hessian) {
        Eigen::Matrix<double, 15, 1> point_angular_hessian = angular_hessian * Eigen::Vector4d(x[0], x[1], x[2], 0.0);

        const Eigen::Vector3d a(0, point_angular_hessian[0], point_angular_hessian[1]);
        const Eigen::Vector3d b(0, point_angular_hessian[2], point_angular_hessian[3]);
        const Eigen::Vector3d c(0, point_angular_hessian[4], point_angular_hessian[5]);
        const Eigen::Vector3d d = point_angular_hessian.block<3, 1>(6, 0);
        const Eigen::Vector3d e = point_angular_hessian.block<3, 1>(9, 0);
        const Eigen::Vector3d f = point_angular_hessian.block<3, 1>(12, 0);

        point_hessian.block<3, 1>(9, 3) = a;
        point_hessian.block<3, 1>(12, 3) = b;
        point_hessian.block<3, 1>(15, 3) = c;
        point_hessian.block<3, 1>(9, 4) = b;
        point_hessian.block<3, 1>(12, 4) = d;
        point_hessian.block<3, 1>(15, 4) = e;
        point_hessian.block<3, 1>(9, 5) = c;
        point_hessian.block<3, 1>(12, 5) = e;
        point_hessian.block<3, 1>(15, 5) = f;
    }
}

}  // namespace

void OrderedParallelNdt::computeTransformation(PointCloudSource& output, const Matrix4& guess) {
    nr_iterations_ = 0;
    converged_ = false;
    if (target_cells_.getCentroids()->empty()) {
        PCL_ERROR("[%s::computeTransformation] Voxel grid is not searchable!\n", getClassName().c_str());
        return;
    }

    const double gauss_c1 = 10 * (1 - outlier_ratio_);
    const double gauss_c2 = outlier_ratio_ / pow(resolution_, 3);
    const double gauss_d3 = -std::log(gauss_c2);
    gauss_d1_ = -std::log(gauss_c1 + gauss_c2) - gauss_d3;
    gauss_d2_ = -2 * std::log((-std::log(gauss_c1 * std::exp(-0.5) + gauss_c2) - gauss_d3) / gauss_d1_);

    if (guess != Matrix4::Identity()) {
        final_transformation_ = guess;
        pcl::transformPointCloud(output, output, guess);
    }

    Eigen::Transform<float, 3, Eigen::Affine, Eigen::ColMajor> eig_transformation;
    eig_transformation.matrix() = final_transformation_;

    Eigen::Matrix<double, 6, 1> transform, score_gradient;
    Eigen::Vector3f init_translation = eig_transformation.translation();
    Eigen::Vector3f init_rotation = eig_transformation.rotation().eulerAngles(0, 1, 2);
    transform << init_translation.cast<double>(), init_rotation.cast<double>();

    Eigen::Matrix<double, 6, 6> hessian;

    double score = computeDerivatives(score_gradient, hessian, output, transform);

    while (!converged_) {
        previous_transformation_ = transformation_;

        Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> sv(hessian, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix<double, 6, 1> delta = sv.solve(-score_gradient);

        double delta_norm = delta.norm();

        if (delta_norm == 0 || std::isnan(delta_norm)) {
            trans_likelihood_ = score / static_cast<double>(input_->size());
            converged_ = delta_norm == 0;
            return;
        }

        delta /= delta_norm;
        delta_norm = computeStepLengthMT(transform, delta, delta_norm, step_size_, transformation_epsilon_ / 2, score,
                                         score_gradient, hessian, output);
        delta *= delta_norm;

        convertTransform(delta, transformation_);

        transform += delta;

        const double cos_angle = 0.5 * (transformation_.block<3, 3>(0, 0).trace() - 1);
        const double translation_sqr = transformation_.block<3, 1>(0, 3).squaredNorm();

        nr_iterations_++;

        if (nr_iterations_ >= max_iterations_ ||
            ((transformation_epsilon_ > 0 && translation_sqr <= transformation_epsilon_) &&
             (transformation_rotation_epsilon_ > 0 && cos_angle >= transformation_rotation_epsilon_)) ||
            ((transformation_epsilon_ <= 0) &&
             (transformation_rotation_epsilon_ > 0 && cos_angle >= transformation_rotation_epsilon_)) ||
            ((transformation_epsilon_ > 0 && translation_sqr <= transformation_epsilon_) &&
             (transformation_rotation_epsilon_ <= 0))) {
            converged_ = true;
        }
    }

    trans_likelihood_ = score / static_cast<double>(input_->size());
}

double OrderedParallelNdt::computeDerivatives(Eigen::Matrix<double, 6, 1>& score_gradient,
                                              Eigen::Matrix<double, 6, 6>& hessian,
                                              const PointCloudSource& trans_cloud,
                                              const Eigen::Matrix<double, 6, 1>& transform, bool compute_hessian) {
    score_gradient.setZero();
    hessian.setZero();

    computeAngleDerivatives(transform);
    return Accumulate(trans_cloud, &score_gradient, compute_hessian ? &hessian : nullptr);
}

void OrderedParallelNdt::computeHessian(Eigen::Matrix<double, 6, 6>& hessian, const PointCloudSource& trans_cloud) {
    hessian.setZero();
    Accumulate(trans_cloud, nullptr, &hessian);
}

double OrderedParallelNdt::Accumulate(const PointCloudSource& trans_cloud, Eigen::Matrix<double, 6, 1>* gradient,
                                      Eigen::Matrix<double, 6, 6>* hessian) {
    const std::size_t count = input_->size();
    const int threads = std::max(1, std::min<int>(point_threads_, static_cast<int>(count)));
    // 小區塊 + 動態排程：核心快慢不一（例如 P/E 核）時，等分範圍會被最慢的執行緒拖住；
    // 每個區塊有自己的緩衝，之後依區塊編號串接，所以加總順序仍是原本的點順序
    constexpr std::size_t kChunk = 128;
    const std::size_t chunks = (count + kChunk - 1) / kChunk;
    buffers_.resize(chunks);
    for (auto& buffer : buffers_) buffer.clear();

    const bool with_hessian = hessian != nullptr;
    const bool with_gradient = gradient != nullptr;
    const Eigen::Matrix<double, 8, 4> angular_jacobian = angular_jacobian_;
    const Eigen::Matrix<double, 15, 4> angular_hessian = angular_hessian_;

#pragma omp parallel num_threads(threads)
    {
        Eigen::Matrix<double, 3, 6> point_jacobian;
        Eigen::Matrix<double, 18, 6> point_hessian;
        point_jacobian.setZero();
        point_jacobian.block<3, 3>(0, 0).setIdentity();
        point_hessian.setZero();

        std::vector<TargetGridLeafConstPtr> neighborhood;
        std::vector<float> distances;

#pragma omp for schedule(dynamic, 1)
        for (std::size_t chunk = 0; chunk < chunks; chunk++) {
            auto& buffer = buffers_[chunk];
            const std::size_t begin = chunk * kChunk;
            const std::size_t end = std::min(count, begin + kChunk);
            for (std::size_t idx = begin; idx < end; idx++) {
                const auto& x_trans_pt = trans_cloud[idx];
                target_cells_.radiusSearch(x_trans_pt, resolution_, neighborhood, distances);

                for (const auto& cell : neighborhood) {
                    const auto& x_pt = (*input_)[idx];
                    const Eigen::Vector3d x = x_pt.getVector3fMap().cast<double>();
                    const Eigen::Vector3d x_trans = x_trans_pt.getVector3fMap().cast<double>() - cell->getMean();
                    const Eigen::Matrix3d c_inv = cell->getInverseCov();

                    ComputePointDerivatives(angular_jacobian, angular_hessian, x, point_jacobian, point_hessian,
                                            with_hessian);

                    Term term;
                    double e_x_cov_x = std::exp(-gauss_d2_ * x_trans.dot(c_inv * x_trans) / 2);
                    const double score_inc = -gauss_d1_ * e_x_cov_x;
                    e_x_cov_x = gauss_d2_ * e_x_cov_x;
                    if (e_x_cov_x > 1 || e_x_cov_x < 0 || std::isnan(e_x_cov_x)) {
                        // PCL 的 updateDerivatives 在這裡回傳 0，不動 gradient / hessian
                        buffer.push_back(term);
                        continue;
                    }
                    e_x_cov_x *= gauss_d1_;
                    term.valid = true;
                    term.score = score_inc;

                    for (int i = 0; i < 6; i++) {
                        const Eigen::Vector3d cov_dxd_pi = c_inv * point_jacobian.col(i);
                        term.gradient[i] = x_trans.dot(cov_dxd_pi) * e_x_cov_x;
                        if (!with_hessian) continue;
                        for (Eigen::Index j = 0; j < 6; j++) {
                            term.hessian[i * 6 + j] =
                                e_x_cov_x * (-gauss_d2_ * x_trans.dot(cov_dxd_pi) *
                                                 x_trans.dot(c_inv * point_jacobian.col(j)) +
                                             x_trans.dot(c_inv * point_hessian.block<3, 1>(3 * i, j)) +
                                             point_jacobian.col(j).dot(cov_dxd_pi));
                        }
                    }
                    buffer.push_back(term);
                }
            }
        }
    }

    // 單執行緒依原順序加總：與 PCL 逐項 += 的順序相同。
    // 只算 hessian 時（PCL 的 updateHessian）不計 score
    double score = 0.0;
    for (const auto& buffer : buffers_) {
        for (const Term& term : buffer) {
            if (with_gradient) score += term.score;
            if (!term.valid) continue;
            for (int i = 0; i < 6; i++) {
                if (with_gradient) (*gradient)(i) += term.gradient[i];
                if (!with_hessian) continue;
                for (Eigen::Index j = 0; j < 6; j++) (*hessian)(i, j) += term.hessian[i * 6 + j];
            }
        }
    }
    return score;
}

double OrderedParallelNdt::computeStepLengthMT(const Eigen::Matrix<double, 6, 1>& x,
                                               Eigen::Matrix<double, 6, 1>& step_dir, double step_init,
                                               double step_max, double step_min, double& score,
                                               Eigen::Matrix<double, 6, 1>& score_gradient,
                                               Eigen::Matrix<double, 6, 6>& hessian, PointCloudSource& trans_cloud) {
    const double phi_0 = -score;
    double d_phi_0 = -(score_gradient.dot(step_dir));

    if (d_phi_0 >= 0) {
        if (d_phi_0 == 0) {
            return 0;
        }
        d_phi_0 *= -1;
        step_dir *= -1;
    }

    constexpr int max_step_iterations = 10;
    int step_iterations = 0;

    constexpr double mu = 1.e-4;
    constexpr double nu = 0.9;

    double a_l = 0, a_u = 0;

    double f_l = auxilaryFunction_PsiMT(a_l, phi_0, phi_0, d_phi_0, mu);
    double g_l = auxilaryFunction_dPsiMT(d_phi_0, d_phi_0, mu);

    double f_u = auxilaryFunction_PsiMT(a_u, phi_0, phi_0, d_phi_0, mu);
    double g_u = auxilaryFunction_dPsiMT(d_phi_0, d_phi_0, mu);

    bool interval_converged = (step_max - step_min) < 0, open_interval = true;

    double a_t = step_init;
    a_t = std::min(a_t, step_max);
    a_t = std::max(a_t, step_min);

    Eigen::Matrix<double, 6, 1> x_t = x + step_dir * a_t;

    convertTransform(x_t, final_transformation_);

    pcl::transformPointCloud(*input_, trans_cloud, final_transformation_);

    score = computeDerivatives(score_gradient, hessian, trans_cloud, x_t, true);

    double phi_t = -score;
    double d_phi_t = -(score_gradient.dot(step_dir));

    double psi_t = auxilaryFunction_PsiMT(a_t, phi_t, phi_0, d_phi_0, mu);
    double d_psi_t = auxilaryFunction_dPsiMT(d_phi_t, d_phi_0, mu);

    while (!interval_converged && step_iterations < max_step_iterations &&
           !(psi_t <= 0 && d_phi_t <= -nu * d_phi_0)) {
        if (open_interval) {
            a_t = trialValueSelectionMT(a_l, f_l, g_l, a_u, f_u, g_u, a_t, psi_t, d_psi_t);
        } else {
            a_t = trialValueSelectionMT(a_l, f_l, g_l, a_u, f_u, g_u, a_t, phi_t, d_phi_t);
        }

        a_t = std::min(a_t, step_max);
        a_t = std::max(a_t, step_min);

        x_t = x + step_dir * a_t;

        convertTransform(x_t, final_transformation_);

        pcl::transformPointCloud(*input_, trans_cloud, final_transformation_);

        score = computeDerivatives(score_gradient, hessian, trans_cloud, x_t, false);

        phi_t = -score;
        d_phi_t = -(score_gradient.dot(step_dir));

        psi_t = auxilaryFunction_PsiMT(a_t, phi_t, phi_0, d_phi_0, mu);
        d_psi_t = auxilaryFunction_dPsiMT(d_phi_t, d_phi_0, mu);

        if (open_interval && (psi_t <= 0 && d_psi_t >= 0)) {
            open_interval = false;

            f_l += phi_0 - mu * d_phi_0 * a_l;
            g_l += mu * d_phi_0;

            f_u += phi_0 - mu * d_phi_0 * a_u;
            g_u += mu * d_phi_0;
        }

        if (open_interval) {
            interval_converged = updateIntervalMT(a_l, f_l, g_l, a_u, f_u, g_u, a_t, psi_t, d_psi_t);
        } else {
            interval_converged = updateIntervalMT(a_l, f_l, g_l, a_u, f_u, g_u, a_t, phi_t, d_phi_t);
        }

        step_iterations++;
    }

    // 迴圈有跑過時 hessian 還沒算：梯度與轉換資料已存下，供下一次迭代使用
    if (step_iterations) {
        computeHessian(hessian, trans_cloud);
    }

    return a_t;
}

}  // namespace localization
