#include "localization/ndt_matcher.h"

#include <algorithm>
#include <chrono>

#include <omp.h>

namespace localization {

namespace {

// 0 = 自動：留兩個核心給主執行緒與背景預取（核心被占滿時，OpenMP 執行緒會被排擠而明顯變慢）
int PointThreads(const NdtMatcher::Config& config) {
    return config.point_threads > 0 ? config.point_threads : std::max(1, omp_get_num_procs() - 2);
}

}  // namespace

NdtMatcher::NdtMatcher(const Config& config) : config_(config) { Instance(0); }

NdtMatcher::Ndt& NdtMatcher::Instance(std::size_t index) {
    while (ndts_.size() <= index) {
        auto ndt = std::make_unique<Ndt>();
        ndt->setResolution(static_cast<float>(config_.resolution));
        ndt->setStepSize(config_.step_size);
        ndt->setTransformationEpsilon(config_.transformation_epsilon);
        ndt->setMaximumIterations(config_.max_iterations);
        ndt->SetPointThreads(PointThreads(config_));
        if (target_) ndt->setInputTarget(target_);
        ndts_.push_back(std::move(ndt));
    }
    return *ndts_[index];
}

void NdtMatcher::SetTarget(Cloud::ConstPtr target) {
    target_ = std::move(target);
    // 每個實例各建一份 target 體素格；只在重切子地圖時發生，各實例互相獨立，可以平行建
    const int count = static_cast<int>(ndts_.size());
#pragma omp parallel for num_threads(std::max(1, config_.num_threads > 0 ? config_.num_threads : count))
    for (int i = 0; i < count; ++i) ndts_[i]->setInputTarget(target_);
}

bool NdtMatcher::Align(Cloud::ConstPtr source, const Eigen::Matrix4f& guess, Eigen::Matrix4f& T_map_body,
                       double& fitness, double& probability) {
    Ndt& ndt = Instance(0);
    Cloud aligned;
    ndt.setInputSource(source);
    ndt.align(aligned, guess);
    T_map_body = ndt.getFinalTransformation();
    fitness = ndt.getFitnessScore(1.0);
    probability = ndt.getTransformationProbability();
    return ndt.hasConverged() && T_map_body.allFinite();
}

bool NdtMatcher::AlignMultiStart(Cloud::ConstPtr source, const std::vector<Eigen::Matrix4f>& guesses,
                                 Eigen::Matrix4f& T_map_body, double& fitness) {
    const int count = static_cast<int>(guesses.size());
    Instance(count > 0 ? count - 1 : 0);  // 新建的實例在這裡才補上 target（單執行緒，無競爭）

    std::vector<Eigen::Matrix4f> results(count);
    std::vector<double> probabilities(count, 0.0);
    std::vector<char> ok(count, 0);
    stats_.iterations.assign(count, 0);
    stats_.ms.assign(count, 0.0);

    // 單次 align 內已平行時，多起點改序列，避免兩層平行互相搶核心
    const int threads = PointThreads(config_) > 1
                            ? 1
                            : std::max(1, std::min(config_.num_threads > 0 ? config_.num_threads : count, count));
    const auto align_start = [&](const int i) {
        Ndt& ndt = *ndts_[i];
        const auto start = std::chrono::steady_clock::now();
        Cloud aligned;
        ndt.setInputSource(source);
        ndt.align(aligned, guesses[i]);
        results[i] = ndt.getFinalTransformation();
        probabilities[i] = ndt.getTransformationProbability();
        ok[i] = ndt.hasConverged() && results[i].allFinite();
        stats_.iterations[i] = ndt.getFinalNumIteration();
        stats_.ms[i] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    };
    if (threads > 1) {
#pragma omp parallel for num_threads(threads) schedule(static, 1)
        for (int i = 0; i < count; ++i) align_start(i);
    } else {
        // 不進 OpenMP 區域：libgomp 對巢狀區域不使用執行緒池，內層（逐點導數）每次都要重新建立執行緒
        for (int i = 0; i < count; ++i) align_start(i);
    }

    // 選擇規則與逐起點序列版相同：依序比較，機率嚴格較大者勝出
    int best = -1;
    for (int i = 0; i < count; ++i) {
        if (!ok[i]) continue;
        if (best < 0 || probabilities[i] > probabilities[best]) best = i;
    }
    stats_.best = best;
    if (best < 0) return false;

    T_map_body = results[best];
    // getFitnessScore 要重建 target 的 kd-tree，只對勝出者算（落選者的 fitness 不會被使用）
    fitness = ndts_[best]->getFitnessScore(1.0);
    return true;
}

}  // namespace localization
