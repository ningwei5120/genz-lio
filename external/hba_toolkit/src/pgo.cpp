#include "pgo.hpp"

#include <cstdio>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace hba {

namespace {

gtsam::Pose3 toGtsam(const Eigen::Vector3d &t, const Eigen::Quaterniond &q) {
    return gtsam::Pose3(gtsam::Rot3(q.normalized().toRotationMatrix()), gtsam::Point3(t));
}

gtsam::Pose3 toGtsam(const Pose &p) { return toGtsam(p.t, p.q); }

gtsam::SharedNoiseModel diagNoise(double std_t, double std_r) {
    gtsam::Vector6 sigmas;
    sigmas << std_t, std_t, std_t, std_r, std_r, std_r;
    return gtsam::noiseModel::Diagonal::Sigmas(sigmas);
}

}  // namespace

std::vector<Pose> runPgo(const std::vector<Pose> &poses, const std::vector<LoopEdge> &loops,
                         const PgoOptions &opt) {
    if (poses.size() < 2) throw std::runtime_error("pgo: need at least 2 poses");

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values init;

    graph.add(gtsam::PriorFactor<gtsam::Pose3>(
        0, toGtsam(poses.front()), diagNoise(1e-6, 1e-6)));

    const auto odom_noise = diagNoise(opt.odom_std_t, opt.odom_std_r);
    for (size_t i = 0; i + 1 < poses.size(); ++i) {
        graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
            static_cast<gtsam::Key>(i), static_cast<gtsam::Key>(i + 1),
            toGtsam(poses[i]).between(toGtsam(poses[i + 1])), odom_noise));
    }

    const auto loop_base = diagNoise(opt.loop_std_t, opt.loop_std_r);
    const auto loop_noise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(opt.huber_k), loop_base);

    const int n = static_cast<int>(poses.size());
    int used = 0;
    for (const auto &l : loops) {
        if (l.from < 0 || l.to < 0 || l.from >= n || l.to >= n || l.from == l.to) continue;
        graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
            static_cast<gtsam::Key>(l.from), static_cast<gtsam::Key>(l.to),
            toGtsam(l.t, l.q), loop_noise));
        ++used;
    }

    for (int i = 0; i < n; ++i) init.insert(static_cast<gtsam::Key>(i), toGtsam(poses[i]));

    gtsam::LevenbergMarquardtParams params;
    params.setMaxIterations(opt.max_iterations);
    params.setRelativeErrorTol(1e-8);
    const gtsam::Values result =
        gtsam::LevenbergMarquardtOptimizer(graph, init, params).optimize();

    std::printf("[hba] pgo: %d poses, %d/%zu loop edges used, error %.6g -> %.6g\n", n, used,
                loops.size(), graph.error(init), graph.error(result));

    std::vector<Pose> out(poses.size());
    for (int i = 0; i < n; ++i) {
        const gtsam::Pose3 P = result.at<gtsam::Pose3>(static_cast<gtsam::Key>(i));
        out[i].idx = poses[i].idx;
        out[i].stamp = poses[i].stamp;
        out[i].t = P.translation();
        out[i].q = Eigen::Quaterniond(P.rotation().matrix()).normalized();
    }
    return out;
}

}  // namespace hba
