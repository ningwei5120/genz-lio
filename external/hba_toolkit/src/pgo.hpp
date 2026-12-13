#pragma once

#include <vector>

#include "io.hpp"

namespace hba {

struct PgoOptions {
    double odom_std_t = 0.05;   // odometry edge sigma, translation [m]
    double odom_std_r = 0.005;  // odometry edge sigma, rotation [rad]
    double loop_std_t = 0.2;    // loop edge sigma, translation [m]
    double loop_std_r = 0.02;   // loop edge sigma, rotation [rad]
    double huber_k = 1.0;       // robust kernel width for loop edges
    int max_iterations = 200;
};

/// Batch pose-graph optimization (GTSAM Levenberg-Marquardt).
/// Odom edges come from consecutive exported poses, loop edges from the
/// exporter's loops.jsonl. Returns optimized poses in the same order.
std::vector<Pose> runPgo(const std::vector<Pose> &poses, const std::vector<LoopEdge> &loops,
                         const PgoOptions &opt);

}  // namespace hba
