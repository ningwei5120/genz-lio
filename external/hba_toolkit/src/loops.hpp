#pragma once

#include <string>
#include <vector>

#include "io.hpp"

namespace hba {

struct LoopDetectOptions {
    int rings = 20;               // Scan Context radial bins
    int sectors = 60;             // Scan Context azimuthal bins
    double max_radius = 80.0;     // descriptor range [m]
    double cand_radius = 40.0;    // candidate gate on pose distance [m]
    int min_gap = 100;            // minimum keyframe index gap
    double sc_thresh = 0.25;      // Scan Context distance threshold
    int max_candidates = 3;       // candidates verified per frame
    double voxel = 0.6;           // cloud downsample for descriptor/GICP [m]
    int max_points = 6000;        // per-cloud point cap
    int icp_max_iter = 50;
    double icp_max_corr = 1.5;    // GICP max correspondence distance [m]
    double fit_thresh = 0.3;      // accepted mean squared error [m^2]
};

/// Loop closure detection for exports without built-in loop closing (GenZ-LIO).
/// Scan Context descriptor -> pose-distance gate -> GICP verification.
/// Returns edges rel = T_from^-1 * T_to with from = current, to = previous.
std::vector<LoopEdge> detectLoops(const std::string &pcd_dir,
                                  const std::vector<Pose> &poses,
                                  const LoopDetectOptions &opt);

}  // namespace hba
