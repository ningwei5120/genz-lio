#pragma once

#include <string>
#include <vector>

#include "io.hpp"

namespace hba {

struct BaOptions {
    double voxel = 0.3;             // voxel leaf of BA input clouds [m]
    int points_per_frame = 1500;    // residual points kept per frame
    int window = 12;                // keyframes per optimization chunk
    int stride = 6;                 // chunk step between window starts (overlap)
    int levels = 2;                 // pyramid levels (coarse -> fine)
    int outer_iters = 2;            // correspondence rebuilds per chunk per level
    int inner_iters = 10;           // Ceres iterations per outer iteration
    int knn = 5;                    // neighbors for plane fitting
    double max_plane_ratio = 0.15;  // accept plane if lambda0 < ratio * lambda1
    double huber = 0.1;             // robust kernel width [m]
};

/// Windowed point-to-plane bundle adjustment ("HBA-lite").
///
/// The trajectory is split into overlapping chunks of `window` keyframes.
/// Each chunk is optimized with pose-only point-to-plane BA against the chunk's
/// own aggregated map (correspondences taken from *other* frames only, planes
/// fitted from kNN). Overlapping chunks produce per-frame pose corrections that
/// are averaged (translation mean, quaternion average), then applied globally.
/// Two pyramid levels run with coarser -> finer clouds.
std::vector<Pose> runBa(const std::string &pcd_dir, const std::vector<Pose> &poses,
                        const BaOptions &opt);

}  // namespace hba
