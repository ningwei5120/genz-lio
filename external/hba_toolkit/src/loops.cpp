#include "loops.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include <Eigen/Geometry>

#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>

namespace hba {
namespace {

using Desc = Eigen::MatrixXd;  // rings x sectors, max height per bin

Desc makeDescriptor(const pcl::PointCloud<PointT> &cloud, int rings, int sectors,
                    double max_radius) {
    Desc d = Desc::Zero(rings, sectors);
    for (const auto &p : cloud.points) {
        const double r = std::hypot(static_cast<double>(p.x), static_cast<double>(p.y));
        if (r < 1e-3 || r >= max_radius) continue;
        const double theta = std::atan2(static_cast<double>(p.y), static_cast<double>(p.x)) + M_PI;
        const int ring = std::min(rings - 1, static_cast<int>(r / max_radius * rings));
        const int sector =
            std::min(sectors - 1, static_cast<int>(theta / (2.0 * M_PI) * sectors));
        d(ring, sector) = std::max(d(ring, sector), static_cast<double>(p.z));
    }
    return d;
}

double scDistance(const Desc &a, const Desc &b) {
    // Mean over sectors of (1 - cosine similarity) of the height columns.
    double sum = 0.0;
    int cnt = 0;
    for (int s = 0; s < a.cols(); ++s) {
        const double na = a.col(s).norm();
        const double nb = b.col(s).norm();
        if (na < 1e-6 || nb < 1e-6) continue;
        sum += 1.0 - a.col(s).dot(b.col(s)) / (na * nb);
        ++cnt;
    }
    return cnt > 0 ? sum / static_cast<double>(cnt) : 1.0;
}

}  // namespace

std::vector<LoopEdge> detectLoops(const std::string &pcd_dir, const std::vector<Pose> &poses,
                                  const LoopDetectOptions &opt) {
    const auto files = listPcd(pcd_dir);
    if (files.size() != poses.size()) {
        throw std::runtime_error("loops: pcd count (" + std::to_string(files.size()) +
                                 ") != pose count (" + std::to_string(poses.size()) + ")");
    }
    const int n = static_cast<int>(poses.size());
    if (n <= opt.min_gap) throw std::runtime_error("loops: too few frames");

    std::printf("[hba] loops: loading %d clouds from %s\n", n, pcd_dir.c_str());
    std::vector<pcl::PointCloud<PointT>::Ptr> clouds(n);
    std::vector<Desc> descs(n);
    for (int i = 0; i < n; ++i) {
        pcl::PointCloud<PointT>::Ptr raw(new pcl::PointCloud<PointT>());
        if (!readPcd(files[i], raw)) throw std::runtime_error("loops: cannot read " + files[i]);
        pcl::PointCloud<PointT>::Ptr ds(new pcl::PointCloud<PointT>());
        if (opt.voxel > 0.0) {
            pcl::VoxelGrid<PointT> vg;
            vg.setInputCloud(raw);
            vg.setLeafSize(static_cast<float>(opt.voxel), static_cast<float>(opt.voxel),
                           static_cast<float>(opt.voxel));
            vg.filter(*ds);
        } else {
            *ds = *raw;
        }
        if (opt.max_points > 0 && ds->size() > static_cast<size_t>(opt.max_points)) {
            const size_t stride =
                (ds->size() + static_cast<size_t>(opt.max_points) - 1) /
                static_cast<size_t>(opt.max_points);
            pcl::PointCloud<PointT>::Ptr capped(new pcl::PointCloud<PointT>());
            capped->reserve(ds->size() / stride + 1);
            for (size_t k = 0; k < ds->size(); k += stride) capped->push_back(ds->points[k]);
            ds = capped;
        }
        clouds[i] = ds;
        descs[i] = makeDescriptor(*ds, opt.rings, opt.sectors, opt.max_radius);
    }

    std::vector<LoopEdge> loops;
    int verified = 0;
    for (int i = opt.min_gap; i < n; ++i) {
        std::vector<std::pair<double, int>> cands;
        for (int j = 0; j <= i - opt.min_gap; ++j) {
            const double dpos = (poses[i].t - poses[j].t).norm();
            if (dpos > opt.cand_radius) continue;
            const double sd = scDistance(descs[i], descs[j]);
            if (sd < opt.sc_thresh) cands.emplace_back(sd, j);
        }
        if (cands.empty()) continue;
        std::sort(cands.begin(), cands.end());
        const int trials = std::min(static_cast<int>(cands.size()), opt.max_candidates);
        for (int t = 0; t < trials; ++t) {
            const int j = cands[t].second;
            const Eigen::Matrix4d Tij = poses[i].matrix().inverse() * poses[j].matrix();

            pcl::GeneralizedIterativeClosestPoint<PointT, PointT> gicp;
            gicp.setInputSource(clouds[j]);
            gicp.setInputTarget(clouds[i]);
            gicp.setMaximumIterations(opt.icp_max_iter);
            gicp.setMaxCorrespondenceDistance(opt.icp_max_corr);
            gicp.setTransformationEpsilon(1e-6);
            pcl::PointCloud<PointT> aligned;
            gicp.align(aligned, Tij.cast<float>());
            if (!gicp.hasConverged()) continue;
            ++verified;
            const double fitness = gicp.getFitnessScore(opt.icp_max_corr);
            if (fitness > opt.fit_thresh) continue;

            const Eigen::Matrix4d Tref = gicp.getFinalTransformation().cast<double>();
            LoopEdge e;
            e.from = i;
            e.to = j;
            e.t = Tref.block<3, 1>(0, 3);
            e.q = Eigen::Quaterniond(Tref.block<3, 3>(0, 0)).normalized();
            loops.push_back(e);
            break;  // at most one loop per frame
        }
    }
    std::printf("[hba] loops: %zu accepted (%d verified) over %d frames\n", loops.size(), verified,
                n);
    return loops;
}

}  // namespace hba
